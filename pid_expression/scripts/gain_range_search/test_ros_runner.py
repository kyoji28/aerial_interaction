"""ROSなしで、プロセス管理とホバリング診断の最小テスト。"""
import contextlib
import io
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import yaml

from core import PASS, UNKNOWN, Monitor, Sample, hover_details, hover_ok
from ros_runner import EnvironmentError_, Process, Session, wait_port_closed

CFG=yaml.safe_load(Path(__file__).with_name("config.yaml").read_text())


class ProcessTests(unittest.TestCase):
    def test_separate_group_child_cleanup(self):
        # 親が正常終了時も、別sessionの子を意図的に生存させる。
        script = (
            "import subprocess,sys,time\n"
            "p=subprocess.Popen([sys.executable,'-c','import time;time.sleep(60)'],start_new_session=True)\n"
            "print(p.pid,flush=True)\n"
            "time.sleep(60)\n"
        )
        sentinel = subprocess.Popen([sys.executable,"-c","import time;time.sleep(60)"],start_new_session=True)
        try:
            with tempfile.TemporaryDirectory() as tmp:
                logfile=Path(tmp)/"test.log"
                proc=Process([sys.executable,"-c",script],logfile)
                try:
                    deadline=time.monotonic()+5
                    while len(proc.owned_pids())<2 and time.monotonic()<deadline:
                        time.sleep(.05)
                    self.assertGreaterEqual(len(proc.owned_pids()),2)
                    self.assertNotIn(sentinel.pid,proc.owned_pids())
                    proc.stop(.3)
                    self.assertEqual(proc.owned_pids(),[])
                    self.assertFalse(proc.alive())
                    self.assertIsNone(sentinel.poll())
                finally:
                    if proc.owned_pids():
                        proc._signal_owned(signal.SIGKILL)
        finally:
            sentinel.terminate()
            sentinel.wait(timeout=5)

    def test_port_release_guard(self):
        with socket.socket() as s:
            s.bind(("127.0.0.1",0))
            port=s.getsockname()[1]
            s.listen()
            with self.assertRaises(EnvironmentError_):
                wait_port_closed(port,timeout=.2)
        wait_port_closed(port,timeout=1.)

    def test_hover_detail_identifies_velocity(self):
        v=CFG["hover"]["velocity"]+.03
        sample=Sample(1.,(0.,0.,1.),0.,0.,5,vel=(0.,v,0.),joints=CFG["joints"])
        result=hover_details(sample,CFG)
        self.assertFalse(hover_ok(sample,CFG))
        self.assertEqual([k for k,v in result.items() if not v["ok"]],["並進速度_y"])
        self.assertAlmostEqual(result["並進速度_y"]["value"],v)


class TrajectoryTests(unittest.TestCase):
    def test_path_windows_follow_command_time_and_duplicate_waypoint(self):
        # ROSなしの疑似時計とサンプルで実際のSession.trajectoryを通す。
        ref={"waypoints":[(0,0,0),(1,0,0),(1,1,0),(1,1,0),(0,0,0)],
             "interval":2.,"pre":1.,"post":5.}
        a,b,c=(0,0,1),(1,0,1),(1,1,1)
        with tempfile.TemporaryDirectory() as tmp:
            session=Session(CFG,Path(tmp))
            m=Monitor(CFG,0,14-CFG["limits"]["final_hold"],14)
            times=iter([i/20 for i in range(282) if i!=60])
            now=[0.]
            observations={}
            published=[]
            def clock():
                now[0]=next(times)
                return now[0]
            def drain():
                # 3.0の指令は3.05に遅延。3.1で処理される3.04の
                # サンプルにはまだ旧Waypointが適用されるはず。
                t=3.04 if now[0]==3.1 else max(0.,now[0]-.025)
                pos=a if t<3.05 or t>=9 else b if t<5 else c
                return [Sample(t,pos,0,0,5)]
            def publish(target,stamp):
                published.append((stamp,target))
                session.target=target
            observe=m.observe
            def record(sample,target,segments):
                observations[round(sample.t,3)]=(target,tuple((x,y) for x,y,_ in segments))
                observe(sample,target,segments)
            m.observe=record
            session.clock=clock
            session.sample=lambda:None
            session.state=lambda:5
            session.drain=drain
            session.publish=publish
            with patch("ros_runner.time.sleep"),contextlib.redirect_stdout(io.StringIO()):
                status,reason,late=session.trajectory(ref,0,m)
            self.assertEqual(status,PASS,reason)
            self.assertAlmostEqual(late,.05)
            self.assertEqual(published,[(3.05,b),(5.,c),(9.,a)])
            self.assertEqual(observations[.975],(a,((a,a),)))
            self.assertEqual(observations[3.04],(a,((a,a),)))
            self.assertEqual(observations[3.125],(b,((a,a),(a,b))))
            self.assertEqual(observations[5.025],(c,((a,b),(b,c))))
            # 同一目標の再送なしでも参照窓が更新される。
            self.assertEqual(observations[7.025],(c,((b,c),(c,c))))
            self.assertEqual(observations[10.025],(a,((c,c),(c,a))))
            self.assertAlmostEqual(m.metrics()["最大経路逸脱_m"],0.)
            self.assertAlmostEqual(m.metrics()["最大経路投影進捗_m"],2+2**.5)


class TrialOrderTests(unittest.TestCase):
    def test_one_hover_then_bag_then_gain_and_no_landing(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            session=Session(CFG,d)
            session.rospy=Mock()
            session.rospy.Time.now.return_value.to_sec.return_value=1.
            session.rospy.get_param.return_value={}
            session.fixed_controller={}
            session.fixed_servo={}
            actual={a:dict(zip(("p_gain","i_gain","d_gain"),CFG["baseline_"+a]))
                    for a in ("xy","z","roll_pitch","yaw")}
            ordered=[]
            session.prepare=Mock(side_effect=lambda:ordered.append("prepare"))
            session.begin_bag=Mock(side_effect=lambda bag:ordered.append("bag_start"))
            session.publish=Mock(side_effect=lambda *a,**k:ordered.append("initial_nav"))
            session.sample=Mock(return_value=Sample(1.,(0,0,1),0,0,5))
            session.pid_snapshot=Mock(return_value={})
            def gains(target=None,keep_paused=False):
                ordered.append("candidate_gain" if target else "verify_gain")
                return actual
            session.gains=Mock(side_effect=gains)
            session.clock=Mock(return_value=1.)
            session.state=Mock(return_value=5)
            session.rpc=Mock(side_effect=lambda *a,**k:ordered.append("unpause"))
            def trajectory(*args):
                ordered.append("trajectory")
                return PASS,"mock",0.
            session.trajectory=Mock(side_effect=trajectory)
            def end_bag(*args):
                ordered.append("bag_stop")
                return "正常",{}
            session.end_bag=Mock(side_effect=end_bag)
            ref={"pre":1.,"post":5.,"interval":2.,"waypoints":[(0.,0.,0.)]*12}
            with patch("ros_runner.shutil.disk_usage",return_value=Mock(free=99*1024**3)),contextlib.redirect_stdout(io.StringIO()):
                status,_,metrics=session.execute(tuple(CFG["baseline_xy"]),d/"trial_0001.bag",ref)
            self.assertEqual(status,PASS)
            self.assertEqual(metrics["rosbag確認"],"正常")
            self.assertEqual(ordered,["prepare","bag_start","initial_nav","candidate_gain","unpause","trajectory","verify_gain","bag_stop"])
            session.prepare.assert_called_once()
            session.publish.assert_called_once_with(CFG["origin"],yaw=True)
            session.gains.assert_any_call(tuple(CFG["baseline_xy"]),keep_paused=True)

    def test_prepare_failure_is_unknown_without_recovery_flight(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            session=Session(CFG,d)
            session.prepare=Mock(side_effect=EnvironmentError_("離陸タイムアウト"))
            session.begin_bag=Mock()
            session.gains=Mock()
            session.end_bag=Mock(return_value=("未作成",{}))
            with patch("ros_runner.shutil.disk_usage",return_value=Mock(free=99*1024**3)):
                status,reason,metrics=session.execute((0,0,0),d/"trial_0001.bag",{})
            self.assertEqual((status,reason),(UNKNOWN,"離陸タイムアウト"))
            session.prepare.assert_called_once()
            session.begin_bag.assert_not_called()
            session.gains.assert_not_called()
            session.end_bag.assert_called_once()


if __name__=="__main__":
    unittest.main()
