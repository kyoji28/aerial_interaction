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
from unittest.mock import patch

import yaml

from core import PASS, Monitor, Sample, hover_details, hover_ok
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


if __name__=="__main__":
    unittest.main()
