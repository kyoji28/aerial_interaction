"""ROSなしで起動失敗、実行中異常、再試行と完全終了の順序を検証する。"""
import contextlib
import copy
import csv
import io
import json
import os
import signal
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import yaml

from core import PASS, FAIL, UNKNOWN, INTERRUPTED, Journal, conditions
from lifecycle import Lifecycle, LifecycleError, find_owned, port_available
from run_search import run
from trial_supervisor import TrialSupervisor, StartupExhausted
from test_lifecycle import ports_free, variables

CFG=yaml.safe_load(Path(__file__).with_name("config.yaml").read_text())

# 実際のLinux子プロセスで別sessionにポート使用プロセスを残し、
# 1回目の起動失敗と起動後クラッシュを再現。実際のGazebo/ROSは起動しない。
FAKE_WORKER=r"""
import json, os, socket, subprocess, sys, time
from pathlib import Path
import yaml

d=Path(sys.argv[1])
trial,attempt=map(int,sys.argv[2:4])
prefix=d/"process_logs"/f"trial_{trial:04d}_start_{attempt:02d}"
ports=[int(os.environ[k].rsplit(":",1)[1]) for k in ("ROS_MASTER_URI","GAZEBO_MASTER_URI")]
server='import socket,sys,time;s=socket.socket();s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1);s.bind(("127.0.0.1",int(sys.argv[1])));s.listen();time.sleep(60)'
pids=[]
for port in ports:
    p=subprocess.Popen([sys.executable,"-c",server,str(port)],start_new_session=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    pids.append(p.pid)
    deadline=time.monotonic()+3
    while time.monotonic()<deadline:
        try:
            with socket.create_connection(("127.0.0.1",port),timeout=.1): break
        except OSError:
            time.sleep(.01)
    else:
        raise RuntimeError("mock port did not bind")
with (d/"observed.jsonl").open("a") as f:
    f.write(json.dumps({"trial":trial,"attempt":attempt,"pid":os.getpid(),"children":pids,"start":time.monotonic()})+"\n")
if trial==1 and attempt==1:
    os._exit(139)  # 起動完了前
Path(str(prefix)+".ready.yaml").write_text("startup_ready: true\n")
if trial==2:
    os._exit(139)  # 起動完了後
Path(str(prefix)+".result.yaml").write_text(yaml.safe_dump({"started":True,"status":"合格","reason":"mock","metrics":{}}))
# 子は親の終了処理で回収される
"""


class SupervisorTests(unittest.TestCase):
    def test_real_process_cleanup_and_retry(self):
        cfg=copy.deepcopy(CFG)
        cfg["simulation"]["min_free_gb"]=0
        cfg["timeout"]["worker_wall"]=8
        cfg["restart_wait"]=.15
        ports=ports_free()
        cfg["simulation"].update(master_port=ports[0],gazebo_port=ports[1])
        with tempfile.TemporaryDirectory() as tmp,patch.dict(os.environ,variables(ports)):
            d=Path(tmp)
            (d/"process_logs").mkdir()
            (d/"rosbag").mkdir()
            (d/"ros_runner.py").write_text(FAKE_WORKER)
            supervisor=TrialSupervisor(cfg,d)
            supervisor.life=Lifecycle(ports,d,state_dir=d)
            # 本物のLinuxプロセス・ポート管理、ROSコマンド存在チェックのみ代替。
            with patch("trial_supervisor.isolated_environment"),patch("trial_supervisor.HERE",d):
                supervisor.open()
                token=supervisor.life.token
                try:
                    result=supervisor.execute((3.6,.03,4),d/"rosbag/trial_0001.bag")
                    self.assertEqual(result[0],PASS)
                    self.assertEqual(result[2]["起動試行回数"],2)
                    self.assertEqual(find_owned(token,ports),[])
                    self.assertTrue(all(port_available(p) for p in ports))
                    result=supervisor.execute((0,0,0),d/"rosbag/trial_0002.bag")
                    self.assertEqual(result[0],UNKNOWN)
                    self.assertIn("exit=139",result[1])
                    self.assertEqual(result[2]["起動試行回数"],1)
                    self.assertTrue(all(port_available(p) for p in ports))
                    result=supervisor.execute((3.6,.03,4),d/"rosbag/trial_0003.bag")
                    self.assertEqual(result[0],PASS)
                    observations=[json.loads(x) for x in (d/"observed.jsonl").read_text().splitlines()]
                    self.assertEqual([(o["trial"],o["attempt"]) for o in observations],[(1,1),(1,2),(2,1),(3,1)])
                    self.assertEqual(len({o["pid"] for o in observations}),4)
                    for a,b in zip(observations,observations[1:]):
                        self.assertGreaterEqual(b["start"]-a["start"],cfg["restart_wait"])
                    self.assertEqual(find_owned(token,ports),[])
                    history=[json.loads(x) for x in (d/"startup_attempts.jsonl").read_text().splitlines()]
                    self.assertEqual([e["イベント"] for e in history],
                                     ["起動開始","起動失敗","起動開始","試行終了","起動開始","試行終了","起動開始","試行終了"])
                finally:
                    supervisor.close()
            self.assertTrue(all(port_available(p) for p in ports))

    def test_exhausted_startup_has_no_flight_result(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            s=TrialSupervisor(CFG,d)
            s._one_attempt=Mock(return_value={"started":False,"status":UNKNOWN,"reason":"起動失敗","metrics":{}})
            with patch("trial_supervisor.shutil.disk_usage",return_value=Mock(free=99*1024**3)):
                with self.assertRaises(StartupExhausted):
                    s.execute((0,0,0),d/"trial_0001.bag")
            self.assertEqual(s._one_attempt.call_count,3)

    def test_cleanup_failure_does_not_restart(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            s=TrialSupervisor(CFG,d)
            s._one_attempt=Mock(side_effect=LifecycleError("ポート解放失敗"))
            with patch("trial_supervisor.shutil.disk_usage",return_value=Mock(free=99*1024**3)):
                with self.assertRaises(LifecycleError):
                    s.execute((0,0,0),d/"trial_0001.bag")
            self.assertEqual(s._one_attempt.call_count,1)

    def test_search_retries_unknown_but_not_fail(self):
        cfg=copy.deepcopy(CFG)
        cfg["pilot_xy"]=[[0,0,0],[1,.03,4]]
        baseline=tuple(cfg["baseline_xy"])
        cs=conditions(cfg,"pilot")
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            (d/"rosbag").mkdir()
            s=Mock()
            # 基準3合格、pilot最初の基準3合格、0ゲインはUNKNOWN->FAIL、
            # 最後の条件は3回合格。毎回のsupervisor.executeが環境を作り直す。
            outcomes=[PASS]*6+[UNKNOWN,FAIL]+[PASS]*3
            s.execute.side_effect=[(status,"mock",{}) for status in outcomes]
            with patch("trial_supervisor.TrialSupervisor",return_value=s),contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(run(cfg,"pilot",cs,d,{},False),0)
            self.assertEqual(s.execute.call_count,len(outcomes))
            s.close.assert_called_once()
            j=Journal(d,cfg,"pilot",True)
            self.assertEqual(j.progress((0,0,0),"探索")[0],[FAIL,"未試行","未試行"])
            self.assertEqual([r["判定"] for r in j.matching((0,0,0),"探索")],[UNKNOWN,FAIL])
            self.assertEqual(j.progress(baseline,"基準確認")[0],[PASS]*3)

    def test_startup_exhaustion_resume_same_repeat(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            (d/"rosbag").mkdir()
            s=Mock()
            s.execute.side_effect=StartupExhausted("起動3回失敗")
            with patch("trial_supervisor.TrialSupervisor",return_value=s),contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(run(CFG,"baseline",conditions(CFG,"baseline"),d,{},False),2)
            j=Journal(d,CFG,"baseline",True)
            self.assertEqual(j.rows[0]["判定"],INTERRUPTED)
            self.assertEqual(j.progress(tuple(CFG["baseline_xy"]),"探索")[2],(1,0))
            s.close.assert_called_once()


class WorkerTests(unittest.TestCase):
    def worker(self,d,session):
        from ros_runner import worker_main
        (d/"process_logs").mkdir()
        (d/"rosbag").mkdir()
        (d/"experiment_config.yaml").write_text(yaml.safe_dump({"config":CFG,"reference":{}}))
        session.log_prefix="trial_0001_start_01"
        # worker_main installs SIGTERM handler; test must restore it.
        old=signal.getsignal(signal.SIGTERM)
        try:
            with patch("ros_runner.Session",return_value=session),patch.object(sys,"argv",["ros_runner.py",str(d),"1","1","3.6",".03","4"]):
                self.assertEqual(worker_main(),0)
        finally:
            signal.signal(signal.SIGTERM,old)
        session.close.assert_called_once()
        p=d/"process_logs"/session.log_prefix
        return Path(str(p)+".ready.yaml").exists(),yaml.safe_load(Path(str(p)+".result.yaml").read_text())

    def test_startup_error_before_ready(self):
        from ros_runner import EnvironmentError_
        session=Mock()
        session.start.side_effect=EnvironmentError_("Gazebo起動タイムアウト")
        with tempfile.TemporaryDirectory() as tmp:
            ready,result=self.worker(Path(tmp),session)
        self.assertFalse(ready)
        self.assertFalse(result["started"])
        self.assertEqual(result["status"],UNKNOWN)
        session.execute.assert_not_called()

    def test_flight_failure_after_ready(self):
        from ros_runner import EnvironmentError_
        session=Mock()
        session.clock.side_effect=[0.,.1]
        session.execute.side_effect=EnvironmentError_("Gazebo終了")
        with tempfile.TemporaryDirectory() as tmp:
            ready,result=self.worker(Path(tmp),session)
        self.assertTrue(ready)
        self.assertTrue(result["started"])
        self.assertEqual(result["status"],UNKNOWN)


if __name__=="__main__":
    unittest.main()
