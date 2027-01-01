"""ROSなしで、プロセス管理とホバリング診断の最小テスト。"""
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

import yaml

from core import Sample, hover_details, hover_ok
from ros_runner import EnvironmentError_, Process, wait_port_closed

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


if __name__=="__main__":
    unittest.main()
