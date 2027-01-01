"""ROSなしで終了・異常停止後回収・同時起動防止を検証。"""
import json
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

from lifecycle import Lifecycle, LifecycleError, find_owned, port_available


def ports_free():
    with socket.socket() as a, socket.socket() as b:
        a.bind(("127.0.0.1",0))
        b.bind(("127.0.0.1",0))
        return (a.getsockname()[1],b.getsockname()[1])


def variables(ports):
    return {"ROS_MASTER_URI":f"http://127.0.0.1:{ports[0]}",
            "GAZEBO_MASTER_URI":f"http://127.0.0.1:{ports[1]}"}


def wait_bound(port):
    deadline=time.monotonic()+5
    while port_available(port) and time.monotonic()<deadline:
        time.sleep(.05)
    if port_available(port):
        raise RuntimeError("test server did not bind")


SERVER="import socket,sys,time;s=socket.socket();s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1);s.bind(('127.0.0.1',int(sys.argv[1])));s.listen();time.sleep(60)"


class LifecycleTests(unittest.TestCase):
    def test_clean_exit_closes_owned_port(self):
        ports=ports_free()
        with tempfile.TemporaryDirectory() as tmp,patch.dict(os.environ,variables(ports)):
            life=Lifecycle(ports,tmp,state_dir=tmp)
            life.acquire()
            life.activate()
            p=subprocess.Popen([sys.executable,"-c",SERVER,str(ports[1])],
                               start_new_session=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            try:
                wait_bound(ports[1])
                self.assertIn(p.pid,find_owned(life.token,ports))
                life.finish()
                p.wait(timeout=5)
                self.assertTrue(port_available(ports[1]))
                self.assertFalse(life.state.exists())
            finally:
                if p.poll() is None:
                    p.kill()
                    p.wait()
                life.release()

    def test_recover_after_crashed_coordinator(self):
        ports=ports_free()
        with tempfile.TemporaryDirectory() as tmp:
            # 子プロセスが新しいsessionを作り、実験管理プログラムだけを強制終了。
            script="""import os,sys,json,time,subprocess
from lifecycle import Lifecycle,port_available
ports=tuple(json.loads(sys.argv[1]))
life=Lifecycle(ports,sys.argv[2],state_dir=sys.argv[2])
life.acquire()
life.activate()
p=subprocess.Popen([sys.executable,'-c',sys.argv[3],str(ports[1])],start_new_session=True,
                   stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
deadline=time.monotonic()+5
while port_available(ports[1]) and time.monotonic()<deadline: time.sleep(.05)
print(p.pid,flush=True)
os._exit(7)
"""
            env=os.environ.copy()
            env.update(variables(ports))
            result=subprocess.run([sys.executable,"-c",script,json.dumps(ports),tmp,SERVER],
                                env=env,capture_output=True,text=True,timeout=10)
            self.assertEqual(result.returncode,7)
            pid=int(result.stdout.strip())
            life=Lifecycle(ports,tmp,state_dir=tmp)
            previous=json.loads(life.state.read_text())
            self.assertIn(pid,find_owned(previous["token"],ports))
            self.assertFalse(port_available(ports[1]))
            try:
                life.acquire()
                self.assertEqual(find_owned(previous["token"],ports),[])
                self.assertTrue(port_available(ports[1]))
                self.assertFalse(life.state.exists())
            finally:
                life.release()
                if pid in find_owned(previous["token"],ports):
                    os.kill(pid,signal.SIGKILL)

    def test_concurrent_search_excluded(self):
        ports=ports_free()
        with tempfile.TemporaryDirectory() as tmp:
            first=Lifecycle(ports,tmp,state_dir=tmp)
            second=Lifecycle(ports,tmp,state_dir=tmp)
            first.acquire()
            try:
                with self.assertRaises(LifecycleError):
                    second.acquire()
            finally:
                first.release()
            second.acquire()
            second.release()

    def test_foreign_port_not_touched(self):
        ports=ports_free()
        with tempfile.TemporaryDirectory() as tmp, socket.socket() as s:
            s.bind(("127.0.0.1",ports[1]))
            s.listen()
            life=Lifecycle(ports,tmp,state_dir=tmp)
            life.acquire()
            try:
                with self.assertRaises(LifecycleError):
                    life.activate()
                self.assertFalse(life.state.exists())
                self.assertFalse(port_available(ports[1]))
            finally:
                life.finish()
            self.assertFalse(port_available(ports[1]))


if __name__=="__main__":
    unittest.main()
