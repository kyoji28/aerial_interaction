"""PID探索専用環境の所有権と残存プロセス回収（Linux専用）。"""
import fcntl
import json
import os
import re
import signal
import socket
import tempfile
import time
import uuid
from pathlib import Path

SESSION_KEY = "DRAGON_PID_SEARCH_SESSION_TOKEN"


class LifecycleError(RuntimeError):
    pass


def port_available(port):
    """TIME_WAITだけでは使用中とみなさず、他の待受プロセスとは競合しない。"""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(("127.0.0.1",int(port)))
            return True
        except OSError:
            return False


def wait_port_available(port, timeout=10.):
    deadline=time.monotonic()+timeout
    while not port_available(port):
        if time.monotonic()>=deadline:
            raise LifecycleError(f"専用ポート {port} を解放できません。別のプロセスは終了させません。")
        time.sleep(.1)


def owned_pid(pid, token, ports):
    if pid==os.getpid():
        return False
    marker=(SESSION_KEY+"="+token).encode()
    ros=("ROS_MASTER_URI=http://127.0.0.1:"+str(ports[0])).encode()
    gz=("GAZEBO_MASTER_URI=http://127.0.0.1:"+str(ports[1])).encode()
    try:
        env=Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
        if not all(k in env for k in (marker,ros,gz)):
            return False
        stat=Path(f"/proc/{pid}/stat").read_text().rsplit(")",1)[1].split()
        return stat[0] not in ("Z","X")
    except (OSError,IndexError,ValueError):
        return False


def find_owned(token, ports):
    return sorted(int(p.name) for p in Path("/proc").iterdir()
                  if p.name.isdecimal() and owned_pid(int(p.name),token,ports))


def cleanup_owned(token, ports, waits=(15.,5.,3.)):
    """前回の専用環境IDと両ポートの環境変数が一致するものだけ停止。"""
    for sig, timeout in zip((signal.SIGINT,signal.SIGTERM,signal.SIGKILL),waits):
        pids=find_owned(token,ports)
        if not pids:
            return
        for pid in pids:
            if owned_pid(pid,token,ports):
                try:
                    os.kill(pid,sig)
                except ProcessLookupError:
                    pass
        deadline=time.monotonic()+timeout
        while find_owned(token,ports) and time.monotonic()<deadline:
            time.sleep(.1)
        if not find_owned(token,ports):
            return
    left=find_owned(token,ports)
    if left:
        raise LifecycleError("自分が起動したプロセスの終了に失敗: "+str(left))


class Lifecycle:
    """排他ロックはプログラム終了で解除、所有記録は異常終了後も残す。"""
    def __init__(self, ports, directory, state_dir=None):
        self.ports=tuple(int(p) for p in ports)
        if len(self.ports)!=2 or len(set(self.ports))!=2 or any(not 1024<=p<=65535 for p in self.ports):
            raise LifecycleError("ROS・Gazeboの専用ポートを別々に指定してください")
        root=Path(os.environ.get("XDG_STATE_HOME") or Path.home()/".local/state")
        self.root=Path(state_dir) if state_dir is not None else root/"dragon_xy_pid_search"
        self.directory=Path(directory)
        self.state=self.root/f"session-{self.ports[0]}-{self.ports[1]}.json"
        self.locks=[]
        self.token=None
        self.old_env=None

    def acquire(self):
        self.root.mkdir(parents=True,exist_ok=True,mode=0o700)
        try:
            for port in sorted(self.ports):
                fd=os.open(self.root/f"port-{port}.lock",os.O_CREAT|os.O_RDWR|os.O_CLOEXEC,0o600)
                try:
                    fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError as e:
                    os.close(fd)
                    raise LifecycleError(f"同じ専用ポートのPID探索が既に実行中: {port}") from e
                self.locks.append(fd)
            if self.state.exists():
                self._recover_previous()
        except BaseException:
            self.release()
            raise

    def _recover_previous(self):
        try:
            previous=json.loads(self.state.read_text(encoding="utf-8"))
            token=previous["token"]
            if (previous["version"]!=1 or previous["uid"]!=os.getuid()
                    or tuple(previous["ports"])!=self.ports
                    or not isinstance(token,str) or re.fullmatch("[0-9a-f]{32}",token) is None):
                raise ValueError("所有記録不一致")
        except (OSError,ValueError,TypeError,KeyError) as e:
            raise LifecycleError("以前の所有記録を確認できません。安全のため自動終了しません: "+str(self.state)) from e
        pids=find_owned(token,self.ports)
        if pids:
            print("前回のPID探索が残したプロセスを回収します:",pids,flush=True)
            cleanup_owned(token,self.ports)
        self.state.unlink()
        # 未知のプロセスがポートを使っている場合は後続の起動前確認で停止する。

    def activate(self):
        if len(self.locks)!=2:
            raise LifecycleError("専用ポートロック未取得")
        if any(not port_available(p) for p in self.ports):
            raise LifecycleError("専用ポート使用中（他のプロセスは終了させません）")
        token=uuid.uuid4().hex
        data={"version":1,"uid":os.getuid(),"ports":list(self.ports),"token":token,
              "experiment":str(self.directory.resolve()),"created":time.time()}
        # 子プロセスの開始前に所有情報を原子的に保存する。
        fd,tmp=tempfile.mkstemp(prefix=".session-",dir=self.root)
        try:
            with os.fdopen(fd,"w",encoding="utf-8") as stream:
                json.dump(data,stream,ensure_ascii=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(tmp,self.state)
            # プロセス強制終了後にも所有情報を復元できるようディレクトリも同期。
            fd_dir=os.open(self.root,os.O_RDONLY|os.O_DIRECTORY)
            try:
                os.fsync(fd_dir)
            finally:
                os.close(fd_dir)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)
        self.token=token
        self.old_env=os.environ.get(SESSION_KEY)
        os.environ[SESSION_KEY]=token

    def clear_environment(self):
        """所有ロックを保持したまま、試行の全プロセス・両ポートの解放を確認。"""
        if self.token is None:
            raise LifecycleError("専用環境の所有記録なし")
        cleanup_owned(self.token,self.ports)
        for p in self.ports:
            wait_port_available(p)
        if find_owned(self.token,self.ports):
            raise LifecycleError("専用環境プロセスが残っています")

    def finish(self):
        """管理対象の終了と両ポートの解放を確認。異常時は記録を保持。"""
        try:
            if self.token is None:
                return
            self.clear_environment()
            self.state.unlink(missing_ok=True)
            print("PID探索用Gazebo・ROSノード・roscoreの終了、両専用ポートの解放を確認",flush=True)
        finally:
            if self.token is not None:
                if self.old_env is None:
                    os.environ.pop(SESSION_KEY,None)
                else:
                    os.environ[SESSION_KEY]=self.old_env
            self.token=None
            self.release()

    def release(self):
        for fd in reversed(self.locks):
            try:
                fcntl.flock(fd,fcntl.LOCK_UN)
            finally:
                os.close(fd)
        self.locks=[]
