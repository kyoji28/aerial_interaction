"""DRAGON/Gazeboの実験インターフェース。既存制御コードは変更しない。"""
import collections
import contextlib
import json
import math
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

from core import (PASS,FAIL,UNKNOWN,Sample,Hold,Monitor,angle_error,world_vector,hover_ok,hover_details,save_yaml,path_windows)
from lifecycle import Lifecycle, LifecycleError, port_available, wait_port_available

TOPICS = ["/dragon/uav/nav","/dragon/uav/cog/odom","/dragon/flight_state",
          "/dragon/debug/pose/pid","/dragon/joint_states","/dragon/uav/baselink/odom","/tf","/tf_static"]
KEYS=("p_gain","i_gain","d_gain")
AXES=("xy","z","roll_pitch","yaw")


class EnvironmentError_(RuntimeError):
    """環境や計測の問題。ゲイン条件の不合格には数えない。"""


class HoverTimeout(EnvironmentError_):
    """基準条件不成立。通信異常がなければ基準ゲインのまま着陸を試みる。"""


class Process:
    """Linux上で自分が起動した子孫のみを、別プロセスグループも含めて管理。"""
    ENV_KEY = "DRAGON_PID_SEARCH_PROCESS_TOKEN"

    def __init__(self, args, log):
        self.file = open(log, "ab", buffering=0)
        self.token = uuid.uuid4().hex
        env = os.environ.copy()
        env[self.ENV_KEY] = self.token
        try:
            self.p = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=self.file,
                                      stderr=subprocess.STDOUT, start_new_session=True, env=env)
        except BaseException:
            self.file.close()
            raise

    def alive(self):
        return self.p.poll() is None

    def _owned(self, pid):
        """起動時の一意な環境変数を継承した自分の子孫であることを確認する。"""
        if pid == os.getpid():
            return False
        marker = (self.ENV_KEY+"="+self.token).encode()
        try:
            env = Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
            if marker not in env:
                return False
            state = Path(f"/proc/{pid}/stat").read_text().rsplit(")",1)[1].split()[0]
            return state not in ("Z","X")
        except (OSError,IndexError,ValueError):
            return False

    def owned_pids(self):
        return sorted(int(p.name) for p in Path("/proc").iterdir()
                      if p.name.isdecimal() and self._owned(int(p.name)))

    def _signal_owned(self, sig):
        for pid in self.owned_pids():
            if not self._owned(pid):
                continue
            try:
                os.kill(pid,sig)
            except ProcessLookupError:
                pass

    def _wait_empty(self, timeout):
        deadline = time.monotonic()+timeout
        while True:
            self.p.poll()  # reap the leader
            if not self.owned_pids() and not self.alive():
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(.1)

    def stop(self, timeout=35):
        # roslaunchはノードごとに別process groupを作る。親だけをkillすると
        # gzserver等が残り、次回spawnが古いGazeboへ接続する可能性がある。
        try:
            if self.alive():
                try:
                    self.p.send_signal(signal.SIGINT)
                except ProcessLookupError:
                    pass
            if self._wait_empty(timeout):
                return
            for sig, wait in ((signal.SIGTERM,5),(signal.SIGKILL,3)):
                self._signal_owned(sig)
                if self._wait_empty(wait):
                    return
            raise EnvironmentError_("自動起動したプロセスが終了しない: "+str(self.owned_pids()))
        finally:
            self.file.close()


def wait_port_closed(port, timeout=10.):
    """前回のGazebo masterが完全にポートを解放するのを待つ。"""
    try:
        wait_port_available(port, timeout)
    except LifecycleError as e:
        raise EnvironmentError_(str(e)) from e


def isolated_environment(cfg):
    for key in ("master_port","gazebo_port"):
        port=int(cfg["simulation"][key])
        if not port_available(port):
            raise EnvironmentError_("専用ポート使用中: "+str(port)+"（所有情報のない既存プロセスは停止しません）")
    # 実機側ROS masterを絶対に使用しない。
    os.environ["ROS_MASTER_URI"]="http://127.0.0.1:"+str(cfg["simulation"]["master_port"])
    os.environ["GAZEBO_MASTER_URI"]="http://127.0.0.1:"+str(cfg["simulation"]["gazebo_port"])
    os.environ["ROS_IP"]="127.0.0.1"
    os.environ.pop("ROS_HOSTNAME",None)
    for command in ("roscore","roslaunch","rosparam","rosbag","rospack"):
        if not shutil.which(command):
            raise EnvironmentError_("ROS環境をsourceしてください。見つからない: "+command)


class Session:
    def __init__(self,cfg,directory):
        self.cfg,self.directory=cfg,Path(directory)
        self.t=cfg["timeout"]
        self.core,self.launch,self.bag=None,None,None
        self.subs=[]
        self.pubs={}
        self.lock=threading.RLock()
        self.cache={}
        self.queue=collections.deque(maxlen=20000)
        self.overflow=False
        self.epoch=0
        self.clock_last=None
        self.clock_wall=time.monotonic()
        self.generation=0
        self.target=tuple(cfg["origin"])
        self.verified_fixed=None
        self.baseline_verified=False
        self.last_physics=None
        self.lifecycle=Lifecycle((cfg["simulation"]["master_port"],cfg["simulation"]["gazebo_port"]),directory)

    def start(self):
        self.lifecycle.acquire()
        isolated_environment(self.cfg)
        self.lifecycle.activate()
        self.core=Process(["roscore","-p",str(self.cfg["simulation"]["master_port"])],self.directory/"roscore.log")
        import rospy
        import rosgraph
        from aerial_robot_msgs.msg import FlightNav,PoseControlPid
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import JointState
        from geometry_msgs.msg import Vector3Stamped
        from std_msgs.msg import Empty,UInt8
        self.rospy,self.rosgraph=rospy,rosgraph
        self.FlightNav,self.Empty,self.JointState,self.Vector3Stamped=FlightNav,Empty,JointState,Vector3Stamped
        self.msgs={"cog":(TOPICS[1],Odometry),"base":(TOPICS[5],Odometry),
                   "state":(TOPICS[2],UInt8),"joints":(TOPICS[4],JointState),"pid":(TOPICS[3],PoseControlPid)}
        deadline=time.monotonic()+self.t["startup"]
        while time.monotonic()<deadline:
            if not self.core.alive():
                raise EnvironmentError_("roscore終了")
            try:
                with socket.create_connection(("127.0.0.1",int(self.cfg["simulation"]["master_port"])),timeout=.2):
                    break
            except OSError:
                time.sleep(.1)
        else:
            raise EnvironmentError_("roscore起動タイムアウト")
        subprocess.run(["rosparam","set","/use_sim_time","true"],check=True,timeout=self.t["ready"])
        rospy.init_node("dragon_xy_pid_search",anonymous=True,disable_signals=True)
        self.master=rosgraph.Master(rospy.get_name())
        self.restart()

    def close(self):
        # 終了処理中に再度Ctrl+C/SIGTERMを受けても停止処理を途中で打ち切らない。
        handlers={}
        if threading.current_thread() is threading.main_thread():
            for sig in (signal.SIGINT,signal.SIGTERM):
                handlers[sig]=signal.signal(sig,signal.SIG_IGN)
        ok=True
        if self.lifecycle.token is not None:
            print("PID探索専用環境の終了処理中（Gazebo・ROS・roscore）...",flush=True)
        try:
            if self.bag:
                try:
                    self.bag.stop(self.t["bag"])
                except Exception as e:
                    print("記録プロセス終了失敗:",e,file=sys.stderr)
                    ok=False
                self.bag=None
            if self.launch and self.launch.alive() and self.verified_fixed is not None:
                try:
                    self.gains(self.cfg["baseline_xy"])
                except Exception as e:
                    print("終了時の基準ゲイン復元失敗（専用シミュレーションを停止）:",e,file=sys.stderr)
            try:
                self.disconnect()
            except Exception as e:
                print("ROS接続の解除失敗:",e,file=sys.stderr)
            for attr in ("launch","core"):
                process=getattr(self,attr)
                if process:
                    try:
                        process.stop()
                    except Exception as e:
                        print("プロセス終了失敗:",attr,e,file=sys.stderr)
                    finally:
                        setattr(self,attr,None)
        finally:
            try:
                # 個別停止に失敗しても最後に探索全体の所有IDで再確認・回収。
                self.lifecycle.finish()
            except Exception as e:
                print("終了確認失敗:",e,"／次回起動時に所有情報を使って回収します。",file=sys.stderr)
                ok=False
            finally:
                for sig,handler in handlers.items():
                    signal.signal(sig,handler)
        return ok

    def disconnect(self):
        for s in self.subs:
            s.unregister()
        for p in self.pubs.values():
            p.unregister()
        self.subs=[]
        self.pubs={}
        with self.lock:
            self.epoch+=1
            self.cache.clear()
            self.queue.clear()
            self.overflow=False

    def restart(self):
        self.disconnect()
        if self.launch:
            print("旧Gazebo・DRAGONノードを終了しています...",flush=True)
            self.launch.stop()
            wait_port_closed(self.cfg["simulation"]["gazebo_port"])
            self.launch=None
            print("旧Gazeboの終了・専用ポート解放を確認",flush=True)
        self.generation+=1
        print(f"Gazebo・DRAGONを起動します（起動番号 {self.generation}）",flush=True)
        # ROS masterは専用。前回launchが残したrobot parameterを消して初期値の混在を防ぐ。
        # /use_sim_timeは保持する。
        if self.rospy.has_param("/dragon"):
            self.rospy.delete_param("/dragon")
        if self.rospy.has_param("/robot_description"):
            self.rospy.delete_param("/robot_description")
        cmd=["roslaunch","dragon","bringup.launch","sim:=true","rm:=false",
             "simulation:=true","real_machine:=false","full_vectoring_mode:=true",
             "new_model:=true","link_num:=quad","battery:=true","launch_gazebo:=true",
             "spawn_x:=0.0","spawn_y:=0.0","spawn_yaw:=0.0","takeoff_height:=1.0",
             "headless:="+("false" if self.cfg["simulation"]["gui"] else "true")]
        self.launch=Process(cmd,self.directory/("gazebo_%03d.log"%self.generation))
        self.clock_last=None
        self.clock_wall=time.monotonic()
        for key,(topic,typ) in self.msgs.items():
            epoch=self.epoch
            self.subs.append(self.rospy.Subscriber(topic,typ,lambda msg,k=key,e=epoch:self.callback(k,msg,e),
                                                  queue_size=1000,tcp_nodelay=True))
        for key,t in (("start",self.Empty),("takeoff",self.Empty),("land",self.Empty)):
            self.pubs[key]=self.rospy.Publisher("/dragon/teleop_command/"+key,t,queue_size=1)
        self.pubs["nav"]=self.rospy.Publisher(TOPICS[0],self.FlightNav,queue_size=10)
        self.pubs["joints"]=self.rospy.Publisher("/dragon/joints_ctrl",self.JointState,queue_size=1)
        self.pubs["rpy"]=self.rospy.Publisher("/dragon/final_target_baselink_rpy",self.Vector3Stamped,queue_size=1)
        deadline=time.monotonic()+self.t["startup"]
        while time.monotonic()<deadline:
            if not self.launch.alive():
                raise EnvironmentError_("Gazebo起動失敗")
            if self.rospy.Time.now().to_sec()>0 and self.rospy.has_param("/dragon/navigation/takeoff_height"):
                with self.lock:
                    if all(k in self.cache for k in ("state","cog","base","joints")):
                        break
            time.sleep(.03)
        else:
            raise EnvironmentError_("Gazebo・DRAGON起動タイムアウト")
        deadline=time.monotonic()+self.t["ready"]
        while time.monotonic()<deadline:
            if all(p.get_num_connections()>0 for p in self.pubs.values()):
                try:
                    self.sample()
                    break
                except EnvironmentError_:
                    pass
            time.sleep(.03)
        else:
            raise EnvironmentError_("トピック準備タイムアウト")
        h=self.rospy.get_param("/dragon/navigation/takeoff_height")
        if not math.isclose(h,self.cfg["origin"][2],abs_tol=1e-8):
            raise EnvironmentError_("実際の離陸高度と原点が不一致")
        if self.state()!=0:
            raise EnvironmentError_("起動時にモータ停止していない")
        fixed=self.gains()
        expected={a:self.cfg["baseline_"+a] for a in AXES}
        self.verify(fixed,expected)
        self.verified_fixed={a:fixed[a] for a in AXES if a!="xy"}
        # 既存物理刻みと設定値を保存。同じ設定で再起動。
        phys=self.rpc("speed",{"step":self.cfg["simulation"]["physics_step"],"speed":self.cfg["simulation"]["speed"]})
        if self.last_physics is not None and phys!=self.last_physics:
            raise EnvironmentError_("再起動後の物理設定が変化")
        self.last_physics=phys
        self.capture_model(fixed,phys,cmd)
        self.clock_last=None
        self.clock_wall=time.monotonic()

    def capture_model(self,fixed,phys,cmd):
        params=self.rospy.get_param("/dragon")
        # robot_descriptionはnamespace内/外どちらも調べる。
        urdf=None
        for key in ("/dragon/robot_description","/robot_description"):
            value=self.rospy.get_param(key,None)
            if isinstance(value,str) and "<robot" in value:
                urdf=value
                break
        if urdf is None:
            raise EnvironmentError_("RViz用robot_descriptionが見つからない")
        model=self.directory/"robot_description.urdf"
        if model.exists():
            if model.read_text()!=urdf:
                raise EnvironmentError_("再開/再起動時にrobot_descriptionが変更された")
        else:
            model.write_text(urdf)
        # 全コントローラ/関節等の初期設定を保存。動的な一時パラメータは比較対象外。
        controller=params.get("controller",{})
        other={k:v for k,v in controller.items() if k!="xy"}
        versions={}
        for pkg in ("dragon","aerial_robot_control","aerial_robot_estimation","pid_expression"):
            try:
                path=subprocess.check_output(["rospack","find",pkg],text=True,timeout=5).strip()
                commit=subprocess.check_output(["git","-C",path,"rev-parse","HEAD"],text=True,timeout=5,stderr=subprocess.DEVNULL).strip()
                versions[pkg]={"path":path,"commit":commit}
            except (OSError,subprocess.SubprocessError):
                versions[pkg]={"commit":"確認不能"}
        meta={"起動引数":cmd,"基準反映値":fixed,"物理設定":phys,"固定コントローラ":other,"固定サーボ設定":params.get("servo_controller",{}),"コードバージョン":versions}
        metadata=self.directory/"runtime_config.yaml"
        if metadata.exists():
            import yaml
            old=yaml.safe_load(metadata.read_text())
            if old!=meta:
                raise EnvironmentError_("再開/再起動時に実験設定が変化")
        else:
            save_yaml(metadata,meta)
            save_yaml(self.directory/"dragon_parameters.yaml",params)
        self.fixed_controller=other
        self.fixed_servo=params.get("servo_controller",{})

    def rpc(self,op,args=None,timeout=None):
        command=[sys.executable,str(Path(__file__).with_name("ros_rpc.py")),op,json.dumps(args or {})]
        try:
            r=subprocess.run(command,capture_output=True,text=True,timeout=timeout or self.t["reconfigure"])
            if r.returncode:
                raise RuntimeError(r.stderr[-2000:])
            return json.loads(next(x[len("RPC_RESULT="):] for x in reversed(r.stdout.splitlines()) if x.startswith("RPC_RESULT=")))
        except (subprocess.TimeoutExpired,RuntimeError,StopIteration,ValueError) as e:
            raise EnvironmentError_(f"{op}サービス失敗: {e}") from e

    def gains(self,target=None,keep_paused=False):
        values=self.rpc("get" if target is None else "set",None if target is None else {"target":list(target),"keep_paused":keep_paused})
        if target is not None:
            expected={a:self.cfg["baseline_"+a] for a in AXES}
            expected["xy"]=target
            self.verify(values,expected)
            if self.verified_fixed and any(values[a]!=self.verified_fixed[a] for a in self.verified_fixed):
                raise EnvironmentError_("探索対象外ゲイン/フラグが変更された")
        return values

    @staticmethod
    def verify(values,expected):
        for a,target in expected.items():
            if not all(math.isclose(values[a][k],v,abs_tol=1e-8,rel_tol=0) for k,v in zip(KEYS,target)):
                raise EnvironmentError_("実際のゲインが基準または要求値と不一致: "+a)

    def callback(self,key,msg,epoch):
        t=self.rospy.Time.now().to_sec()
        with self.lock:
            if epoch!=self.epoch:
                return
            self.cache[key]=(t,msg)
            if key=="cog":
                try:
                    s=self._sample(t)
                except (EnvironmentError_,ValueError):
                    return
                if len(self.queue)==self.queue.maxlen:
                    self.overflow=True
                self.queue.append(s)

    def _sample(self,t):
        needed=("cog","base","state","joints")
        if any(k not in self.cache or not 0 <= t-self.cache[k][0] <= self.t["odom"] for k in needed):
            raise EnvironmentError_("Odometry/姿勢/飛行状態/関節情報の欠落または古いデータ")
        c,b,s,j=(self.cache[k][1] for k in needed)
        # DRAGON state_estimation.cpp: getVel(Frame::COG) はworld軸の状態速度。
        # 一般的なOdometryのtwist仕様を前提に二重回転させない。
        for m in (c,b):
            if m.header.frame_id.lstrip("/")!="world":
                raise EnvironmentError_("想定外のOdometry座標系: "+m.header.frame_id)
            stamp=m.header.stamp.to_sec()
            if stamp>0 and not -.01 <= t-stamp <= self.t["odom"]:
                raise EnvironmentError_("Odometryヘッダ時刻が古い")
        p=c.pose.pose.position
        cq=c.pose.pose.orientation
        bq=b.pose.pose.orientation
        v=c.twist.twist.linear
        w=b.twist.twist.angular
        tilt,yaw=angle_error((bq.x,bq.y,bq.z,bq.w))
        vel=(v.x,v.y,v.z)
        angles=dict(zip(j.name,j.position))
        vals=(p.x,p.y,p.z,tilt,yaw)+vel+(w.x,w.y,w.z)+tuple(angles.values())
        if not all(map(math.isfinite,vals)):
            raise EnvironmentError_("非有限計測")
        return Sample(t,(p.x,p.y,p.z),tilt,yaw,s.data,vel,(w.x,w.y,w.z),angles)

    def sample(self):
        with self.lock:
            try:
                return self._sample(self.rospy.Time.now().to_sec())
            except ValueError as e:
                raise EnvironmentError_(str(e)) from e

    def state(self):
        with self.lock:
            t,msg=self.cache.get("state",(-1,None))
            if msg is None or not 0 <= self.rospy.Time.now().to_sec()-t <= self.t["odom"]:
                raise EnvironmentError_("飛行状態が不明")
            return msg.data

    def clock(self):
        if not self.core.alive() or not self.launch.alive() or self.rospy.is_shutdown():
            raise EnvironmentError_("ROS/Gazebo終了")
        t=self.rospy.Time.now().to_sec()
        if self.clock_last is not None and t<self.clock_last:
            raise EnvironmentError_("シミュレーション時刻逆行")
        if t!=self.clock_last:
            self.clock_wall=time.monotonic()
            self.clock_last=t
        if time.monotonic()-self.clock_wall>self.t["clock"]:
            raise EnvironmentError_("シミュレーション時刻停止")
        return t

    def wait(self,seconds,check,label):
        start=self.clock()
        while self.clock()-start<=seconds:
            if check():
                return
            time.sleep(.005)
        raise EnvironmentError_(label+"タイムアウト")

    def drain(self):
        with self.lock:
            if self.overflow:
                raise EnvironmentError_("サンプルバッファあふれ")
            rows=list(self.queue)
            self.queue.clear()
        return rows

    def clear_samples(self):
        with self.lock:
            self.queue.clear()
            self.overflow=False

    def publish(self,pos,yaw=False,stamp=None):
        msg=self.FlightNav()
        msg.header.stamp=self.rospy.Time.now() if stamp is None else self.rospy.Time.from_sec(stamp)
        msg.control_frame=msg.WORLD_FRAME
        msg.target=msg.COG
        msg.pos_xy_nav_mode=msg.POS_VEL_MODE
        msg.pos_z_nav_mode=msg.POS_VEL_MODE
        msg.yaw_nav_mode=msg.POS_MODE if yaw else msg.NO_NAVIGATION
        msg.target_yaw=0.
        msg.target_pos_x,msg.target_pos_y,msg.target_pos_z=pos
        msg.target_vel_x=msg.target_vel_y=msg.target_vel_z=0.
        if self.pubs["nav"].get_num_connections()==0:
            raise EnvironmentError_("飛行指令購読者なし")
        self.pubs["nav"].publish(msg)
        self.target=tuple(pos)

    def prepare(self):
        # ARM_OFFから開始。基準ゲインは離陸前にセット。
        print("[離陸準備] 開始",flush=True)
        if self.state()!=0:
            raise EnvironmentError_("ARM_OFFでない")
        self.gains(self.cfg["baseline_xy"])
        # ゲイン変更の一時停止後に時計チェックを再開。
        self.clock_wall=time.monotonic()
        cmd=self.JointState()
        cmd.header.stamp=self.rospy.Time.now()
        cmd.name=list(self.cfg["joints"])
        cmd.position=list(self.cfg["joints"].values())
        self.pubs["joints"].publish(cmd)
        h=self.cfg["hover"]
        def form():
            return all(k in self.sample().joints and abs(self.sample().joints[k]-v)<=h["joint"] for k,v in self.cfg["joints"].items())
        self.wait(self.t["joints"],form,"機体形状")
        self.pubs["start"].publish(self.Empty())
        self.wait(self.t["arm"],lambda:self.state()==2,"アーミング")
        rpy=self.Vector3Stamped()
        rpy.header.stamp=self.rospy.Time.now()
        self.pubs["rpy"].publish(rpy)
        print("[離陸] 開始",flush=True)
        self.pubs["takeoff"].publish(self.Empty())
        self.wait(self.t["takeoff"],lambda:self.state()==5,"離陸")
        print("[離陸] 完了",flush=True)
        self.publish(self.cfg["origin"],yaw=True)
        self.wait_hover("基準ホバリング")

    def wait_hover(self, label):
        """詳細はファイルに保存し、コンソールには開始・未達・成立・異常だけ表示。"""
        print(f"[{label}] 開始",flush=True)
        self.clear_samples()
        h = self.cfg["hover"]
        hold=Hold(self.cfg["limits"]["sample_gap"],h["hold"])
        start=self.clock()
        last_report=-math.inf
        count=0
        best=0.
        bad_counts=collections.Counter()
        gap_count=0
        max_gap=0.
        latest=None
        columns=None

        def output(now, force=False):
            nonlocal last_report
            if not force and now-last_report<2.:
                return
            last_report=now
            current = 0. if hold.since is None or hold.last is None else hold.last-hold.since
            bad=[] if columns is None else [
                f"{k}={v['value']:.4f} (上限 {v['limit']})" if isinstance(v["value"],(float,int)) else f"{k}=未取得"
                for k,v in columns.items() if not v["ok"]]
            with self.lock:
                pt, pid = self.cache.get("pid",(-1,None))
                pid_targets = None if pid is None or not 0 <= now-pt <= self.t["odom"] else {
                    axis:{"目標位置":float(getattr(pid,axis).target_p),"偏差":float(getattr(pid,axis).err_p)}
                    for axis in "xyz"}
            report={"起動番号":self.generation,"段階":label,"経過_sim_s":round(now-start,3),
                    "計測数":count,"連続成立秒":round(current,3),"最長成立秒":round(best,3),
                    "最大サンプル間隔秒":round(max_gap,4),"サンプル間隔超過数":gap_count,
                    "未達回数":dict(bad_counts),"実測":None if latest is None else latest.__dict__,
                    "判定値":columns,"PID位置目標":pid_targets}
            with (self.directory/"hover_diagnostics.jsonl").open("a",encoding="utf-8") as f:
                f.write(json.dumps(report,ensure_ascii=False)+"\n")
            # 正常な定期報告はファイルだけ。実際の未達項目を最大2秒間隔で表示。
            if bad and not force:
                print(f"[{label}] 未達 ({now-start:.1f}s): "+" / ".join(bad),flush=True)

        while True:
            now=self.clock()
            self.sample()
            for s in self.drain():
                if s.t < start:
                    continue
                if hold.last is not None:
                    gap=s.t-hold.last
                    max_gap=max(max_gap,gap)
                    if gap<0 or gap>hold.gap:
                        gap_count+=1
                latest=s
                columns=hover_details(s,self.cfg)
                count+=1
                bad_counts.update(k for k,v in columns.items() if not v["ok"])
                ok=hold.observe(s.t,all(v["ok"] for v in columns.values()))
                if hold.since is not None:
                    best=max(best,s.t-hold.since)
                if ok:
                    output(now,True)
                    print(f"[{label}] 成立",flush=True)
                    return
            if now-start>=self.t["hover"]:
                output(now,True)
                bad_summary="、".join(f"{k} {v}回" for k,v in bad_counts.items()) or "なし"
                print(f"[{label}] タイムアウト：最長連続成立 {best:.2f}/{h['hold']:.2f}s、未達項目: {bad_summary}"
                      +(f"、計測間隔超過 {gap_count}回" if gap_count else ""),flush=True)
                raise HoverTimeout(label+"タイムアウト")
            output(now)
            time.sleep(.005)

    def pid_snapshot(self):
        with self.lock:
            t,msg=self.cache.get("pid",(-1,None))
            if msg is None or not 0<=self.rospy.Time.now().to_sec()-t<=self.t["odom"]:
                raise EnvironmentError_("PID debug情報が古い/欠落")
            return {a:{v:list(getattr(getattr(msg,a),v)) for v in ("p_term","i_term","d_term")}
                    for a in ("x","y","z","roll","pitch","yaw")}

    def begin_bag(self,bag):
        if bag.exists() or Path(str(bag)+".active").exists():
            raise EnvironmentError_("既存bagとの重複")
        name="pid_bag_"+bag.stem
        self.bag=Process(["rosbag","record","-O",str(bag),"__name:="+name]+TOPICS,
                         self.directory/"process_logs"/(bag.stem+".log"))
        deadline=time.monotonic()+self.t["bag"]
        while time.monotonic()<deadline:
            if not self.bag.alive():
                raise EnvironmentError_("rosbag record起動失敗")
            # 全トピックの購読登録を確認。実データはクローズ後に確認。
            _,sub,_=self.master.getSystemState()
            registered={t for t,nodes in sub if "/"+name in nodes}
            if set(TOPICS)<=registered and Path(str(bag)+".active").exists():
                print("[rosbag] 記録開始",flush=True)
                return
            time.sleep(.02)
        raise EnvironmentError_("rosbag準備タイムアウト")

    def end_bag(self,bag,start=None,end=None):
        if self.bag is None:
            return "未作成",{}
        self.bag.stop(self.t["bag"])
        self.bag=None
        if not bag.exists():
            raise EnvironmentError_("rosbagが正常終了していない")
        report=self.rpc("bag",{"path":str(bag),"start":start,"end":end,"gap":self.t["odom"]},timeout=self.t["bag"])
        counts=report["counts"]
        missing=[t for t in TOPICS if counts.get(t,0)<1]
        if missing:
            raise EnvironmentError_("rosbagのトピック欠落: "+",".join(missing))
        bad=[t for t,v in report["quality"].items() if v["max_gap"] is None or v["max_gap"]>self.t["odom"]+1e-9]
        if bad:
            raise EnvironmentError_("rosbagの時系列欠落: "+",".join(bad))
        print("[rosbag] 保存・確認完了",flush=True)
        return "正常",report

    def trajectory(self, reference, start, monitor):
        interval,pre,post=reference["interval"],reference["pre"],reference["post"]
        origin=self.cfg["origin"]
        waypoints=reference["waypoints"]
        points=[tuple(a+b for a,b in zip(origin,w)) for w in waypoints]
        windows=path_windows(points)
        commands=[(start+pre+i*interval,p) for i,p in enumerate(points)]
        end=commands[-1][0]+post
        # 事前ホバリングは点0。計測時刻で有効なWaypointを選ぶ。
        history=[(start,0)]
        j=0
        maxlate=0.
        print("[事前ホバリング] 開始",flush=True)
        while True:
            now=self.clock()
            self.sample()
            if now-start>self.t["trajectory"]:
                monitor.stop(UNKNOWN,"軌道実行タイムアウト")
                break
            for s in self.drain():
                if s.t>end:
                    continue
                active=next((i for t,i in reversed(history) if s.t>=t),0)
                monitor.observe(s,points[active],windows[active])
            if monitor.status is not None:
                break
            if now<=end and self.state()!=5:
                monitor.stop(FAIL,"飛行状態異常")
                break
            if j<len(commands) and now>=commands[j][0]:
                due,target=commands[j]
                late=now-due
                maxlate=max(maxlate,late)
                if late>self.cfg["limits"]["command_lateness"]:
                    monitor.stop(UNKNOWN,"指令遅延が許容範囲外")
                    break
                if j==0:
                    print("[基準軌道] 開始",flush=True)
                # 同一目標は既存軌道同様に再送しない。
                if target!=self.target:
                    self.publish(target,stamp=now)
                # 同一点の滞在でも区間は更新する。古い線分を残し続けない。
                history.append((now,j))
                j+=1
                if j==len(commands):
                    print("[事後ホバリング] 開始",flush=True)
            if now>=end and j==len(commands):
                # 終端付近の最後の受信分が揃うまで（判定窓は延長しない）。
                if monitor.last is not None and monitor.last>=end-self.cfg["limits"]["sample_gap"]:
                    break
                if now>end+self.cfg["limits"]["sample_gap"]:
                    break
            time.sleep(.002)
        status,reason=monitor.finish()
        if status==PASS:
            print("[事後ホバリング] 完了",flush=True)
        return status,reason,maxlate

    def land(self):
        # 正常/飛行継続可能なら基準へ復元して着陸。異常状態では再起動へ。
        state=self.state()
        if state==0:
            return
        if state!=5:
            raise EnvironmentError_("着陸復旧不可: state="+str(state))
        print("[着陸] 開始",flush=True)
        self.gains(self.cfg["baseline_xy"])
        self.clock_wall=time.monotonic()
        self.pubs["land"].publish(self.Empty())
        self.wait(self.t["land"],lambda:self.state()==0,"着陸・モータ停止")
        print("[着陸] 完了（モータ停止）",flush=True)

    def execute(self,condition,bag,ref):
        rows={}
        status,reason=UNKNOWN,"未実行"
        monitor=None
        begin=None
        wall=None
        needs_restart=False
        try:
            if shutil.disk_usage(self.directory).free < self.cfg["simulation"]["min_free_gb"]*1024**3:
                raise EnvironmentError_("保存空き容量不足")
            self.prepare()
            # 基準ホバリング成立後にrosbagの記録を開始する。
            self.begin_bag(bag)
            s=self.sample()
            rows["事前ホバリング実測"]=json.dumps(s.__dict__,ensure_ascii=False)
            rows["事前PID項"]=json.dumps(self.pid_snapshot())
            self.clear_samples()
            actual=self.gains(condition,keep_paused=True)
            self.clock_wall=time.monotonic()
            for a,label in (("xy","XY"),("z","Z")):
                for k,g in zip(KEYS,("Kp","Ki","Kd")):
                    rows["反映"+label+"_"+g]=actual[a][k]
            rows["固定制御設定"]=json.dumps({a:actual[a] for a in AXES if a!="xy"},ensure_ascii=False)
            print("[ゲイン設定] 反映確認完了",flush=True)
            # 設定・読戻し直後から共通の事前1秒と軌道実行。
            begin=self.rospy.Time.now().to_sec()
            wall=time.monotonic()
            rows["ゲイン反映時刻_sim_s"]=begin
            rows["軌道開始時刻_sim_s"]=begin+ref["pre"]
            end=begin+ref["pre"]+(len(ref["waypoints"])-1)*ref["interval"]+ref["post"]
            # 最終目標点への距離を、全評価28秒の終了直前の固定窓で判定する。
            monitor=Monitor(self.cfg,begin,end-self.cfg["limits"]["final_hold"],end)
            self.clear_samples()
            self.rpc("unpause")
            self.clock_wall=time.monotonic()
            if self.state()!=5:
                status,reason=FAIL,"ゲイン変更直後に飛行状態異常"
            else:
                status,reason,late=self.trajectory(ref,begin,monitor)
                rows["最大指令遅延_s"]=late
            rows["評価終了時刻_sim_s"]=min(end,self.rospy.Time.now().to_sec())
            rows["実測リアルタイムファクタ"]=max(0,rows["評価終了時刻_sim_s"]-begin)/max(.001,time.monotonic()-wall)
            # 競合する動的ゲイン変更がなかったか確認。
            after=self.gains()
            self.verify(after,{**{a:self.cfg["baseline_"+a] for a in AXES},"xy":condition})
            if any(after[a]!=actual[a] for a in AXES):
                raise EnvironmentError_("試行中のゲインまたはフラグ変更")
            current=self.rospy.get_param("/dragon/controller",{})
            if {k:v for k,v in current.items() if k!="xy"}!=self.fixed_controller or self.rospy.get_param("/dragon/servo_controller",{})!=self.fixed_servo:
                raise EnvironmentError_("探索対象外のコントローラ設定変更")
        except KeyboardInterrupt:
            # 中断は有効な試行にも判定不能回数にも数えない。
            raise
        except HoverTimeout as e:
            status,reason=UNKNOWN,str(e)
            needs_restart=False  # まず着陸で復旧を試みる
        except (EnvironmentError_,RuntimeError,ValueError) as e:
            status,reason=UNKNOWN,str(e)
            needs_restart=True
        finally:
            if monitor:
                rows.update(monitor.metrics())
            if begin is not None and "実測リアルタイムファクタ" not in rows:
                rows["実測リアルタイムファクタ"]=max(0,self.rospy.Time.now().to_sec()-begin)/max(.001,time.monotonic()-wall)
            try:
                rows["rosbag確認"],quality=self.end_bag(bag,begin,rows.get("評価終了時刻_sim_s"))
                rows["rosbag品質"]=json.dumps(quality,ensure_ascii=False)
            except EnvironmentError_ as e:
                rows["rosbag確認"]="異常"
                status,reason=UNKNOWN,reason+" / "+str(e)
                needs_restart=True
        # ここから復旧。判定と着陸は分離する。
        try:
            if needs_restart:
                raise EnvironmentError_("環境異常のため再起動")
            self.land()
            rows["着陸結果"]="モータ停止"
            rows["復旧方法"]="基準ゲイン復元・着陸"
        except (EnvironmentError_,RuntimeError,ValueError) as e:
            rows["着陸結果"]=str(e)
            rows["復旧方法"]="Gazebo・DRAGON再起動"
            needs_restart=True
        return status,reason,rows,needs_restart
