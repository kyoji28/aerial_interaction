#!/usr/bin/env python3
"""時間制限をプロセス単位で適用するためのROSサービス用補助プロセス。"""
import json
import sys
import math

AXES = ("xy","z","roll_pitch","yaw")
KEYS = ("p_gain","i_gain","d_gain")


def same(a,b):
    return math.isclose(float(a),float(b),rel_tol=0.,abs_tol=1e-8)


def main():
    op = sys.argv[1]
    args = json.loads(sys.argv[2]) if len(sys.argv)>2 else {}
    if op == "bag":
        import rosbag
        with rosbag.Bag(args["path"],"r") as bag:
            info=bag.get_type_and_topic_info().topics
            counts={k:v.message_count for k,v in info.items()}
            quality={}
            if args.get("start") is not None and args.get("end") is not None:
                start,end=args["start"],args["end"]
                sampled=["/dragon/uav/cog/odom","/dragon/uav/baselink/odom","/dragon/flight_state",
                         "/dragon/joint_states","/dragon/debug/pose/pid","/tf"]
                timestamps={t:[] for t in sampled}
                for topic,msg,stamp in bag.read_messages(topics=sampled):
                    t=stamp.to_sec()
                    if start-args["gap"]<=t<=end+args["gap"]:
                        timestamps[topic].append(t)
                for topic,ts in timestamps.items():
                    ts=sorted(set(ts))
                    if not ts:
                        quality[topic]={"samples":0,"max_gap":None}
                    else:
                        quality[topic]={"samples":len(ts),"max_gap":max([0.,ts[0]-start,end-ts[-1]]+[b-a for a,b in zip(ts,ts[1:])])}
            return {"counts":counts,"quality":quality}
    import rospy
    from dynamic_reconfigure.client import Client
    from std_srvs.srv import Empty
    from gazebo_msgs.srv import GetPhysicsProperties, SetPhysicsProperties
    rospy.init_node("pid_range_rpc",anonymous=True,disable_signals=True)
    if not rospy.get_param("/use_sim_time",False):
        raise RuntimeError("シミュレーション専用")
    if op == "speed":
        get=rospy.ServiceProxy("/gazebo/get_physics_properties",GetPhysicsProperties)
        set_=rospy.ServiceProxy("/gazebo/set_physics_properties",SetPhysicsProperties)
        before=get()
        if not before.success or not same(before.time_step,args["step"]):
            raise RuntimeError("既存worldの物理刻みを確認できない")
        rate=args["speed"]/before.time_step
        result=set_(before.time_step,rate,before.gravity,before.ode_config)
        if not result.success:
            raise RuntimeError(result.status_message)
        after=get()
        if not after.success or not same(after.time_step,before.time_step) or not same(after.max_update_rate,rate) or after.gravity!=before.gravity or after.ode_config!=before.ode_config:
            raise RuntimeError("物理設定の固定を確認できない")
        return {"time_step":after.time_step,"max_update_rate":after.max_update_rate,
                "gravity":str(after.gravity),"ode_config":str(after.ode_config)}
    if op == "unpause":
        rospy.ServiceProxy("/gazebo/unpause_physics",Empty)()
        return True
    if op in ("get","set"):
        clients={axis:Client("/dragon/controller/"+axis,timeout=2) for axis in AXES}
        before={axis:clients[axis].get_configuration(timeout=2) for axis in AXES}
        if op=="set":
            client=clients["xy"]
            target=args["target"]
            # controllerのcfgPidCallbackはlevelをswitchする。
            # flagと複数ゲインを同時に変更するとORされたlevelになり更新されない。
            # Gazeboの物理計算を停止して各項を独立変更する。
            rospy.ServiceProxy("/gazebo/pause_physics",Empty)()
            keep_paused=False
            try:
                client.update_configuration({"pid_control_flag":True})
                for k,v in zip(KEYS,target):
                    result=client.update_configuration({k:float(v)})
                    if not same(result[k],v):
                        raise RuntimeError("ゲイン設定値不一致: "+k)
                after=client.get_configuration(timeout=2)
                if any(not same(after[k],v) for k,v in zip(KEYS,target)):
                    raise RuntimeError("ゲイン読戻し不一致")
                keep_paused=args.get("keep_paused",False)
            finally:
                if not keep_paused:
                    rospy.ServiceProxy("/gazebo/unpause_physics",Empty)()
        values={axis:clients[axis].get_configuration(timeout=2) for axis in AXES}
        return {axis:{k:v for k,v in values[axis].items() if k in KEYS or k=="pid_control_flag"} for axis in AXES}
    raise ValueError(op)

if __name__=="__main__":
    try:
        print("RPC_RESULT="+json.dumps(main(),ensure_ascii=False),flush=True)
    except Exception as e:
        print(str(e),file=sys.stderr)
        sys.exit(1)
