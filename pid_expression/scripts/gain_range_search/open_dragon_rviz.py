#!/usr/bin/env python3
"""DRAGON v1.5のrosbag再生用RVizを起動する。roscoreは先に手動起動する。"""
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

# dragon/launch/bringup.launch の既定モデル（シミュレーション、4リンク、バッテリーあり）。
MODEL = "robots/quad/v1_5_202601.gazebo.xacro"
REPLAY_TOPICS = ("/tf", "/tf_static", "/clock")


def active_publishers(system_state):
    return [(topic, tuple(nodes)) for topic, nodes in system_state[0]
            if topic in REPLAY_TOPICS and nodes]


def load_model():
    dragon = Path(subprocess.run(
        ["rospack", "find", "dragon"], check=True, capture_output=True,
        text=True, timeout=15,
    ).stdout.strip())
    model = dragon / MODEL
    config = dragon / "config/rviz_config"
    for path in (model, config):
        if not path.is_file():
            raise ValueError(f"必要なファイルが見つかりません: {path}")
    # bringupと同じxacro引数。Gazebo自体は起動しない。
    urdf = subprocess.run(
        ["rosrun", "xacro", "xacro", str(model), "robot_name:=dragon"],
        check=True, stdout=subprocess.PIPE, text=True, timeout=60,
    ).stdout
    if ET.fromstring(urdf).tag != "robot":
        raise ValueError("生成したURDFのルート要素がrobotではありません。")
    return model, config, urdf


def main():
    try:
        if any(not shutil.which(cmd) for cmd in ("rviz", "rospack", "rosrun")):
            raise RuntimeError("ROS環境をsourceし、rviz・rospack・rosrunを利用可能にしてください。")
        try:
            import rosgraph
            import rospy
        except ImportError as e:
            raise RuntimeError("ROSのPython環境が読み込まれていません。") from e
        try:
            state = rosgraph.Master("/open_dragon_rviz").getSystemState()
        except Exception as e:
            raise RuntimeError("ROS masterに接続できません。先にroscoreを起動してください。") from e
        publishers = active_publishers(state)
        if publishers:
            details = "\n".join(f"  {topic}: {', '.join(nodes)}" for topic, nodes in publishers)
            raise RuntimeError("TFまたは時計を配信するノードが既に存在します。\n"
                               f"{details}\n"
                               "競合を防ぐため、bringup・Gazebo・rosbag再生を停止してから実行してください。")

        model, config, urdf = load_model()
        rospy.set_param("/use_sim_time", True)
        rospy.set_param("/dragon/robot_description", urdf)
        print(f"モデル: {model.name}")
        print("[RViz] モデルとシミュレーション時刻の設定完了")
        print("[RViz] 起動。別ターミナルでrosbagを再生してください。", flush=True)
        return subprocess.run(["rviz", "-d", str(config)]).returncode
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError, ET.ParseError, subprocess.SubprocessError) as e:
        print(f"エラー: {e}", file=sys.stderr)
        return 1
    except Exception as e:
        print(f"ROS設定またはRViz起動に失敗しました: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
