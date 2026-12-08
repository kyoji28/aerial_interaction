#!/usr/bin/env python3
"""DRAGONのCoG XY位置指令と応答を比較する"""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import rosbag

ODOM_TOPIC = "/dragon/uav/cog/odom"
NAV_TOPIC = "/dragon/uav/nav"

def read_bag(path):
    """位置指令と実際の位置を読み込み、最初の指令をt=0にする"""
    target_time, target_x, target_y = [], [], []
    actual_time, actual_x, actual_y = [], [], []

    with rosbag.Bag(str(path), "r") as bag:
        for topic, msg, t in bag.read_messages(topics=[NAV_TOPIC, ODOM_TOPIC]):
            if topic == NAV_TOPIC:
                # WORLD_FRAME・CoGへのXY位置指令だけを抽出する
                if (msg.control_frame == msg.WORLD_FRAME
                    and msg.target == msg.COG
                    and msg.pos_xy_nav_mode in (msg.POS_MODE, msg.POS_VEL_MODE)):
                    target_time.append(t.to_sec())
                    target_x.append(msg.target_pos_x)
                    target_y.append(msg.target_pos_y)

            elif topic == ODOM_TOPIC:
                actual_time.append(t.to_sec())
                actual_x.append(msg.pose.pose.position.x)
                actual_y.append(msg.pose.pose.position.y)

        end_time = bag.get_end_time()

    if not target_time:
        raise ValueError(f"{path}:有効なXY位置指令がありません")
    if not actual_time:
        raise ValueError(f"{path}: CoGnの位置データがありません")

    # 最初の有効な指令時刻を標準にする
    t0 = target_time[0]
    target_time = [t -t0 for t in target_time]
    actual_time = [t - t0 for t in actual_time]

    # 最後の目標値をbagの記録終了時刻まで延長する
    target_time.append(end_time - t0)
    target_x.append(target_x[-1])
    target_y.append(target_y[-1])

    return target_time, target_x, target_y, actual_time, actual_x, actual_y

def plot_response(paths, labels, before, after, output):
    """各bagの目標位置と実際の位置を同じグラフに描画する"""
    fig, (ax_x, ax_y) = plt.subplots(2, 1, figsize=(11, 7), sharex=True)

    for path, label in zip(paths, labels):
        tt, tx, ty, at, ax, ay = read_bag(path)

        # bagごとに色を変え、同じbagの目標値と応答は同色にする
        line, = ax_x.plot(at, ax, label=f"{label} actual")
        color = line.get_color()
        ax_x.step(tt, tx, where="post", linestyle="--", color=color,
                  label=f"{label} target")
        ax_y.plot(at, ay, color=color, label=f"{label} actual")
        ax_y.step(tt, ty, where="post", linestyle="--", color=color,
                  label=f"{label} target")

    ax_x.set_ylabel("X position [m]")
    ax_y.set_ylabel("Y position [m]")
    ax_y.set_xlabel("Time after first command [s]")

    for axis in (ax_x, ax_y):
        axis.axvline(0, color="gray", linestyle=":")
        axis.grid(True, alpha=0.3)
        axis.legend()

    if before is not None:
        ax_y.set_xlim(left=-before)
    if after is not None:
        ax_y.set_xlim(right=after)

    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=180)
    print(f"Saved: {output}")
    return fig

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path, help="rosbagファイル")
    parser.add_argument("--labels", nargs="+", help="各bagの凡例名")
    parser.add_argument("--before", type=float, help="指令前の表示時間 [s]")
    parser.add_argument("--after", type=float, help="指令後の表示時間 [s]")
    parser.add_argument("--output", type=Path, help="PNGの保存先")
    parser.add_argument("--no-show", action="store_true", help="保存のみ行う")

    args = parser.parse_args()

    if args.labels is not None and len(args.labels) != len(args.bags):
        parser.error("--labelsはbagの数と同じ数を指定してください")
    if args.before is not None and args.before < 0:
        parser.error("--beforeは0以上にしてください")
    if args.after is not None and args.after <= 0:
        parser.error("--afterは0より大きくしてください")


    paths = [p.expanduser() for p in args.bags]
    for path in paths:
        if not path.is_file():
            parser.error(f"bagが見つかりません: {path}")

    labels = args.labels or [p.stem for p in paths]
    output = args.output or Path(
        f"{paths[0].stem}_trajectory_response.png" if len(paths) == 1
        else "compare_trajectory_response.png"
        )

    try:
        fig = plot_response(paths, labels, args.before, args.after, output.expanduser())
    except (ValueError, OSError, rosbag.ROSBagException) as e:
        parser.exit(1, f"Error: {e}\n")

    if not args.no_show:
        plt.show()
    plt.close(fig)

if __name__ == "__main__":
    main()
