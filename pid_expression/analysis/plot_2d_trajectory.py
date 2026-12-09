#!/usr/bin/env python3
"""rosbagからDRAGONのCoGのXY目標軌道と実軌道を比較する。"""

import argparse
import math
from bisect import bisect_right
from pathlib import Path

import matplotlib.pyplot as plt
import rosbag

NAV_TOPIC = "/dragon/uav/nav"
ODOM_TOPIC = "/dragon/uav/cog/odom"


def read_bag(path, absolute=False):
    """有効なXY位置指令とCoG実位置を読み込み、時刻・座標の基準をそろえる。"""
    target, actual = [], []

    with rosbag.Bag(str(path), "r") as bag:
        for topic, msg, t in bag.read_messages(topics=[NAV_TOPIC, ODOM_TOPIC]):
            # rosbagの記録時刻を使い、指令とOdometryの時間基準を統一する。
            if topic == NAV_TOPIC:
                # 世界座標系でCoGに送ったXY位置指令のみを使用する。
                if (msg.control_frame == msg.WORLD_FRAME
                        and msg.target == msg.COG
                        and msg.pos_xy_nav_mode in (msg.POS_MODE, msg.POS_VEL_MODE)):
                    target.append((t.to_sec(), msg.target_pos_x, msg.target_pos_y))
            elif topic == ODOM_TOPIC:
                p = msg.pose.pose.position
                actual.append((t.to_sec(), p.x, p.y))

    if not target:
        raise ValueError(f"{path}: 有効なXY位置指令がありません")
    if not actual:
        raise ValueError(f"{path}: CoGの位置データがありません")
    if not all(math.isfinite(v) for row in target + actual for v in row):
        raise ValueError(f"{path}: 時刻または位置にNaN/Infが含まれています")

    # 最初の有効な指令をt=0とする。通常は事前ホバリングの指令時刻。
    t0, x0, y0 = target[0]
    # デフォルトは最初の目標位置を原点とする相対座標。
    # 実位置も同じ原点を使い、追従誤差を消さないようにする。
    if absolute:
        x0, y0 = 0.0, 0.0

    def normalize(samples):
        return [(t - t0, x - x0, y - y0) for t, x, y in samples]

    return normalize(target), normalize(actual)


def select_window(target, actual, before, after):
    """表示区間を切り出し、区間内の目標位置をゼロ次ホールドで表現する。"""
    # 実位置の記録が終わった後まで、応答が存在するようには描かない。
    end = min(actual[-1][0], after) if after is not None else actual[-1][0]
    start = -before
    if end < 0:
        raise ValueError("最初の指令以降のOdometryがありません")

    actual_window = [row for row in actual if start <= row[0] <= end]
    if not actual_window:
        raise ValueError("指定した表示区間にOdometryがありません")

    # 最初の指令より前は目標値が不明なので、目標線を描かない。
    target_start = max(start, target[0][0])
    times = [row[0] for row in target]
    index = bisect_right(times, target_start) - 1
    _, x, y = target[index]
    target_window = [(target_start, x, y)]
    target_window.extend(row for row in target[index + 1:] if row[0] <= end)

    # 最終指令は次の指令がない限り保持されると仮定し、表示終了まで延長する。
    t, x, y = target_window[-1]
    if t < end:
        target_window.append((end, x, y))

    return target_window, actual_window


def plot_response(paths, labels, before, after, output, absolute=False):
    """XY平面とX・Y時系列を1枚の画像に描画する。"""
    fig = plt.figure(figsize=(12, 7))
    grid = fig.add_gridspec(2, 2, width_ratios=[1, 1.25])
    ax_xy = fig.add_subplot(grid[:, 0])
    ax_x = fig.add_subplot(grid[0, 1])
    ax_y = fig.add_subplot(grid[1, 1], sharex=ax_x)

    for path, label in zip(paths, labels):
        target, actual = read_bag(path, absolute)
        target, actual = select_window(target, actual, before, after)
        tt, tx, ty = zip(*target)
        at, ax, ay = zip(*actual)

        # bagごとに色を変え、同じbagの目標値と実位置には同じ色を使う。
        line, = ax_xy.plot(ax, ay, label=f"{label} actual", linewidth=1.6)
        color = line.get_color()

        # XY図では指令点を破線で結ぶ。実際の連続的な目標軌道ではない。
        # 同じ座標が連続する保持区間は、点を重複して描かない。
        points = [(tx[0], ty[0])]
        for point in zip(tx[1:], ty[1:]):
            if point != points[-1]:
                points.append(point)
        px, py = zip(*points)
        ax_xy.plot(px, py, "o--", color=color, markersize=4,
                   label=f"{label} target waypoints")
        # 実軌道の開始点と終了点を異なるマーカーで示す。
        ax_xy.plot(ax[0], ay[0], marker="s", color=color, linestyle="None",
                   markersize=6, markerfacecolor="none")
        ax_xy.plot(ax[-1], ay[-1], marker="x", color=color, linestyle="None",
                   markersize=7)

        # 時系列では目標値をステップ線で、実位置を連続線で描く。
        for axis, desired, measured in ((ax_x, tx, ax), (ax_y, ty, ay)):
            axis.step(tt, desired, where="post", linestyle="--", color=color,
                      label=f"{label} target")
            axis.plot(at, measured, color=color, label=f"{label} actual")

    # XY平面の1 mがX・Y方向で同じ長さになるようにする。
    prefix = "World" if absolute else "Relative"
    ax_xy.set_title("XY trajectory (square: start, x: end)")
    ax_xy.set_xlabel(f"{prefix} X [m]")
    ax_xy.set_ylabel(f"{prefix} Y [m]")
    ax_xy.set_aspect("equal", adjustable="box")
    ax_x.set_title("Position response")
    ax_x.set_ylabel(f"{prefix} X [m]")
    ax_y.set_ylabel(f"{prefix} Y [m]")
    ax_y.set_xlabel("Time after first position command [s]")
    ax_x.tick_params(labelbottom=False)

    for axis in (ax_x, ax_y):
        axis.axvline(0, color="gray", linestyle=":", linewidth=1)
    ax_y.set_xlim(left=-before, right=after)

    for axis in (ax_xy, ax_x, ax_y):
        axis.grid(True, alpha=0.3)
        axis.legend(fontsize=8)

    # 保存先のディレクトリが存在しない場合は作成する。
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=180)
    print(f"Saved: {output}")
    return fig


def main():
    # 既存のplot_1d_trajectory.pyと同様のコマンドライン引数を使用する。
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path, help="rosbagファイル")
    parser.add_argument("--labels", nargs="+", help="各bagの凡例名")
    parser.add_argument("--before", type=float, default=0.0,
                        help="最初の指令前の表示時間 [s]（デフォルト: 0）")
    parser.add_argument("--after", type=float, help="最初の指令後の表示時間 [s]")
    parser.add_argument("--output", type=Path, help="PNGの保存先")
    parser.add_argument("--absolute", action="store_true", help="WORLD_FRAMEの絶対座標で描画")
    parser.add_argument("--no-show", action="store_true", help="保存のみ行う")
    args = parser.parse_args()

    if args.labels is not None and len(args.labels) != len(args.bags):
        parser.error("--labelsはbagの数と同じ数を指定してください")
    if not math.isfinite(args.before) or args.before < 0:
        parser.error("--beforeは0以上の有限値にしてください")
    if args.after is not None and (not math.isfinite(args.after) or args.after <= 0):
        parser.error("--afterは0より大きい有限値にしてください")

    paths = [p.expanduser() for p in args.bags]
    for path in paths:
        if not path.is_file():
            parser.error(f"bagが見つかりません: {path}")

    labels = args.labels or [p.stem for p in paths]
    output = args.output or Path(
        f"{paths[0].stem}_trajectory_2d.png" if len(paths) == 1
        else "compare_trajectory_2d.png"
    )

    try:
        fig = plot_response(paths, labels, args.before, args.after,
                            output.expanduser(), args.absolute)
    except (ValueError, OSError, rosbag.ROSBagException) as exc:
        parser.exit(1, f"Error: {exc}\n")

    if not args.no_show:
        plt.show()
    plt.close(fig)


if __name__ == "__main__":
    main()
