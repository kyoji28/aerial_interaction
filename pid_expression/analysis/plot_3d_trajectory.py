#!/usr/bin/env python3
"""rosbagからDRAGONのCoGのXYZ目標位置と実軌道を可視化する。"""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import rosbag

NAV_TOPIC = "/dragon/uav/nav"
ODOM_TOPIC = "/dragon/uav/cog/odom"


def read_bag(path, absolute=False):
    """世界座標系のCoG位置指令と実位置を読み込む。"""
    target, actual = [], []
    with rosbag.Bag(str(path), "r") as bag:
        for topic, msg, t in bag.read_messages(topics=[NAV_TOPIC, ODOM_TOPIC]):
            # XY・Zの両方に有効な位置指令があるメッセージを使用する。
            if topic == NAV_TOPIC:
                modes = (msg.POS_MODE, msg.POS_VEL_MODE)
                if (msg.control_frame == msg.WORLD_FRAME and msg.target == msg.COG
                        and msg.pos_xy_nav_mode in modes and msg.pos_z_nav_mode in modes):
                    target.append([t.to_sec(), msg.target_pos_x, msg.target_pos_y, msg.target_pos_z])
            elif topic == ODOM_TOPIC:
                p = msg.pose.pose.position
                actual.append([t.to_sec(), p.x, p.y, p.z])
    if not target or not actual:
        raise ValueError(f"{path}: 有効なXYZ位置指令またはOdometryがありません")
    target, actual = np.array(target), np.array(actual)
    if not (np.isfinite(target).all() and np.isfinite(actual).all()):
        raise ValueError(f"{path}: NaN/Infが含まれています")
    # 両トピックでbagの記録時刻を使用し、最初の指令をt=0とする。
    # 相対座標でも共通の原点を引くため、初期位置偏差は残る。
    origin = target[0].copy()
    if absolute:
        origin[1:] = 0.0
    return target - origin, actual - origin


def select_window(target, actual, before, after):
    """表示区間を切り出し、最終目標値を表示終了まで保持する。"""
    end = min(actual[-1, 0], after) if after is not None else actual[-1, 0]
    actual = actual[(actual[:, 0] >= -before) & (actual[:, 0] <= end)]
    if not len(actual) or end < 0 or not np.any(actual[:, 0] >= 0):
        raise ValueError("指定区間に最初の指令以降のOdometryがありません")
    target = target[target[:, 0] <= end]
    if target[-1, 0] < end:
        target = np.vstack((target, [end, *target[-1, 1:]]))
    return target, actual


def position_error(target, actual):
    """各Odometry時刻で有効な目標値を選び、目標−実位置を求める。"""
    # 線形補間ではなく、直前の指令値を使う（ゼロ次ホールド）。
    actual = actual[actual[:, 0] >= target[0, 0]]
    index = np.searchsorted(target[:, 0], actual[:, 0], side="right") - 1
    error = target[index, 1:] - actual[:, 1:]
    return actual[:, 0], error


def waypoints(target):
    """空間軌跡用：連続する同一目標点だけを除く。"""
    xyz = target[:, 1:]
    keep = np.r_[True, np.any(np.diff(xyz, axis=0) != 0, axis=1)]
    return xyz[keep]


def plot_response(data, before, after, output, absolute=False):
    """空間軌跡と位置応答を2枚のPNGに保存する。"""
    prefix = "World" if absolute else "Relative"
    names = [f"{prefix} {axis} [m]" for axis in "XYZ"]
    fig = plt.figure(figsize=(11, 10))
    ax3 = fig.add_subplot(221, projection="3d")
    planes = [fig.add_subplot(n) for n in (222, 223, 224)]
    fig_time, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)

    for target, actual, label in data:
        p = waypoints(target)
        t, xyz = actual[:, 0], actual[:, 1:]
        line, = ax3.plot(*xyz.T, label=f"{label} actual")
        color = line.get_color()
        ax3.plot(*p.T, "o--", color=color, markersize=4, label=f"{label} waypoints")
        ax3.scatter(*xyz[0], marker="s", color=color)
        ax3.scatter(*xyz[-1], marker="x", color=color)
        for axis, (i, j) in zip(planes, [(0, 1), (0, 2), (1, 2)]):
            axis.plot(xyz[:, i], xyz[:, j], color=color, label=f"{label} actual")
            axis.plot(p[:, i], p[:, j], "o--", color=color, markersize=4, label=f"{label} waypoints")
            axis.plot(xyz[0, i], xyz[0, j], "s", color=color, markerfacecolor="none")
            axis.plot(xyz[-1, i], xyz[-1, j], "x", color=color)
        for j in range(3):
            axes[j].step(target[:, 0], target[:, j + 1], where="post", linestyle="--",
                         color=color, label=f"{label} target")
            axes[j].plot(t, xyz[:, j], color=color, label=f"{label} actual")
        te, error = position_error(target, actual)
        axes[3].plot(te, np.linalg.norm(error, axis=1), color=color, label=label)

    ax3.set(xlabel=names[0], ylabel=names[1], zlabel=names[2], title="3D trajectory")
    # 空間グラフの各軸の1 mを同じ長さにする（Matplotlib 3.3以降）。
    if hasattr(ax3, "set_box_aspect"):
        spans = [abs(b - a) for a, b in (ax3.get_xlim3d(), ax3.get_ylim3d(), ax3.get_zlim3d())]
        ax3.set_box_aspect(spans)
    for axis, (i, j) in zip(planes, [(0, 1), (0, 2), (1, 2)]):
        axis.set(xlabel=names[i], ylabel=names[j], title=f"{'XYZ'[i]}{'XYZ'[j]} plane")
        axis.set_aspect("equal", adjustable="box")
    for axis in [ax3, *planes, *axes]:
        axis.grid(True, alpha=0.3)
        axis.legend(fontsize=8)
    for j in range(3):
        axes[j].set_ylabel(names[j])
    axes[0].set_title("Position response (step target)")
    axes[3].set(ylabel="3D error [m]", xlabel="Time after first position command [s]")
    for axis in axes:
        axis.axvline(0, color="gray", linestyle=":", linewidth=1)
    axes[-1].set_xlim(left=-before, right=after)
    fig.suptitle("Waypoint connections are guides, not continuous commands; square: start, x: end")
    output.parent.mkdir(parents=True, exist_ok=True)
    for figure, path in [(fig, output), (fig_time, output.with_name(output.stem + "_response.png"))]:
        figure.tight_layout()
        figure.savefig(path, dpi=180)
        print(f"Saved: {path}")
    return fig, fig_time


def save_html(data, output, absolute=False):
    """任意：Plotlyで回転・拡大できる3次元軌跡をHTMLに保存する。"""
    import plotly.graph_objects as go

    fig = go.Figure()
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    for i, (target, actual, label) in enumerate(data):
        color = colors[i % len(colors)]
        for xyz, name, mode, dash in [(actual[:, 1:], "actual", "lines", "solid"),
                                      (waypoints(target), "waypoints", "lines+markers", "dash")]:
            fig.add_trace(go.Scatter3d(x=xyz[:, 0], y=xyz[:, 1], z=xyz[:, 2],
                                      name=f"{label} {name}", mode=mode,
                                      line=dict(color=color, dash=dash), marker=dict(size=4)))
    prefix = "World" if absolute else "Relative"
    fig.update_layout(title="3D trajectory (waypoint connections are guides)",
                      scene=dict(xaxis_title=f"{prefix} X [m]", yaxis_title=f"{prefix} Y [m]",
                                 zaxis_title=f"{prefix} Z [m]", aspectmode="data"))
    path = output.with_suffix(".html")
    fig.write_html(str(path), include_plotlyjs=True)
    print(f"Saved: {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path, help="rosbagファイル")
    parser.add_argument("--labels", nargs="+", help="各bagの凡例名")
    parser.add_argument("--before", type=float, default=0.0, help="最初の指令前の表示時間 [s]")
    parser.add_argument("--after", type=float, help="最初の指令後の表示時間 [s]")
    parser.add_argument("--output", type=Path, help="空間軌跡PNGの保存先")
    parser.add_argument("--absolute", action="store_true", help="絶対座標で描画")
    parser.add_argument("--no-show", action="store_true", help="保存のみ行う")
    parser.add_argument("--html", action="store_true", help="操作可能なHTMLも保存（Plotlyが必要）")
    args = parser.parse_args()
    if args.labels is not None and len(args.labels) != len(args.bags):
        parser.error("--labelsはbagの数と同じ数を指定してください")
    if not np.isfinite(args.before) or args.before < 0:
        parser.error("--beforeは0以上の有限値にしてください")
    if args.after is not None and (not np.isfinite(args.after) or args.after <= 0):
        parser.error("--afterは正の有限値にしてください")
    paths = [p.expanduser() for p in args.bags]
    for path in paths:
        if not path.is_file():
            parser.error(f"bagが見つかりません: {path}")
    labels = args.labels or [p.stem for p in paths]
    output = (args.output or Path(f"{paths[0].stem}_trajectory_3d.png" if len(paths) == 1
                                  else "compare_trajectory_3d.png")).expanduser()
    if output.suffix.lower() != ".png":
        parser.error("--outputには.pngを指定してください")
    try:
        data = []
        for path, label in zip(paths, labels):
            target, actual = read_bag(path, args.absolute)
            target, actual = select_window(target, actual, args.before, args.after)
            data.append((target, actual, label))
        figures = plot_response(data, args.before, args.after, output, args.absolute)
        if args.html:
            save_html(data, output, args.absolute)
    except (ValueError, OSError, ImportError, rosbag.ROSBagException) as exc:
        parser.exit(1, f"Error: {exc}\n")
    if not args.no_show:
        plt.show()
    for fig in figures:
        plt.close(fig)


if __name__ == "__main__":
    main()
