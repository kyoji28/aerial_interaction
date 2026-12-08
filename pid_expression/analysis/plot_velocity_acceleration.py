#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Plot raw/smoothed CoG XY velocity and acceleration from a ROS1 bag.

Examples:
  python3 plot_velocity_acceleration.py data/run01.bag --output results
  python3 plot_velocity_acceleration.py data/run01.bag --outpu results
  python3 plot_velocity_acceleration.py data/*.bag --output results
  python3 plot_velocity_acceleration.py data/run01.bag --topic /my/odom --start 10 --duration 30
  python3 plot_velocity_acceleration.py data/run01.bag --window 61

The velocity source is nav_msgs/Odometry.twist.twist.linear.{x,y}.
Like the original jerk analyzer, bag RECORDING times are used.
Acceleration is computed by differentiating the SG-smoothed velocity
on the uniform time grid (numpy.gradient; NOT from raw velocity).
No rotation between coordinate frames is performed.
The velocity's reference frame must be checked from child_frame_id.
"""

import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter


def choose_topic(bag, requested_topic):
    """Prefer the topic used by judge_convergence.py, then unique Odometry."""
    topics = bag.get_type_and_topic_info().topics
    if requested_topic:
        if requested_topic not in topics:
            raise ValueError(f"指定トピックがrosbagにありません: {requested_topic}")
        if topics[requested_topic].msg_type != "nav_msgs/Odometry":
            raise ValueError(f"{requested_topic} はnav_msgs/Odometryではありません")
        return requested_topic

    try:
        from judge_convergence import ODOM_TOPIC
    except ImportError:
        ODOM_TOPIC = None

    if ODOM_TOPIC and ODOM_TOPIC in topics:
        if topics[ODOM_TOPIC].msg_type == "nav_msgs/Odometry":
            return ODOM_TOPIC

    candidates = [name for name, info in topics.items()
                  if info.msg_type == "nav_msgs/Odometry"]
    if len(candidates) == 1:
        return candidates[0]
    if not candidates:
        raise ValueError("nav_msgs/Odometryトピックが見つかりません")
    raise ValueError("Odometryトピックが複数あります。--topicで指定してください: "
                     + ", ".join(sorted(candidates)))


def read_velocity(bag_path, requested_topic):
    try:
        import rosbag
    except ImportError as exc:
        raise RuntimeError("ROS1のrosbagをimportできません。ROS環境をsourceしてください") from exc

    samples = []
    frames = set()
    with rosbag.Bag(str(bag_path), "r") as bag:
        topic = choose_topic(bag, requested_topic)
        for _, msg, stamp in bag.read_messages(topics=[topic]):
            v = msg.twist.twist.linear
            samples.append((float(stamp.to_sec()), float(v.x), float(v.y)))
            frames.add(msg.child_frame_id or "(unset)")

    if len(samples) < 2:
        raise ValueError("Odometryの速度データが不足しています")
    values = np.asarray(samples, dtype=float)
    if not np.isfinite(values).all():
        raise ValueError("速度または時刻にNaN/Infがあります")
    if np.any(np.diff(values[:, 0]) < 0):
        raise ValueError("rosbagの時刻が逆行しています")

    # Keep the first sample with each duplicated bag timestamp.
    values = values[np.r_[True, np.diff(values[:, 0]) > 0]]
    if len(values) < 2:
        raise ValueError("重複時刻を除去した後の速度データが不足しています")
    return values, topic, frames


def prepare_velocity(data, rate, window, polyorder):
    """Interpolate to a uniform sampling grid, then apply the same SG filter."""
    original_t = data[:, 0] - data[0, 0]
    original_vx, original_vy = data[:, 1], data[:, 2]
    gaps = np.diff(original_t)
    if np.max(gaps) > 0.2:
        raise ValueError(
            f"Odometryに{np.max(gaps):.3f}秒の欠損があります。"
            "0.2秒を超える区間の補間を避けるため中止しました"
        )

    dt = 1.0 / rate
    count = int(np.floor(original_t[-1] * rate + 1e-10)) + 1
    t = np.arange(count, dtype=float) * dt
    if len(t) < window:
        raise ValueError(f"データが短すぎます: {len(t)}点、SG窓長={window}点")

    # The filtered data uses the same 100 Hz default and SG settings as jerk analysis.
    vx = np.interp(t, original_t, original_vx)
    vy = np.interp(t, original_t, original_vy)
    vx_smooth = savgol_filter(vx, window_length=window, polyorder=polyorder,
                             deriv=0, delta=dt)
    vy_smooth = savgol_filter(vy, window_length=window, polyorder=polyorder,
                             deriv=0, delta=dt)
    # Differentiate the ALREADY SMOOTHED velocity, not the raw velocity.
    # Compute on the full series to avoid artificial edges at --start/--duration.
    accel_x = np.gradient(vx_smooth, dt, edge_order=2)
    accel_y = np.gradient(vy_smooth, dt, edge_order=2)
    return (original_t, original_vx, original_vy,
            t, vx, vy, vx_smooth, vy_smooth, accel_x, accel_y)


def plot_velocity(bag_path, output_dir, result, start, duration, topic, window, rate):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    original_t, raw_x, raw_y, t, vx, vy, sx, sy, accel_x, accel_y = result
    end = min(t[-1], start + duration) if duration is not None else t[-1]
    if start >= end:
        raise ValueError(f"描画区間がありません: start={start}, end={end:.3f}")
    m_raw = (original_t >= start) & (original_t <= end)
    m = (t >= start) & (t <= end)
    if not np.any(m_raw) or not np.any(m):
        raise ValueError("描画区間内に速度データがありません")

    out_files = []
    slug = bag_path.stem
    color_x, color_y = "tab:blue", "tab:orange"
    all_values = np.r_[raw_x[m_raw], raw_y[m_raw], sx[m], sy[m]]
    ymin, ymax = float(np.min(all_values)), float(np.max(all_values))
    margin = max(0.03, (ymax - ymin) * 0.08)
    ylim = (ymin - margin, ymax + margin)

    for stage, tx, x, y, filename in (
        ("Raw Odometry velocity", original_t[m_raw], raw_x[m_raw], raw_y[m_raw],
         f"raw_velocity_{slug}.png"),
        ("SG-smoothed velocity", t[m], sx[m], sy[m],
         f"filtered_velocity_{slug}.png"),
    ):
        fig, ax = plt.subplots(figsize=(11, 4.4), constrained_layout=True)
        ax.plot(tx, x, color=color_x, linewidth=1.1, label="vx")
        ax.plot(tx, y, color=color_y, linewidth=1.1, label="vy")
        ax.set(xlabel="Time from first Odometry sample [s]",
               ylabel="Velocity [m/s]", title=f"{slug} | {stage}")
        ax.set_xlim(start, end)
        ax.set_ylim(*ylim)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right")
        file_path = output_dir / filename
        fig.savefig(file_path, dpi=170)
        plt.close(fig)
        out_files.append(file_path)

    fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True,
                            constrained_layout=True)
    for ax, name, raw, filtered, color in (
        (axes[0], "vx", raw_x, sx, color_x),
        (axes[1], "vy", raw_y, sy, color_y),
    ):
        ax.plot(original_t[m_raw], raw[m_raw], color=color, alpha=0.40,
                linewidth=0.8, label=f"{name}: raw")
        ax.plot(t[m], filtered[m], color=color, linewidth=1.6,
                label=f"{name}: SG-smoothed")
        ax.set_ylabel("Velocity [m/s]")
        ax.set_ylim(*ylim)
        ax.legend(loc="upper right")
        ax.grid(alpha=0.3)
    axes[-1].set_xlabel("Time from first Odometry sample [s]")
    axes[-1].set_xlim(start, end)
    fig.suptitle(f"{slug} | Velocity smoothing comparison\n"
                 f"topic: {topic} | SG window={window} | resampling={rate:g} Hz")
    file_path = output_dir / f"compare_velocity_{slug}.png"
    fig.savefig(file_path, dpi=170)
    plt.close(fig)
    out_files.append(file_path)

    # Acceleration components: d/dt of the SG-smoothed velocity.
    fig, acceleration_axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True,
                                          constrained_layout=True)
    for acc_ax, component, acceleration, color in (
        (acceleration_axes[0], "ax", accel_x, color_x),
        (acceleration_axes[1], "ay", accel_y, color_y),
    ):
        acc_ax.plot(t[m], acceleration[m], color=color, linewidth=1.2,
                    label=f"{component} (from smoothed velocity)")
        acc_ax.set_ylabel("Acceleration [m/s²]")
        acc_ax.grid(alpha=0.3)
        acc_ax.legend(loc="upper right")
    acceleration_axes[-1].set_xlim(start, end)
    acceleration_axes[-1].set_xlabel("Time from first Odometry sample [s]")
    fig.suptitle(f"{slug} | Acceleration from SG-smoothed XY velocity\n"
                 f"topic: {topic} | SG window={window} | resampling={rate:g} Hz")
    file_path = output_dir / f"acceleration_{slug}.png"
    fig.savefig(file_path, dpi=170)
    plt.close(fig)
    out_files.append(file_path)

    return out_files


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bags", nargs="+", type=Path, help="ROS1 .bag ファイル")
    parser.add_argument("--output", "--outpu", type=Path, default=Path("velocity_acceleration_results"),
                        help="画像保存先ディレクトリ（--outpuも同じ意味）")
    parser.add_argument("--topic", help="Odometryトピック（省略時は自動選択）")
    parser.add_argument("--rate", type=float, default=100.0,
                        help="等間隔リサンプリング周波数 [Hz]（初期値100）")
    parser.add_argument("--window", type=int, default=45,
                        help="SGフィルタ窓長 [sample]（奇数、初期値45）")
    parser.add_argument("--polyorder", type=int, default=3,
                        help="SGフィルタ多項式次数（初期値3）")
    parser.add_argument("--start", type=float, default=0.0,
                        help="描画開始時刻 [s]（最初のOdometry記録からの相対時刻）")
    parser.add_argument("--duration", type=float,
                        help="描画区間の長さ [s]（省略時はrosbag全体）")
    args = parser.parse_args(argv)

    if args.rate <= 0 or not np.isfinite(args.rate):
        parser.error("--rate は正の有限値にしてください")
    if args.window < 3 or args.window % 2 == 0 or args.window <= args.polyorder:
        parser.error("--window は --polyorder より大きい奇数にしてください")
    if args.polyorder < 0:
        parser.error("--polyorder は0以上にしてください")
    if args.start < 0 or not np.isfinite(args.start):
        parser.error("--start は0以上の有限値にしてください")
    if args.duration is not None and (args.duration <= 0 or not np.isfinite(args.duration)):
        parser.error("--duration は正の有限値にしてください")

    args.output.mkdir(parents=True, exist_ok=True)
    failed = False
    for path in args.bags:
        try:
            if not path.is_file():
                raise FileNotFoundError(f"bagファイルが見つかりません: {path}")
            data, topic, frames = read_velocity(path, args.topic)
            result = prepare_velocity(data, args.rate, args.window, args.polyorder)
            files = plot_velocity(path, args.output, result, args.start, args.duration,
                                  topic, args.window, args.rate)
            print(f"\n[{path.name}] topic: {topic}")
            print(f"  twist frame (child_frame_id): {', '.join(sorted(frames))}")
            print(f"  original samples: {len(data)} | rate: {args.rate:g} Hz | "
                  f"SG: window={args.window}, polyorder={args.polyorder}")
            for f in files:
                print(f"  saved: {f.resolve()}")
        except Exception as exc:
            failed = True
            print(f"[ERROR] {path}: {exc}", file=sys.stderr)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
