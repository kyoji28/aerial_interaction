#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS1 rosbag: visualize raw/LPF velocity and velocity -> acceleration -> jerk.

Read nav_msgs/Odometry.twist.twist.linear.{x,y} using rosbag record timestamps.
Resample to a uniform time grid, apply a zero-phase Butterworth low-pass filter
only to velocity, then calculate acceleration and jerk by successive numerical
derivatives (np.gradient). There is no additional filtering of acceleration.

Examples:
    python3 plot_lowpass_velocity_acceleration.py data/baseline.bag --output results
    python3 plot_lowpass_velocity_acceleration.py data/baseline.bag --outpu results --cutoff 5
    python3 plot_lowpass_velocity_acceleration.py data/*.bag --output results --cutoff 10 --order 4
    python3 plot_lowpass_velocity_acceleration.py data/baseline.bag --start 0 --duration 30

Output (for baseline.bag):
    compare_velocity_lowpass_baseline.png  raw / LPF velocity, separately for X/Y
    velocity_accel_jerk_lowpass_baseline.png  3 stacked panels (v, a, jerk)

Important:
  - No coordinate-frame conversion is performed: inspect Odometry frame IDs and
    publisher convention before calling these values world-frame velocities.
  - The LPF is a non-causal, offline, forward-backward (sosfiltfilt) filter.
  - Velocity is filtered ONCE. Acceleration and jerk are its 1st and 2nd
    numerical derivatives; no additional LPF or SG filter is applied.
  - Filter edge artifacts can be prominent in derivatives near the bag ends.
"""

import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfiltfilt

PREFERRED_TOPIC = "/dragon/uav/cog/odom"
MAX_GAP = 0.2  # [s] do not interpolate through long missing-data intervals


def choose_topic(bag, requested):
    topics = bag.get_type_and_topic_info().topics
    if requested is not None:
        if requested not in topics:
            raise ValueError(f"指定トピックが見つかりません: {requested}")
        if topics[requested].msg_type != "nav_msgs/Odometry":
            raise ValueError(f"Odometryではありません: {requested}")
        return requested
    if (PREFERRED_TOPIC in topics and
            topics[PREFERRED_TOPIC].msg_type == "nav_msgs/Odometry"):
        return PREFERRED_TOPIC
    candidates = [name for name, item in topics.items()
                  if item.msg_type == "nav_msgs/Odometry"]
    if len(candidates) == 1:
        return candidates[0]
    if not candidates:
        raise ValueError("nav_msgs/Odometry トピックが見つかりません")
    raise ValueError("Odometry が複数あります。--topic を指定: " + ", ".join(candidates))


def read_velocity(path, requested_topic):
    try:
        import rosbag
    except ImportError as e:
        raise RuntimeError("rosbag がimportできません。ROS1環境をsourceしてください") from e

    samples = []
    frame_ids = set()
    with rosbag.Bag(str(path), "r") as bag:
        topic = choose_topic(bag, requested_topic)
        for _, msg, stamp in bag.read_messages(topics=[topic]):
            v = msg.twist.twist.linear
            samples.append((float(stamp.to_sec()), float(v.x), float(v.y)))
            frame_ids.add(str(msg.child_frame_id or "(unset)"))

    if len(samples) < 3:
        raise ValueError("速度データが不足しています")
    data = np.asarray(samples, dtype=float)
    if not np.isfinite(data).all():
        raise ValueError("時刻または速度に NaN/Inf が含まれます")
    if np.any(np.diff(data[:, 0]) < 0):
        raise ValueError("rosbagの記録時刻が逆行しています")
    # Keep the first sample when two messages have the same record timestamp.
    data = data[np.r_[True, np.diff(data[:, 0]) > 0]]
    if len(data) < 3:
        raise ValueError("重複時刻除去後のデータが不足しています")
    return data, topic, frame_ids


def process_velocity(data, rate, cutoff, order):
    original_t = data[:, 0] - data[0, 0]
    raw_vx, raw_vy = data[:, 1], data[:, 2]
    gaps = np.diff(original_t)
    if np.max(gaps) > MAX_GAP:
        raise ValueError(f"Odometryに{np.max(gaps):.3f}sの欠損があります (>{MAX_GAP}s)")

    # Upsampling cannot restore frequencies absent from the original Odometry.
    input_rate_est = 1.0 / float(np.median(gaps))
    if cutoff >= input_rate_est / 2:
        raise ValueError(
            f"--cutoff={cutoff:g}Hz は元Odometryの推定Nyquist周波数 "
            f"{input_rate_est/2:.3g}Hz以上です。--cutoffを下げてください"
        )
    if cutoff >= rate / 2:
        raise ValueError(f"--cutoff はリサンプリングNyquist周波数 {rate/2:g}Hz未満に")

    dt = 1.0 / rate
    n = int(np.floor(original_t[-1] * rate + 1e-10)) + 1
    if n < 16:
        raise ValueError("平滑化に必要なデータ数が不足しています")
    t = np.arange(n, dtype=float) * dt
    vx = np.interp(t, original_t, raw_vx)
    vy = np.interp(t, original_t, raw_vy)

    sos = butter(order, cutoff, btype="lowpass", fs=rate, output="sos")
    vx_lpf = sosfiltfilt(sos, vx)
    vy_lpf = sosfiltfilt(sos, vy)

    # Derive acceleration ONLY from low-pass filtered velocity.
    ax = np.gradient(vx_lpf, dt, edge_order=2)
    ay = np.gradient(vy_lpf, dt, edge_order=2)

    # Derive jerk ONLY from the above acceleration (no extra filtering).
    jx = np.gradient(ax, dt, edge_order=2)
    jy = np.gradient(ay, dt, edge_order=2)

    return {
        "raw_t": original_t, "raw_vx": raw_vx, "raw_vy": raw_vy,
        "t": t, "vx_lpf": vx_lpf, "vy_lpf": vy_lpf,
        "ax": ax, "ay": ay, "jx": jx, "jy": jy,
        "input_rate_est": input_rate_est,
    }


def plot_results(path, output, data, topic, rate, cutoff, order, start, duration):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = data["t"]
    end = t[-1] if duration is None else min(start + duration, t[-1])
    if start >= end:
        raise ValueError(f"描画範囲が無効です: start={start:g}, end={end:g}")
    m = (t >= start) & (t <= end)
    mr = (data["raw_t"] >= start) & (data["raw_t"] <= end)
    if m.sum() < 3 or mr.sum() < 2:
        raise ValueError("描画範囲のデータが不足しています")

    slug = path.stem
    title_tail = (f"topic: {topic} | Butterworth order={order}, "
                  f"cutoff={cutoff:g} Hz | resampling={rate:g} Hz")
    xcolors = ("tab:blue", "tab:orange")
    files = []

    # Plot 1: raw and low-pass velocities on separate X/Y panels.
    fig, axes = plt.subplots(2, 1, figsize=(11.5, 7.5), sharex=True,
                             constrained_layout=True)
    for ax, name, raw, filtered, color in (
        (axes[0], "vx", "raw_vx", "vx_lpf", xcolors[0]),
        (axes[1], "vy", "raw_vy", "vy_lpf", xcolors[1]),
    ):
        ax.plot(data["raw_t"][mr], data[raw][mr], color="0.55",
                alpha=0.6, lw=0.8, label=f"{name} raw")
        ax.plot(t[m], data[filtered][m], color=color, lw=1.6,
                label=f"{name} low-pass filtered")
        ax.set_ylabel("Velocity [m/s]")
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right")
    axes[-1].set(xlabel="Time from first Odometry sample [s]", xlim=(start, end))
    fig.suptitle(f"{slug} | Raw vs low-pass-filtered velocity\n{title_tail}")
    target = output / f"compare_velocity_lowpass_{slug}.png"
    fig.savefig(target, dpi=170)
    plt.close(fig)
    files.append(target)

    # Plot 2: 3 stacked graphs: LPF velocity, acceleration, and jerk.
    fig, axes = plt.subplots(3, 1, figsize=(11.5, 10), sharex=True,
                             constrained_layout=True)
    rows = [
        ("Velocity [m/s]", "vx_lpf", "vy_lpf", "vx filtered", "vy filtered"),
        ("Acceleration [m/s²]", "ax", "ay", "ax", "ay"),
        ("Jerk [m/s³]", "jx", "jy", "jx", "jy"),
    ]
    for ax, (ylabel, xkey, ykey, xlabel, ylabel_legend) in zip(axes, rows):
        ax.plot(t[m], data[xkey][m], color=xcolors[0], lw=1.3, label=xlabel)
        ax.plot(t[m], data[ykey][m], color=xcolors[1], lw=1.3, label=ylabel_legend)
        ax.set_ylabel(ylabel)
        ax.axhline(0, color="0.4", lw=0.7, alpha=0.5)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right")
    axes[-1].set(xlabel="Time from first Odometry sample [s]", xlim=(start, end))
    fig.suptitle(f"{slug} | LPF velocity, acceleration and jerk\n{title_tail}")
    target = output / f"velocity_accel_jerk_lowpass_{slug}.png"
    fig.savefig(target, dpi=170)
    plt.close(fig)
    files.append(target)
    return files


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bags", nargs="+", type=Path, help="ROS1の.bagファイル")
    parser.add_argument("--output", "--outpu", type=Path,
                        default=Path("lowpass_results"), help="保存先ディレクトリ")
    parser.add_argument("--topic", help="Odometry topic (default: /dragon/uav/cog/odom)")
    parser.add_argument("--rate", type=float, default=100.0,
                        help="等間隔リサンプリング周波数 [Hz] (default: 100)")
    parser.add_argument("--cutoff", type=float, default=10.0,
                        help="ローパスカットオフ周波数 [Hz] (default: 10)")
    parser.add_argument("--order", type=int, default=4,
                        help="Butterworthフィルタ次数 (default: 4)")
    parser.add_argument("--start", type=float, default=0.0,
                        help="表示開始時刻 [s]（最初のOdometryからの相対時刻）")
    parser.add_argument("--duration", type=float,
                        help="表示時間 [s]（省略時は全区間）")
    args = parser.parse_args(argv)

    if not np.isfinite(args.rate) or args.rate <= 0:
        parser.error("--rate は正の有限数にしてください")
    if not np.isfinite(args.cutoff) or args.cutoff <= 0:
        parser.error("--cutoff は正の有限数にしてください")
    if args.cutoff >= args.rate / 2:
        parser.error("--cutoff は --rate/2 より小さくしてください")
    if args.order < 1 or args.order > 16:
        parser.error("--order は1〜16の整数にしてください")
    if not np.isfinite(args.start) or args.start < 0:
        parser.error("--start は0以上の有限数にしてください")
    if args.duration is not None and (not np.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration は正の有限数にしてください")

    args.output.mkdir(parents=True, exist_ok=True)
    failed = False
    for path in args.bags:
        try:
            if not path.is_file():
                raise FileNotFoundError(f"bagファイルがありません: {path}")
            data, topic, frames = read_velocity(path, args.topic)
            filtered = process_velocity(data, args.rate, args.cutoff, args.order)
            saved = plot_results(path, args.output, filtered, topic, args.rate,
                                 args.cutoff, args.order, args.start, args.duration)
            print(f"\n[{path.name}] topic={topic}")
            print(f"  child_frame_id={', '.join(sorted(frames))}")
            print(f"  original samples={len(data)}, estimated original rate="
                  f"{filtered['input_rate_est']:.2f} Hz")
            for item in saved:
                print(f"  saved: {item.resolve()}")
        except Exception as exc:
            failed = True
            print(f"[ERROR] {path}: {exc}", file=sys.stderr)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
