#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DRAGON CoG XY: evaluate RMS jerk using a Butterworth low-pass filter.

Save this script NEXT TO judge_convergence.py in pid_expression/analysis/.
Movement detection and settling-time Ts use judge_convergence.py, unchanged.

Signal processing (WORLD-frame X/Y velocity):
  Odometry velocity -> uniform resampling -> zero-phase Butterworth LPF
  -> numerical first derivative (acceleration)
  -> numerical second derivative (jerk)

The LPF is applied to the WHOLE available continuous recording surrounding
[command time, command time + DURATION], not just [0, Ts]. This reduces
filter boundary transients within the evaluated movement interval.

Usage:
  python3 analyze_cog_jerk_lowpass.py data/baseline.bag --output results
  python3 analyze_cog_jerk_lowpass.py data/*.bag --output results --cutoff 2
  python3 analyze_cog_jerk_lowpass.py data/run01.bag --cutoff 5 --order 4
  python3 analyze_cog_jerk_lowpass.py data/run01.bag --kp 0.5 --ki 0.03 --kd 0.2

Outputs under --output:
  metrics.csv                         One row per bag; original columns retained
  lowpass_settings.csv                LPF settings and differentiation method
  timeseries_XX_*.csv                 Raw/LPF velocities, acceleration and jerk
  jerk_lpf_XX_*.png                   Position error, velocity, acceleration, jerk
  jerk_lpf_comparison.png             Comparison among completed trials (>= 2)

IMPORTANT:
* Offline noncausal filtering (sosfiltfilt) uses future samples.
* Filtered RMS jerk is frequency-band-limited, NOT unfiltered physical jerk.
* Odometry.twist.twist.linear XY is assumed to be in WORLD frame, following
  the uploaded analysis script. Check the publisher's frame conventions.
* For reproducibility, use identical --cutoff, --order and --rate across PID runs.
"""

import argparse
import csv
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, sosfiltfilt

from judge_convergence import (
    ARRIVAL_LIMIT,
    DURATION,
    HOLD,
    MAX_GAP,
    NAV_TOPIC,
    ODOM_TOPIC,
    POSITION_TOL,
    find_command,
    judge,
    read_bag,
)

OUTPUT_COLUMNS = [
    "試行番号", "Kp", "Ki", "Kd", "終了判定",
    "Ts [s]", "RMS Jerk [m/s³]", "rosbag名",
]


def read_world_velocity(path):
    """Return velocity and the first NAV/ODOM bag-message timestamp."""
    try:
        import rosbag
    except ImportError as exc:
        raise RuntimeError("ROS1のrosbagが見つかりません。ROS環境をsourceしてください") from exc

    samples = []
    first_time = None
    pose_frames, twist_frames = set(), set()
    with rosbag.Bag(str(path), "r") as bag:
        for topic, msg, stamp in bag.read_messages(topics=[NAV_TOPIC, ODOM_TOPIC]):
            t = float(stamp.to_sec())
            if first_time is None:
                first_time = t
            if topic != ODOM_TOPIC:
                continue
            v = msg.twist.twist.linear
            samples.append((t, float(v.x), float(v.y)))
            pose_frames.add(str(msg.header.frame_id))
            twist_frames.add(str(msg.child_frame_id))

    if len(samples) < 3:
        raise ValueError("CoGのOdometry速度データが不足しています")
    if len(pose_frames) != 1 or len(twist_frames) != 1:
        raise ValueError("Odometryのframe_id / child_frame_idが途中で変化しています")
    data = np.asarray(samples, dtype=float)
    if not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) < 0):
        raise ValueError("Odometry速度にNaN/Infまたは時刻の逆行があります")

    # Same duplicate-time policy as the original script/judge_convergence.
    data = data[np.r_[True, np.diff(data[:, 0]) > 0]]
    if len(data) < 3:
        raise ValueError("重複時刻を除去すると速度データが不足しています")
    return data, first_time, next(iter(pose_frames)), next(iter(twist_frames))


def select_command(odom, commands, index, command_time, bag_start):
    """Select the +X ~1 m command using the original convergence heuristics."""
    if not commands:
        raise ValueError("FlightNav位置指令がありません")
    if command_time is not None:
        t0 = bag_start + command_time
        nearest = min(commands, key=lambda c: abs(c[0] - t0))
        if abs(nearest[0] - t0) > MAX_GAP:
            raise ValueError(
                "--command-time付近に位置指令がありません。"
                "目標座標を推測しないため解析を中止します"
            )
        return (t0, nearest[1], nearest[2])

    distinct = []
    previous_target = None
    for command in commands:
        target = np.asarray(command[1:3], dtype=float)
        if previous_target is not None and np.linalg.norm(target - previous_target) < 1e-6:
            continue
        distinct.append(command)
        previous_target = target

    matched = []
    for command in distinct:
        try:
            matched.append(find_command(odom, [command]))
        except ValueError:
            continue

    if index >= len(matched):
        raise ValueError(
            f"+X約1mの指令は{len(matched)}件です（指定index={index}、0始まり）"
        )
    return matched[index]


def _continuous_interval(timestamps, start, end):
    """Find a gap-free Odometry chunk containing the complete analysis window.

    Other parts of the bag may have gaps; they do not invalidate this chunk.
    """
    breaks = np.flatnonzero(np.diff(timestamps) > MAX_GAP)
    boundaries = np.r_[0, breaks + 1, len(timestamps)]
    for first, last in zip(boundaries[:-1], boundaries[1:]):
        if timestamps[first] <= start + 1e-8 and timestamps[last - 1] >= end - 1e-8:
            return slice(int(first), int(last))
    raise ValueError(
        f"[指令時刻, 指令時刻+{DURATION:g}s]を連続してカバーするOdometryがありません"
        f"（{MAX_GAP:g}s超の欠損があるか、記録区間が不足しています）"
    )


def prepare_series(odom, velocity, command, rate, cutoff, order):
    """Resample continuous bag data, filter velocity and derive a, jerk."""
    t0, target_x, target_y = command
    if len(odom) != len(velocity) or not np.array_equal(odom[:, 0], velocity[:, 0]):
        raise ValueError("位置と速度のタイムスタンプが一致しません")

    dt = 1.0 / rate
    total_count = int(round(DURATION * rate))
    if not np.isclose(total_count * dt, DURATION, atol=1e-8):
        raise ValueError("解析時間×リサンプリング周波数が整数になる必要があります")

    interval = _continuous_interval(odom[:, 0], t0, t0 + DURATION)
    times = odom[interval, 0]
    gaps = np.diff(times)
    if len(gaps) < 2 or np.any(gaps <= 0):
        raise ValueError("リサンプリング可能なOdometryデータが不足しています")

    original_rate = 1.0 / float(np.median(gaps))
    if cutoff >= 0.5 * original_rate:
        raise ValueError(
            f"--cutoff={cutoff:g}Hz は元Odometryの推定Nyquist周波数 "
            f"{original_rate/2:.3g}Hz以上です。設定を下げてください"
        )
    if cutoff >= 0.5 * rate:
        raise ValueError("--cutoff はリサンプリングNyquist周波数未満にしてください")

    # Anchor the resampling grid to the actual movement command. This ensures
    # that both t=0 and t=DURATION are represented exactly in relative time.
    n_pre = max(0, int(np.floor((t0 - times[0]) * rate + 1e-7)))
    n_post = max(0, int(np.floor((times[-1] - t0 - DURATION) * rate + 1e-7)))
    relative = np.arange(-n_pre, total_count + n_post + 1, dtype=float) * dt
    query = t0 + relative
    if query[0] < times[0] - 1e-7 or query[-1] > times[-1] + 1e-7:
        raise ValueError("リサンプリングの端でOdometryが不足しています")
    if len(query) < 16:
        raise ValueError("LPF処理に必要なデータ数が不足しています")

    x = np.interp(query, times, odom[interval, 1])
    y = np.interp(query, times, odom[interval, 2])
    vx = np.interp(query, times, velocity[interval, 1])
    vy = np.interp(query, times, velocity[interval, 2])

    # Match the earlier velocity/acceleration LPF program: Butterworth +
    # sosfiltfilt (zero-phase) + np.gradient twice, NO extra SG smoothing.
    sos = butter(order, cutoff, btype="lowpass", fs=rate, output="sos")
    vx_lpf = sosfiltfilt(sos, vx)
    vy_lpf = sosfiltfilt(sos, vy)
    ax = np.gradient(vx_lpf, dt, edge_order=2)
    ay = np.gradient(vy_lpf, dt, edge_order=2)
    jx = np.gradient(ax, dt, edge_order=2)
    jy = np.gradient(ay, dt, edge_order=2)

    # Diagnostic only: same LPF on the position trace, then differentiate.
    # Do not alter or rotate the measured velocity to force agreement.
    pos_vx = np.gradient(sosfiltfilt(sos, x), dt, edge_order=2)
    pos_vy = np.gradient(sosfiltfilt(sos, y), dt, edge_order=2)

    mask = (relative >= -1e-9) & (relative <= DURATION + 1e-9)
    velocity_error_rms = float(np.sqrt(np.mean(
        (pos_vx[mask] - vx_lpf[mask]) ** 2 +
        (pos_vy[mask] - vy_lpf[mask]) ** 2
    )))

    result = {
        "t_s": relative[mask],
        "error_x_m": x[mask] - target_x,
        "error_y_m": y[mask] - target_y,
        "vx_world_m_s": vx[mask],
        "vy_world_m_s": vy[mask],
        "vx_lpf_world_m_s": vx_lpf[mask],
        "vy_lpf_world_m_s": vy_lpf[mask],
        "ax_world_m_s2": ax[mask],
        "ay_world_m_s2": ay[mask],
        "jx_world_m_s3": jx[mask],
        "jy_world_m_s3": jy[mask],
        "jerk_xy_m_s3": np.hypot(jx[mask], jy[mask]),
    }
    info = {
        "input_rate_est": original_rate,
        "pre_seconds": n_pre / rate,
        "post_seconds": n_post / rate,
    }
    return result, velocity_error_rms, info


def rms_jerk(series, ts):
    """Time-weighted XY vector RMS jerk over the EXACT [0, Ts] interval."""
    if ts is None or not np.isfinite(ts) or ts <= 0:
        raise ValueError("Tsが0以下、未定義、または有限数ではありません")
    t = series["t_s"]
    if ts > t[-1] + 1e-9:
        raise ValueError("Tsを含むJerkの時系列がありません")
    inside = t[(t > 0) & (t < ts)]
    sample_t = np.r_[0.0, inside, ts]
    jx = np.interp(sample_t, t, series["jx_world_m_s3"])
    jy = np.interp(sample_t, t, series["jy_world_m_s3"])
    squared = jx**2 + jy**2
    integral = (np.trapezoid(squared, sample_t)
                if hasattr(np, "trapezoid") else np.trapz(squared, sample_t))
    return float(np.sqrt(integral / ts))


def write_timeseries(path, series):
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(series.keys())
        for values in zip(*series.values()):
            writer.writerow(values)


def plot_trial(path, name, series, status, ts, rms, cutoff, order):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = series["t_s"]
    fig, axes = plt.subplots(4, 1, figsize=(11, 10.4), sharex=True,
                             constrained_layout=True)

    axes[0].axhspan(-POSITION_TOL, POSITION_TOL, color="tab:green", alpha=0.10)
    axes[0].plot(t, series["error_x_m"], label="X position error", lw=1.3)
    axes[0].plot(t, series["error_y_m"], label="Y position error", lw=1.3)
    axes[0].set_ylabel("Position error [m]")

    axes[1].plot(t, series["vx_lpf_world_m_s"], label="vx (LPF)", lw=1.3)
    axes[1].plot(t, series["vy_lpf_world_m_s"], label="vy (LPF)", lw=1.3)
    axes[1].set_ylabel("Velocity [m/s]")

    axes[2].plot(t, series["ax_world_m_s2"], label="ax (from LPF vx)", lw=1.2)
    axes[2].plot(t, series["ay_world_m_s2"], label="ay (from LPF vy)", lw=1.2)
    axes[2].set_ylabel("Acceleration [m/s²]")

    axes[3].plot(t, series["jerk_xy_m_s3"], lw=1.2, color="tab:purple",
                 label="XY jerk magnitude")
    if rms is not None:
        axes[3].axhline(rms, color="tab:orange", ls="--", lw=1.2,
                        label=f"RMS (0-Ts): {rms:.4g} m/s³")
    axes[3].set_ylabel("Jerk [m/s³]")
    axes[3].set_xlabel("Time from command [s]")

    for ax in axes:
        ax.axvline(0, color="black", lw=0.9, ls=":")
        if ts is not None:
            ax.axvspan(0, ts, color="tab:green", alpha=0.06)
            ax.axvline(ts, color="tab:green", ls="--", lw=1.3)
        ax.grid(alpha=0.25)
        ax.set_xlim(0, DURATION)
        ax.legend(loc="upper right", fontsize=8)

    axes[0].axvline(ARRIVAL_LIMIT, color="tab:orange", ls=":", lw=1)
    if ts is not None:
        axes[0].axvspan(ts, ts + HOLD, color="tab:green", alpha=0.05)

    status_en = {"時間内終了": "Finished", "時間超過": "Timeout",
                 "判定不能": "Unavailable"}.get(status, status)
    fig.suptitle(
        f"DRAGON CoG XY jerk (LPF) | {name} | {status_en}\n"
        f"Butterworth order={order}, cutoff={cutoff:g} Hz"
        + (f" | Ts={ts:.2f} s" if ts is not None else "")
    )
    fig.savefig(path, dpi=170)
    plt.close(fig)


def plot_comparison(path, trials, cutoff, order):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(10, 5.5), constrained_layout=True)
    for label, series, ts, rms in trials:
        mask = series["t_s"] <= ts + 1e-9
        ax.plot(series["t_s"][mask], series["jerk_xy_m_s3"][mask],
                lw=1.1, label=f"{label} (RMS={rms:.3g}, Ts={ts:.2f}s)")
    ax.set(xlabel="Time from command [s]", ylabel="XY jerk magnitude [m/s³]",
           title=(f"DRAGON CoG XY jerk | LPF cutoff={cutoff:g} Hz, "
                  f"order={order} | completed motion"))
    ax.grid(alpha=0.25)
    ax.legend(fontsize=8)
    fig.savefig(path, dpi=170)
    plt.close(fig)


def write_metrics(path, rows):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=OUTPUT_COLUMNS)
        writer.writeheader()
        writer.writerows(rows)


def write_settings(path, rate, cutoff, order):
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(["parameter", "value"])
        writer.writerows([
            ["filter", "Butterworth zero-phase sosfiltfilt"],
            ["cutoff_hz", cutoff],
            ["filter_order", order],
            ["resampling_hz", rate],
            ["acceleration", "np.gradient(filtered velocity, dt, edge_order=2)"],
            ["jerk", "np.gradient(acceleration, dt, edge_order=2)"],
            ["rms_interval", "[0, Ts], Ts from judge_convergence.py"],
            ["coordinate_frame_assumption", "WORLD XY"],
        ])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bags", nargs="+", type=Path, help="ROS1 rosbag files")
    ap.add_argument("--output", "--outpu", dest="output_dir", type=Path,
                    default=(Path.home() / "ros/human_robot_interaction_ws/data/jerk_lowpass_results"),
                    help="出力フォルダ（SG版とは別のフォルダを推奨）")
    ap.add_argument("--command-index", type=int, default=0,
                    help="+X約1m指令の選択（0始まり）")
    ap.add_argument("--command-time", type=float,
                    help="最初のNAV/ODOMメッセージからの相対指令時刻 [s]")
    ap.add_argument("--rate", type=float, default=100.0,
                    help="等間隔リサンプリング周波数 [Hz] (default: 100)")
    ap.add_argument("--cutoff", type=float, default=2.0,
                    help="Butterworth LPFカットオフ周波数 [Hz] (default: 2)")
    ap.add_argument("--order", type=int, default=4,
                    help="Butterworthフィルタ次数 (default: 4)")
    ap.add_argument("--kp", type=float, help="CSV用Pゲイン（省略時空欄）")
    ap.add_argument("--ki", type=float, help="CSV用Iゲイン（省略時空欄）")
    ap.add_argument("--kd", type=float, help="CSV用Dゲイン（省略時空欄）")
    args = ap.parse_args(argv)

    if args.command_index < 0:
        ap.error("--command-index は0以上にしてください")
    if args.command_time is not None and not np.isfinite(args.command_time):
        ap.error("--command-time は有限数にしてください")
    if not np.isfinite(args.rate) or args.rate <= 0:
        ap.error("--rate は正の有限数にしてください")
    if not np.isfinite(args.cutoff) or args.cutoff <= 0:
        ap.error("--cutoff は正の有限数にしてください")
    if args.cutoff >= args.rate / 2:
        ap.error("--cutoff は --rate/2 未満にしてください")
    if args.order < 1 or args.order > 16:
        ap.error("--order は1〜16の整数にしてください")

    args.output_dir.mkdir(parents=True, exist_ok=True)
    rows, completed_trials = [], []

    for index, given_path in enumerate(args.bags, start=1):
        path = given_path.expanduser()
        if not path.exists() and not path.is_absolute() and (Path("data") / path).exists():
            path = Path("data") / path
        label = f"{index:02d}_{path.stem}"
        gains = {"kp": args.kp, "ki": args.ki, "kd": args.kd}

        status, ts, rms, reason = "判定不能", None, None, ""
        warnings = []
        try:
            if not path.is_file():
                raise FileNotFoundError(f"bagファイルがありません: {path}")

            odom, commands = read_bag(path)
            velocity, bag_start, pose_frame, twist_frame = read_world_velocity(path)
            command = select_command(odom, commands, args.command_index,
                                     args.command_time, bag_start)
            status, ts, reason = judge(odom, command)

            if status != "判定不能":
                series, velocity_error, info = prepare_series(
                    odom, velocity, command, args.rate, args.cutoff, args.order)
                if status == "時間内終了":
                    rms = rms_jerk(series, ts)
                    completed_trials.append((label, series, ts, rms))

                write_timeseries(args.output_dir / f"timeseries_{label}.csv", series)
                plot_trial(args.output_dir / f"jerk_lpf_{label}.png",
                           path.stem, series, status, ts, rms,
                           args.cutoff, args.order)

                if velocity_error > 0.10:
                    warnings.append(
                        f"位置微分とCoG速度のLPF後RMS差={velocity_error:.3f} m/s。"
                        "座標系・推定値を確認"
                    )
                if info["pre_seconds"] < 1 / args.cutoff:
                    warnings.append("指令前のデータが少なく、LPF開始端の影響があり得ます")
                if info["post_seconds"] < 1 / args.cutoff:
                    warnings.append("解析終了後のデータが少なく、LPF終了端の影響があり得ます")
            else:
                info = None

        except Exception as exc:
            status, ts, rms, reason = "判定不能", None, None, str(exc)
            info = None

        rows.append({
            "試行番号": index,
            "Kp": "" if gains["kp"] is None else gains["kp"],
            "Ki": "" if gains["ki"] is None else gains["ki"],
            "Kd": "" if gains["kd"] is None else gains["kd"],
            "終了判定": status,
            "Ts [s]": "" if ts is None else round(ts, 4),
            "RMS Jerk [m/s³]": "" if rms is None else round(rms, 8),
            "rosbag名": path.name,
        })
        print("\n" + "=" * 60)
        print(f"[{index}/{len(args.bags)}] {path.name}")
        print("-" * 60)
        print(f"判定       : {status}")
        print(f"LPF        : Butterworth order={args.order}, cutoff={args.cutoff:g} Hz")
        if info is not None:
            print(f"Odometry推定周波数: {info['input_rate_est']:.2f} Hz")
        if status == "時間内終了":
            print(f"Ts         : {ts:.2f} s")
            print(f"RMS Jerk   : {rms:.4f} m/s³")
        elif status == "判定不能" and reason:
            print(f"原因       : {reason}")
        for warning in warnings:
            print(f"[WARN]     : {warning}")
        print("=" * 60)

    write_metrics(args.output_dir / "metrics.csv", rows)
    write_settings(args.output_dir / "lowpass_settings.csv",
                   args.rate, args.cutoff, args.order)
    if len(completed_trials) > 1:
        plot_comparison(args.output_dir / "jerk_lpf_comparison.png",
                        completed_trials, args.cutoff, args.order)

    counts = {key: sum(row["終了判定"] == key for row in rows)
              for key in ("時間内終了", "時間超過", "判定不能")}
    print("\n" + "=" * 60)
    print(f"解析終了 : 全{len(rows)}試行 | 時間内終了 {counts['時間内終了']} | "
          f"時間超過 {counts['時間超過']} | 判定不能 {counts['判定不能']}")
    print(f"保存先   : {args.output_dir.resolve()}")
    print("=" * 60)
    return 0 if all(row["終了判定"] != "判定不能" for row in rows) else 2


if __name__ == "__main__":
    sys.exit(main())
