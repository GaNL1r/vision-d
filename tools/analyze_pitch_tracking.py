#!/usr/bin/env python3
"""Analyze real auto-aim JSONL logs for wire TX vs RX pitch tracking error.

Streams line-by-line (safe on 500MB+ logs) and breaks down Err = RX_pitch - TX_pitch
by target spin state, gimbal Yaw angular velocity bins, and firing state.
"""

import argparse
import json
import math
import statistics
import sys


def summarize(name: str, vals: list[float]) -> str:
    if not vals:
        return f"  {name:<28s} n=    0"
    s = sorted(vals)
    n = len(s)
    mean = statistics.mean(s)
    med = statistics.median(s)
    std = statistics.stdev(s) if n >= 2 else 0.0
    p05 = s[int(0.05 * (n - 1))]
    p95 = s[int(0.95 * (n - 1))]
    return (
        f"  {name:<28s} n={n:5d} | mean={mean:+6.3f}° med={med:+6.3f}° "
        f"std={std:5.3f}° p05..p95=[{p05:+6.3f}°, {p95:+6.3f}°] min..max=[{s[0]:+6.3f}°, {s[-1]:+6.3f}°]"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="Analyze TX vs RX pitch error in auto-aim JSONL logs.")
    ap.add_argument("jsonl", help="Path to auto_aim jsonl log")
    args = ap.parse_args()

    all_err, static_err, spin_err = [], [], []
    fire_on_err, fire_off_err = [], []
    vel_bins = {
        "|yaw_vel| < 5 deg/s": [],
        "5 <= |yaw_vel| < 20": [],
        "20 <= |yaw_vel| < 50": [],
        "|yaw_vel| >= 50 deg/s": [],
    }
    tx_all, rx_all = [], []
    segments = []  # (t_s, tx_p, rx_p, err, w, yaw_vel, fire)

    t0 = None
    pitch_offset = None
    pitch_pos_up = None
    bad_lines = 0
    total_frames = 0
    tracking_frames = 0

    with open(args.jsonl, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                r = json.loads(line)
            except Exception:
                bad_lines += 1
                continue
            ev = r.get("event")
            if ev == "run_config":
                for cl in r.get("config_yaml", "").splitlines():
                    s = cl.strip()
                    if s.startswith("pitch_offset:"):
                        pitch_offset = s
                    elif s.startswith("gimbal_pitch_positive_up:"):
                        pitch_pos_up = s
                continue
            if ev != "frame":
                continue
            total_frames += 1
            if t0 is None and r.get("capture_steady_ns") is not None:
                t0 = r["capture_steady_ns"] * 1e-9
            if r.get("tracker_state") != "tracking":
                continue
            tracking_frames += 1

            # Prefer actual wire TX/RX pitch from wire_trace_events; fallback to telemetry fields
            tx_p = None
            rx_p = None
            rx_mode = None
            for w_ev in r.get("wire_trace_events", ()):
                k = w_ev.get("kind")
                if k == "tx_target":
                    tx_p = w_ev.get("pitch_deg")
                elif k == "rx_feedback":
                    rx_p = w_ev.get("pitch_deg")
                    rx_mode = w_ev.get("mode")
            if rx_mode == 0:
                continue  # skip non-auto-aim frames
            if tx_p is None and r.get("cmd_pitch_deg") is not None:
                tx_p = -r["cmd_pitch_deg"]
            if rx_p is None and r.get("rx_feedback_pitch_deg") is not None:
                rx_p = r["rx_feedback_pitch_deg"]
            if tx_p is None or rx_p is None:
                continue

            err = rx_p - tx_p
            w = abs(r.get("tracker_angular_velocity_rad_s") or 0.0)
            yv = abs(r.get("rx_feedback_yaw_vel_deg_s") or 0.0)
            fire = int(r.get("cmd_fire") or 0)
            t_s = (r["capture_steady_ns"] * 1e-9 - t0) if (t0 is not None and r.get("capture_steady_ns")) else 0.0

            all_err.append(err)
            tx_all.append(tx_p)
            rx_all.append(rx_p)
            if w < 1.0:
                static_err.append(err)
            else:
                spin_err.append(err)
            if fire:
                fire_on_err.append(err)
            else:
                fire_off_err.append(err)

            if yv < 5.0:
                vel_bins["|yaw_vel| < 5 deg/s"].append(err)
            elif yv < 20.0:
                vel_bins["5 <= |yaw_vel| < 20"].append(err)
            elif yv < 50.0:
                vel_bins["20 <= |yaw_vel| < 50"].append(err)
            else:
                vel_bins["|yaw_vel| >= 50 deg/s"].append(err)

            segments.append((t_s, tx_p, rx_p, err, w, yv, fire))

    print(f"=== Auto-Aim Pitch Tracking Report: {args.jsonl} ===")
    print(f"Config: {pitch_offset} | {pitch_pos_up}")
    print(f"Frames: total={total_frames}, tracking={tracking_frames}, analyzed(mode!=0)={len(all_err)}, bad_lines={bad_lines}")
    if not all_err:
        print("No valid auto-aim tracking frames found.")
        return 0

    print("\n--- Overall (统一符号: 正=抬头, Err = RX_pitch - TX_pitch, 负=偏低/下坠) ---")
    print(summarize("TX_wire pitch", tx_all))
    print(summarize("RX_wire pitch", rx_all))
    print(summarize("Err(RX-TX) ALL", all_err))

    print("\n--- By Target Spin (静止靶 |w|<1 vs 旋转靶 |w|>=1 rad/s) ---")
    print(summarize("Static target (|w|<1)", static_err))
    print(summarize("Spinning target (|w|>=1)", spin_err))

    print("\n--- By Gimbal Yaw Velocity (云台转动速度分桶) ---")
    for k, v in vel_bins.items():
        print(summarize(k, v))

    print("\n--- By Firing State (开火 vs 停火) ---")
    print(summarize("cmd_fire == 0", fire_off_err))
    print(summarize("cmd_fire == 1", fire_on_err))

    # 15-second timeline buckets
    max_t = segments[-1][0]
    step = 15.0 if max_t > 60.0 else 5.0
    print(f"\n--- Timeline ({step:.0f}s windows) ---")
    print(f"  {'Window(s)':<12s} {'n':>5s} {'TX_mean':>8s} {'RX_mean':>8s} {'Err_mean':>9s} {'Err_std':>8s} {'p05..p95':>18s} {'mean|w|':>7s} {'p95|yv|':>8s}")
    cur = 0.0
    while cur <= max_t:
        sub = [x for x in segments if cur <= x[0] < cur + step]
        if sub:
            errs = sorted(x[3] for x in sub)
            yvs = sorted(x[5] for x in sub)
            p05 = errs[int(0.05 * (len(errs) - 1))]
            p95 = errs[int(0.95 * (len(errs) - 1))]
            std = statistics.stdev(errs) if len(errs) >= 2 else 0.0
            print(
                f"  [{cur:5.0f},{cur+step:5.0f}) {len(sub):5d} "
                f"{statistics.mean(x[1] for x in sub):+8.3f} {statistics.mean(x[2] for x in sub):+8.3f} "
                f"{statistics.mean(errs):+9.3f} {std:8.3f} [{p05:+7.3f},{p95:+7.3f}] "
                f"{statistics.mean(x[4] for x in sub):7.2f} {yvs[int(0.95*(len(yvs)-1))]:8.1f}"
            )
        cur += step
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
