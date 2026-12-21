#!/usr/bin/env python3
"""Standalone Pitch TX/RX step & steady-state error diagnostic script.

Directly speaks the exact 38-byte vision-d serial protocol (no C++ rebuild,
no third-party Python packages required; pure Linux termios + struct).

Sends RAW wire pitch_deg (vel=0, acc=0, fire=0) while locking yaw at initial RX
yaw, and prints RAW wire RX pitch_deg alongside (TX - RX) steady-state error.
"""

import argparse
import glob
import math
import os
import select
import signal
import statistics
import struct
import sys
import termios
import time

# Exact wire constants matching io/gimbal/gimbal_protocol.hpp & gimbal.hpp
TX_PAYLOAD_SIZE = 36
GIMBAL_CMD_ID = 1
FIRE_CMD_ID = 2
VEL_CMD_ID = 3
ACC_CMD_ID = 4

GIMBAL_RECV_ID = 1
SHOOT_RECV_ID = 2
MIN_RX_PAYLOAD = 22  # 2(id) + 20(GimbalToVision); +6 if ShootToVision present
MAX_RX_PAYLOAD = 254

BAUD_MAP = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
    460800: termios.B460800,
    921600: termios.B921600,
}

DEFAULT_PORTS = [
    "/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_206C327E4232-if00",
    "/dev/serial/by-id/usb-YueLuEmbedded_Vision_Comm_port_206C327D4232-if00",
    "/dev/gimbal",
]


def encode_tx_packet(
    control: bool,
    yaw_deg: float,
    pitch_deg: float,
    fire_flag: int = 0,
    yaw_vel_deg_s: float = 0.0,
    pitch_vel_deg_s: float = 0.0,
    yaw_acc_deg_s2: float = 0.0,
    pitch_acc_deg_s2: float = 0.0,
) -> bytes:
    """Encode exact 38-byte VisionToGimbal wire packet (raw wire degrees)."""
    if not control:
        yaw_deg = pitch_deg = 0.0
        yaw_vel_deg_s = pitch_vel_deg_s = 0.0
        yaw_acc_deg_s2 = pitch_acc_deg_s2 = 0.0
        fire_flag = 0
    return struct.pack(
        "<HHffHiHffHff",
        TX_PAYLOAD_SIZE,
        GIMBAL_CMD_ID,
        float(yaw_deg),
        float(pitch_deg),
        FIRE_CMD_ID,
        int(fire_flag),
        VEL_CMD_ID,
        float(yaw_vel_deg_s),
        float(pitch_vel_deg_s),
        ACC_CMD_ID,
        float(yaw_acc_deg_s2),
        float(pitch_acc_deg_s2),
    )


class FeedbackParser:
    """Exact Python mirror of io::FeedbackStreamParser + decode_feedback()."""

    def __init__(self) -> None:
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf.extend(data)
        if len(self.buf) > (MAX_RX_PAYLOAD + 2) * 8:
            del self.buf[: len(self.buf) // 2]

        decoded = []
        while len(self.buf) >= 2:
            (payload_size,) = struct.unpack_from("<h", self.buf, 0)
            if payload_size < MIN_RX_PAYLOAD or payload_size > MAX_RX_PAYLOAD:
                del self.buf[0]
                continue
            frame_size = 2 + payload_size
            if len(self.buf) < frame_size:
                break
            payload = bytes(self.buf[2:frame_size])
            pkt = self._decode_payload(payload)
            if pkt is not None:
                decoded.append(pkt)
                del self.buf[:frame_size]
            else:
                del self.buf[0]
        return decoded

    @staticmethod
    def _decode_payload(payload: bytes):
        pos = 0
        n = len(payload)
        gimbal = None
        bullet_speed = None
        while pos < n:
            if pos + 2 > n:
                return None
            (block_id,) = struct.unpack_from("<h", payload, pos)
            pos += 2
            if block_id == GIMBAL_RECV_ID:
                if gimbal is not None or pos + 20 > n:
                    return None
                yaw, pitch, roll, mode, robot_id = struct.unpack_from("<fffii", payload, pos)
                pos += 20
                if not (math.isfinite(yaw) and math.isfinite(pitch) and math.isfinite(roll)):
                    return None
                gimbal = (yaw, pitch, roll, mode, robot_id)
            elif block_id == SHOOT_RECV_ID:
                if bullet_speed is not None or pos + 4 > n:
                    return None
                (bs,) = struct.unpack_from("<f", payload, pos)
                pos += 4
                if not math.isfinite(bs) or bs < 0.0:
                    return None
                bullet_speed = bs
            else:
                return None
        if gimbal is None:
            return None
        return {
            "yaw_deg": gimbal[0],
            "pitch_deg": gimbal[1],
            "roll_deg": gimbal[2],
            "mode": gimbal[3],
            "robot_id": gimbal[4],
            "bullet_speed": bullet_speed,
        }


def open_serial_port(preferred: str | None, baudrate: int) -> tuple[int, str]:
    candidates = []
    if preferred:
        candidates.append(preferred)
    for p in DEFAULT_PORTS:
        if p not in candidates:
            candidates.append(p)
    for p in sorted(glob.glob("/dev/serial/by-id/*")) + sorted(glob.glob("/dev/ttyACM*")):
        if p not in candidates:
            candidates.append(p)

    baud_const = BAUD_MAP.get(baudrate)
    if baud_const is None:
        raise ValueError(f"Unsupported baudrate: {baudrate}")

    last_err = None
    for path in candidates:
        if not os.path.exists(path):
            continue
        try:
            fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            # Raw 8N1, no flow control
            attrs[0] = 0  # iflag
            attrs[1] = 0  # oflag
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag
            attrs[3] = 0  # lflag
            attrs[4] = baud_const  # ispeed
            attrs[5] = baud_const  # ospeed
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
            return fd, path
        except OSError as exc:
            last_err = f"{path}: {exc}"
    raise RuntimeError(f"Failed to open any gimbal serial port (last error: {last_err})")


def read_available(fd: int, parser: FeedbackParser, timeout_s: float = 0.005):
    rlist, _, _ = select.select([fd], [], [], timeout_s)
    if not rlist:
        return []
    try:
        data = os.read(fd, 512)
    except BlockingIOError:
        return []
    if not data:
        return []
    return parser.feed(data)


def run_self_test() -> None:
    pkt = encode_tx_packet(True, -6.0, 2.43, fire_flag=0)
    assert len(pkt) == 38, f"Expected 38 bytes, got {len(pkt)}"
    hdr = struct.unpack_from("<HHffHiHffHff", pkt, 0)
    assert hdr[0] == 36 and hdr[1] == 1 and abs(hdr[2] - (-6.0)) < 1e-5 and abs(hdr[3] - 2.43) < 1e-5
    assert hdr[4] == 2 and hdr[5] == 0

    rx_payload = struct.pack("<hfffiihf", 1, -6.08, 1.46, -2.31, 1, 103, 2, 23.5)
    rx_wire = b"\xaa\x55" + struct.pack("<h", len(rx_payload)) + rx_payload
    parser = FeedbackParser()
    frames = parser.feed(rx_wire)
    assert len(frames) == 1
    f0 = frames[0]
    assert abs(f0["yaw_deg"] - (-6.08)) < 1e-4
    assert abs(f0["pitch_deg"] - 1.46) < 1e-4
    assert f0["mode"] == 1 and abs(f0["bullet_speed"] - 23.5) < 1e-4
    print("[SELF-TEST] TX 38-byte encoder & RX TLV parser PASSED.")


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Test raw wire TX pitch vs RX pitch feedback (vel=0, acc=0, fire=0)."
    )
    ap.add_argument("--port", default=None, help="Serial device path (auto-detect if omitted)")
    ap.add_argument("--baud", type=int, default=115200, help="Baudrate (default: 115200)")
    ap.add_argument(
        "--angles",
        default="-5,0,2,5,8,5,2,0,-5",
        help="Comma-separated absolute wire pitch angles in deg (default: -5,0,2,5,8,5,2,0,-5)",
    )
    ap.add_argument(
        "--relative",
        action="store_true",
        help="Interpret --angles as offsets relative to initial rx_pitch instead of absolute wire pitch",
    )
    ap.add_argument("--hold", type=float, default=6.0, help="Seconds to hold each pitch step (default: 6.0)")
    ap.add_argument("--settle", type=float, default=1.5, help="Seconds from step end used for steady-state stats (default: 1.5)")
    ap.add_argument("--rate", type=float, default=200.0, help="TX send frequency in Hz (default: 200)")
    ap.add_argument("--yaw-sweep-deg", type=float, default=0.0, help="Optional Yaw sinusoidal sweep amplitude in deg while holding Pitch (default: 0 = locked)")
    ap.add_argument("--yaw-period", type=float, default=3.0, help="Yaw sweep period in seconds (default: 3.0)")
    ap.add_argument("--print-interval", type=float, default=0.5, help="Progress print interval in seconds (default: 0.5)")
    ap.add_argument("--monitor", action="store_true", help="Read-only mode: do not send TX, only print RX")
    ap.add_argument("--interactive", action="store_true", help="Interactive mode: type wire pitch deg and hold")
    ap.add_argument("--flip-display-sign", action="store_true", help="Negate displayed pitch values if lower controller is down-positive")
    ap.add_argument("--unsafe-range", action="store_true", help="Disable [-20, +25] deg safety clamp")
    ap.add_argument("--self-test", action="store_true", help="Run offline protocol encode/decode self-test and exit")
    args = ap.parse_args()

    if args.self_test:
        run_self_test()
        return 0

    stop = False

    def handle_sig(_signum, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    fd, port_used = open_serial_port(args.port, args.baud)
    parser = FeedbackParser()
    print(f"[PitchTest] Opened {port_used} @ {args.baud} bps")
    print("[PitchTest] Waiting for first RX feedback frame...")

    latest = None
    t_wait = time.monotonic()
    while not stop and latest is None:
        frames = read_available(fd, parser, timeout_s=0.05)
        if frames:
            latest = frames[-1]
            break
        if time.monotonic() - t_wait > 3.0:
            os.close(fd)
            print("[PitchTest] ERROR: No valid RX feedback received within 3 seconds.", file=sys.stderr)
            return 1

    if stop or latest is None:
        os.close(fd)
        return 0

    yaw0 = latest["yaw_deg"]
    pitch0 = latest["pitch_deg"]
    print(
        f"[PitchTest] Initial RX: yaw={yaw0:+.3f} deg, pitch={pitch0:+.3f} deg, "
        f"roll={latest['roll_deg']:+.3f} deg, mode={latest['mode']}, robot_id={latest['robot_id']}"
    )
    if latest["mode"] == 0 and not args.monitor:
        print("[PitchTest] WARNING: 下位机当前 mode=0 (非自瞄模式)，请切到自瞄模式否则云台不会响应 TX！")

    try:
        if args.monitor:
            print("[PitchTest] Read-only monitor mode (Ctrl+C to exit)...")
            last_print = 0.0
            while not stop:
                frames = read_available(fd, parser, timeout_s=0.02)
                if frames:
                    latest = frames[-1]
                now = time.monotonic()
                if now - last_print >= 0.1:
                    print(
                        f"RX | yaw={latest['yaw_deg']:+8.3f}°  pitch={latest['pitch_deg']:+8.3f}°  "
                        f"roll={latest['roll_deg']:+7.3f}°  mode={latest['mode']}  bs={latest['bullet_speed']}"
                    )
                    last_print = now
            return 0

        tx_period = 1.0 / max(10.0, args.rate)
        disp_sign = -1.0 if args.flip_display_sign else 1.0
        print(
            "[PitchTest] 统一显示符号约定: 抬头为正(+)、低头为负(-)；"
            "Err = RX - TX（负=偏低/下坠，正=偏高/过冲）；"
            "Drift = 末端RX - 0.5s时RX（正=往上飘，负=往下掉）"
        )

        def clamp_pitch(deg: float) -> float:
            if args.unsafe_range:
                return deg
            return max(-20.0, min(25.0, deg))

        def hold_target(target_pitch: float, hold_s: float, label: str):
            nonlocal latest
            target_pitch = clamp_pitch(target_pitch)
            t_start = time.monotonic()
            last_tx = 0.0
            last_print = -1.0
            rx_at_05s = None
            steady_rx = []
            steady_yaw = []
            yaw_amp = abs(args.yaw_sweep_deg)
            yaw_period = max(0.5, args.yaw_period)
            steady_start = 1.5 if yaw_amp > 0.0 else max(0.5, hold_s - min(args.settle, hold_s * 0.5))
            tx_d = disp_sign * target_pitch
            yaw_desc = (
                f"yaw扫动 ±{yaw_amp:.1f}° T={yaw_period:.1f}s"
                if yaw_amp > 0.0
                else f"yaw锁={yaw0:+.2f}°"
            )
            print(
                f"\n>>> [{label}] TX={tx_d:+.3f}° (保持 {hold_s:.1f}s | {yaw_desc}, vel=0, acc=0, fire=0)"
            )
            while not stop:
                now = time.monotonic()
                elapsed = now - t_start
                if elapsed >= hold_s:
                    break
                tx_yaw = (
                    yaw0 + yaw_amp * math.sin(2.0 * math.pi * max(0.0, elapsed - 1.5) / yaw_period)
                    if yaw_amp > 0.0 and elapsed >= 1.5
                    else yaw0
                )
                if now - last_tx >= tx_period:
                    os.write(fd, encode_tx_packet(True, tx_yaw, target_pitch, fire_flag=0))
                    last_tx = now
                frames = read_available(fd, parser, timeout_s=min(0.004, tx_period * 0.5))
                if frames:
                    latest = frames[-1]
                    if rx_at_05s is None and elapsed >= 0.5:
                        rx_at_05s = disp_sign * latest["pitch_deg"]
                    if elapsed >= steady_start:
                        for fr in frames:
                            steady_rx.append(disp_sign * fr["pitch_deg"])
                            steady_yaw.append(fr["yaw_deg"] - tx_yaw)
                if last_print < 0.0 or (now - last_print) >= args.print_interval:
                    rx_d = disp_sign * latest["pitch_deg"]
                    err = rx_d - tx_d
                    drift_str = (
                        f"drift={rx_d - rx_at_05s:+.3f}°" if rx_at_05s is not None else "drift=  ---  "
                    )
                    print(
                        f"    t={elapsed:4.1f}s | TX={tx_d:+7.3f}°  RX={rx_d:+7.3f}°  "
                        f"Err(RX-TX)={err:+7.3f}°  {drift_str}  (yaw_err={latest['yaw_deg'] - tx_yaw:+.2f}° mode={latest['mode']})"
                    )
                    last_print = now
            if not steady_rx:
                steady_rx = [disp_sign * latest["pitch_deg"]]
                steady_yaw = [latest["yaw_deg"] - yaw0]
            mean_rx = statistics.mean(steady_rx)
            std_rx = statistics.stdev(steady_rx) if len(steady_rx) >= 2 else 0.0
            rx_min = min(steady_rx)
            rx_max = max(steady_rx)
            err_mean = mean_rx - tx_d
            drift_val = (mean_rx - rx_at_05s) if rx_at_05s is not None else 0.0
            yaw_err = statistics.mean(steady_yaw)
            if yaw_amp > 0.0:
                print(
                    f"    [旋转期Pitch统计] RX_pitch: 均值={mean_rx:+.3f}° 范围=[{rx_min:+.3f}°, {rx_max:+.3f}°] "
                    f"(峰峰值 {rx_max - rx_min:.3f}°), Err(RX-TX)范围=[{rx_min - tx_d:+.3f}°, {rx_max - tx_d:+.3f}°]"
                )
            return {
                "label": label,
                "tx": tx_d,
                "rx_05s": rx_at_05s if rx_at_05s is not None else mean_rx,
                "rx_mean": mean_rx,
                "rx_min": rx_min,
                "rx_max": rx_max,
                "rx_std": std_rx,
                "err": err_mean,
                "drift": drift_val,
                "yaw_err": yaw_err,
                "n": len(steady_rx),
                "mode": latest["mode"],
            }

        if args.interactive:
            print("[PitchTest] Interactive mode: 输入目标串口 pitch 角度（如 2.43），输入 q 退出。")
            while not stop:
                try:
                    raw = input("target wire pitch_deg (q to quit): ").strip()
                except EOFError:
                    break
                if not raw or raw.lower() in ("q", "quit", "exit"):
                    break
                try:
                    val = float(raw)
                except ValueError:
                    print("  请输入数字（单位：度）")
                    continue
                res = hold_target(val, args.hold, f"manual {val:+.2f}°")
                print(
                    f"    [稳态] TX={res['tx']:+.3f}°  RX={res['rx_mean']:+.3f}°±{res['rx_std']:.3f}°  "
                    f"Err(RX-TX)={res['err']:+.3f}°  Drift={res['drift']:+.3f}° (n={res['n']})"
                )
            return 0

        raw_angles = [float(x.strip()) for x in args.angles.split(",") if x.strip()]
        targets = [(pitch0 + a if args.relative else a) for a in raw_angles]
        print(
            f"[PitchTest] Running {len(targets)} pitch steps x {args.hold:.1f}s "
            f"({'relative' if args.relative else 'absolute wire'} deg): "
            + ", ".join(f"{disp_sign * t:+.2f}°" for t in targets)
        )
        results = []
        for idx, ang in enumerate(targets, 1):
            if stop:
                break
            direction = ""
            if idx > 1:
                direction = " ↑" if ang > targets[idx - 2] else (" ↓" if ang < targets[idx - 2] else "")
            res = hold_target(ang, args.hold, f"step {idx}/{len(targets)}{direction}")
            results.append(res)

        if results:
            print("\n======================== PITCH 跟踪汇总 (正=抬头 / 负=低头) ========================")
            print(
                f"{'Step':<13s} {'TX(°)':>8s} {'RX@0.5s':>9s} {'RX末段(°)':>10s} "
                f"{'Err(RX-TX)':>11s} {'Drift(°)':>9s} {'RX_std':>8s} {'YawErr':>8s}"
            )
            for r in results:
                print(
                    f"{r['label']:<13s} {r['tx']:+8.3f} {r['rx_05s']:+9.3f} {r['rx_mean']:+10.3f} "
                    f"{r['err']:+11.3f} {r['drift']:+9.3f} {r['rx_std']:8.4f} {r['yaw_err']:+8.3f}"
                )
            errs = [r["err"] for r in results]
            drifts = [r["drift"] for r in results]
            err_mean = statistics.mean(errs)
            err_span = max(errs) - min(errs)
            max_drift = max(abs(d) for d in drifts)
            print("------------------------------------------------------------------------------------")
            print(
                f"Err(RX-TX) 均值: {err_mean:+.3f}° | 范围: [{min(errs):+.3f}°, {max(errs):+.3f}°] (极差 {err_span:.3f}°) | 最大慢漂: {max_drift:.3f}°"
            )
            if abs(err_mean) < 0.15 and err_span < 0.25 and max_drift < 0.10:
                print("结论: Pitch 跟踪正常，基本无稳态静差和慢漂。")
            elif err_span < 0.20 and max_drift < 0.10 and abs(err_mean) >= 0.3:
                print(
                    f"结论: 全角度范围误差几乎恒定（约 {err_mean:+.2f}°）且无慢漂，高度怀疑下位机控制零点与 IMU 零点存在固定偏置。"
                )
            else:
                print(
                    "结论: Err(RX-TX) 随仰角/升降方向变化或存在明显慢漂，说明下位机 Pitch 环存在重力下坠 / 积分缓慢爬行 / 静摩擦回差。"
                )
        return 0
    finally:
        # Always release control (control=0, fire=0)
        try:
            release_pkt = encode_tx_packet(False, 0.0, 0.0, fire_flag=0)
            for _ in range(5):
                os.write(fd, release_pkt)
                time.sleep(0.005)
        except OSError:
            pass
        os.close(fd)
        print("[PitchTest] 已释放控制 (control=0, fire=0) 并关闭串口。")


if __name__ == "__main__":
    raise SystemExit(main())
