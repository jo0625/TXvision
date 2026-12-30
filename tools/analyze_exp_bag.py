#!/usr/bin/env python3
"""Zero-dependency SQLite3 + CDR analyzer for ~/ros_ws/runs/exp_bag_* or vision_bag_*."""
from __future__ import annotations

import bisect
import json
import math
from pathlib import Path
import sqlite3
import struct
import sys


class CdrReader:
    def __init__(self, data: bytes) -> None:
        self.data = memoryview(data)
        self.base = 4
        self.pos = 4

    def align(self, n: int) -> None:
        rem = (self.pos - self.base) % n
        if rem:
            self.pos += n - rem

    def u8(self) -> int:
        val = self.data[self.pos]
        self.pos += 1
        return int(val)

    def boolean(self) -> bool:
        return self.u8() != 0

    def i32(self) -> int:
        self.align(4)
        (val,) = struct.unpack_from("<i", self.data, self.pos)
        self.pos += 4
        return val

    def u32(self) -> int:
        self.align(4)
        (val,) = struct.unpack_from("<I", self.data, self.pos)
        self.pos += 4
        return val

    def f32(self) -> float:
        self.align(4)
        (val,) = struct.unpack_from("<f", self.data, self.pos)
        self.pos += 4
        return val

    def f64(self) -> float:
        self.align(8)
        (val,) = struct.unpack_from("<d", self.data, self.pos)
        self.pos += 8
        return val

    def string(self) -> str:
        length = self.u32()
        if length == 0:
            return ""
        raw = bytes(self.data[self.pos : self.pos + max(0, length - 1)])
        self.pos += length
        return raw.decode("utf-8", errors="replace")

    def header(self) -> tuple[float, str]:
        sec = self.i32()
        nanosec = self.u32()
        frame_id = self.string()
        return sec + nanosec * 1e-9, frame_id


def percentile(sorted_vals: list[float], p: float) -> float:
    if not sorted_vals:
        return float("nan")
    idx = min(len(sorted_vals) - 1, max(0, int(round((len(sorted_vals) - 1) * p))))
    return sorted_vals[idx]


def find_db3(target: Path) -> Path:
    if target.is_file() and target.suffix == ".db3":
        return target
    if target.is_dir():
        direct = sorted(target.glob("*.db3"))
        if direct:
            return direct[-1]
        nested = sorted(target.glob("*/*.db3"), key=lambda p: p.stat().st_mtime)
        if nested:
            return nested[-1]
    raise FileNotFoundError(f"未找到 .db3 录包文件: {target}")


def analyze(db_path: Path) -> dict:
    conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    cur = conn.cursor()
    topics = {
        row[0]: (row[1], row[2])
        for row in cur.execute("SELECT id, name, type FROM topics")
    }
    counts: dict[str, int] = {name: 0 for _, (name, _) in topics.items()}
    first_ts = None
    last_ts = None

    det_frames = 0
    det_with_armor = 0
    pnp_dists: list[float] = []

    trk_total = 0
    trk_active = 0
    vyaws: list[float] = []
    radii: list[float] = []
    dzs: list[float] = []
    center_dists: list[float] = []

    aimer_cmds: list[tuple[float, bool, float, float]] = []
    ctrl_cmds: list[tuple[float, bool, float, float]] = []
    feedbacks: list[tuple[float, float, float, int]] = []
    win_open_samples: list[bool] = []
    decisions: dict[str, int] = {}
    perm_active_samples: list[bool] = []

    for topic_id, bag_ts_ns, blob in cur.execute(
        "SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp"
    ):
        name, msg_type = topics[topic_id]
        counts[name] = counts.get(name, 0) + 1
        t_bag = bag_ts_ns * 1e-9
        if first_ts is None:
            first_ts = t_bag
        last_ts = t_bag

        try:
            r = CdrReader(blob)
            if name == "/detector/armors":
                det_frames += 1
                _stamp, _frame = r.header()
                n_armors = r.u32()
                if n_armors > 0:
                    det_with_armor += 1
                    _num = r.string()
                    _atype = r.string()
                    _img_d = r.f32()
                    px, py, pz = r.f64(), r.f64(), r.f64()
                    d = math.sqrt(px * px + py * py + pz * pz)
                    if math.isfinite(d) and 0.1 < d < 15.0:
                        pnp_dists.append(d)
            elif name == "/tracker/target":
                trk_total += 1
                _stamp, _frame = r.header()
                tracking = r.boolean()
                _tid = r.string()
                _arm_n = r.i32()
                px, py, pz = r.f64(), r.f64(), r.f64()
                _vx, _vy, _vz = r.f64(), r.f64(), r.f64()
                _yaw = r.f64()
                v_yaw = r.f64()
                r1, r2, dz = r.f64(), r.f64(), r.f64()
                if tracking:
                    trk_active += 1
                    vyaws.append(v_yaw)
                    radii.append(0.5 * (r1 + r2))
                    dzs.append(dz)
                    center_dists.append(math.hypot(px, py))
            elif name == "/aimer/aim_command":
                _stamp, _frame = r.header()
                valid = r.boolean()
                yaw, pitch = r.f64(), r.f64()
                aimer_cmds.append((t_bag, valid, yaw, pitch))
            elif name in ("/controller_command_preview/command", "/serial_bridge/aim_command"):
                if name == "/controller_command_preview/command" or not ctrl_cmds:
                    _stamp, _frame = r.header()
                    valid = r.boolean()
                    yaw, pitch = r.f64(), r.f64()
                    ctrl_cmds.append((t_bag, valid, yaw, pitch))
            elif name == "/serial_bridge/feedback":
                _stamp, _frame = r.header()
                _seq = r.u32()
                _mcu = r.u32()
                for _ in range(4):
                    r.f64()
                yaw, pitch = r.f64(), r.f64()
                mode = r.u8()
                feedbacks.append((t_bag, yaw, pitch, mode))
            elif name == "/aimer/fire_window_open":
                win_open_samples.append(r.boolean())
            elif name == "/serial_bridge/permission_active":
                perm_active_samples.append(r.boolean())
            elif name == "/fire_control/decision":
                obj = json.loads(r.string())
                reason = ("ALLOW:" if obj.get("allowed") else "DENY:") + str(obj.get("reason"))
                decisions[reason] = decisions.get(reason, 0) + 1
        except Exception:
            continue

    conn.close()
    duration = max(1e-6, (last_ts - first_ts) if (first_ts and last_ts) else 0.0)

    # Match valid controller commands against nearest feedback timestamp
    fb_times = [f[0] for f in feedbacks]
    yaw_errs_deg: list[float] = []
    pitch_errs_deg: list[float] = []
    modes: dict[int, int] = {}
    for _, _, _, m in feedbacks:
        modes[m] = modes.get(m, 0) + 1

    valid_ctrl = [c for c in ctrl_cmds if c[1] and math.isfinite(c[2]) and math.isfinite(c[3])]
    for t_c, _, cyaw, cpitch in valid_ctrl:
        if not fb_times:
            break
        idx = bisect.bisect_left(fb_times, t_c)
        best = None
        for cand in (idx - 1, idx):
            if 0 <= cand < len(feedbacks):
                dt = abs(feedbacks[cand][0] - t_c)
                if dt <= 0.05 and (best is None or dt < best[0]):
                    best = (dt, feedbacks[cand])
        if best is not None and best[1][3] == 6:
            _, (_, fyaw, fpitch, _) = best
            yaw_errs_deg.append(math.degrees(cyaw - fyaw))
            pitch_errs_deg.append(math.degrees(cpitch - fpitch))

    abs_yaw = sorted(abs(e) for e in yaw_errs_deg)
    abs_pitch = sorted(abs(e) for e in pitch_errs_deg)
    within_1_0 = (
        sum(1 for y, p in zip(yaw_errs_deg, pitch_errs_deg) if abs(y) <= 1.0 and abs(p) <= 1.0)
        / len(yaw_errs_deg)
        if yaw_errs_deg
        else 0.0
    )
    within_1_5 = (
        sum(1 for y, p in zip(yaw_errs_deg, pitch_errs_deg) if abs(y) <= 1.5 and abs(p) <= 1.2)
        / len(yaw_errs_deg)
        if yaw_errs_deg
        else 0.0
    )

    # Estimate closed-loop yaw delay (0..200 ms) when command changes
    best_lag_ms = None
    if len(valid_ctrl) > 30 and len(feedbacks) > 30:
        best_rmse = float("inf")
        for lag_ms in range(0, 205, 5):
            lag_s = lag_ms * 1e-3
            sq = []
            for t_c, _, cyaw, _ in valid_ctrl[::2]:
                t_q = t_c + lag_s
                idx = bisect.bisect_left(fb_times, t_q)
                if 0 < idx < len(feedbacks) and feedbacks[idx][3] == 6:
                    t0, y0 = feedbacks[idx - 1][0], feedbacks[idx - 1][1]
                    t1, y1 = feedbacks[idx][0], feedbacks[idx][1]
                    if 0 < t1 - t0 <= 0.05:
                        fy = y0 + (y1 - y0) * ((t_q - t0) / (t1 - t0))
                        sq.append((cyaw - fy) ** 2)
            if len(sq) >= 20:
                rmse = math.sqrt(sum(sq) / len(sq))
                if rmse < best_rmse:
                    best_rmse = rmse
                    best_lag_ms = lag_ms

    pnp_sorted = sorted(pnp_dists)
    vyaw_sorted = sorted(vyaws)
    rad_sorted = sorted(radii)
    dz_sorted = sorted(dzs)

    return {
        "bag_file": str(db_path),
        "duration_s": round(duration, 2),
        "topic_rates_hz": {
            k: round(v / duration, 1) for k, v in sorted(counts.items()) if v > 0
        },
        "detector": {
            "frames": det_frames,
            "armor_hit_ratio": round(det_with_armor / max(1, det_frames), 3),
            "pnp_distance_median_m": round(percentile(pnp_sorted, 0.5), 3) if pnp_sorted else None,
        },
        "tracker": {
            "messages": trk_total,
            "tracking_ratio": round(trk_active / max(1, trk_total), 3),
            "v_yaw_median_rad_s": round(percentile(vyaw_sorted, 0.5), 3) if vyaw_sorted else None,
            "v_yaw_rpm": round(percentile(vyaw_sorted, 0.5) * 60.0 / (2.0 * math.pi), 1)
            if vyaw_sorted
            else None,
            "radius_median_m": round(percentile(rad_sorted, 0.5), 3) if rad_sorted else None,
            "dz_median_m": round(percentile(dz_sorted, 0.5), 4) if dz_sorted else None,
        },
        "gimbal_vision_mode6": {
            "feedback_modes": modes,
            "valid_command_samples_in_mode6": len(yaw_errs_deg),
            "yaw_err_mean_deg": round(sum(yaw_errs_deg) / len(yaw_errs_deg), 3)
            if yaw_errs_deg
            else None,
            "pitch_err_mean_deg": round(sum(pitch_errs_deg) / len(pitch_errs_deg), 3)
            if pitch_errs_deg
            else None,
            "yaw_abs_err_p50_p95_deg": [
                round(percentile(abs_yaw, 0.5), 3),
                round(percentile(abs_yaw, 0.95), 3),
            ]
            if abs_yaw
            else None,
            "pitch_abs_err_p50_p95_deg": [
                round(percentile(abs_pitch, 0.5), 3),
                round(percentile(abs_pitch, 0.95), 3),
            ]
            if abs_pitch
            else None,
            "aligned_ratio_within_1_0_deg": round(within_1_0, 3),
            "aligned_ratio_within_1_5_deg": round(within_1_5, 3),
            "estimated_gimbal_lag_ms": best_lag_ms,
        },
        "fire_gate": {
            "window_open_ratio": round(
                sum(1 for x in win_open_samples if x) / len(win_open_samples), 3
            )
            if win_open_samples
            else None,
            "permission_active_ratio": round(
                sum(1 for x in perm_active_samples if x) / len(perm_active_samples), 3
            )
            if perm_active_samples
            else None,
            "decisions": decisions or None,
        },
    }


def main() -> None:
    default_runs = Path(__file__).resolve().parents[1] / "runs"
    target = Path(sys.argv[1]) if len(sys.argv) > 1 else default_runs
    db_path = find_db3(target)
    report = analyze(db_path)
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
