"""Wire codec for the current vision-controller protocol.

Frames on the wire (USB CDC, little-endian):

* 0xA5 aim command      (host -> MCU, 11 bytes)  - unchanged
* 0xB5 feedback frame   (MCU -> host, 38 bytes, 200 Hz) - unchanged
* 0xC5 diagnostic frame (MCU -> host, 46 bytes, 20 Hz)  - read-only
  verification status plus firmware fire-permission state.
* 0xA6 fire permission  (host -> MCU, 8 bytes) - independent CRC16 frame

0xC5 layout:
    [0]     0xC5
    [1:5]   uint32 diag_seq
    [5]     uint8  flags          (see FLAG_* below)
    [6]     uint8  fail_reason    (see FAIL_REASON_TEXT below)
    [7]     uint8  fire_permission (1 = firmware received fresh permission)
    [8:10]  uint16 last_rx_gap_ms
    [10:14] uint32 rx_frame_cnt
    [14:18] float  yaw_err_rad
    [18:22] float  pitch_err_rad
    [22:34] int16 × 6  trigger_cmd, fric1_cmd, fric2_cmd,
                       trigger_meas, fric1_meas, fric2_meas
    [34:38] float  target_yaw
    [38:42] float  target_pitch
    [42:44] uint16 CRC16 (covers [0:42])
    [44:46] 0x5B 0x5A
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
import time


FEEDBACK_SIZE = 38
FEEDBACK_PAYLOAD = struct.Struct("<II6fB")
AIM_COMMAND = struct.Struct("<BffBB")
PERMISSION_SOF = 0xA6
PERMISSION_SIZE = 8

DIAG_SIZE = 46
DIAG_PAYLOAD = struct.Struct("<IBBBHIff6hff")

# 0xC5 diagnostic frame flags (mirror of firmware VISION_DIAG_FLAG_*)
FLAG_LINK_ONLINE = 0x01
FLAG_ANGLE_OK = 0x02
FLAG_FIRE_CMD_ZERO = 0x04
FLAG_TRIGGER_MEAS_ZERO = 0x08
FLAG_FRIC_MEAS_ZERO = 0x10
FLAG_VERIFY_PASS = 0x20
FLAG_VISION_MODE = 0x40
FLAG_GIMBAL_ONLINE = 0x80

# 0xC5 fail_reason codes (mirror of firmware vision_verify_fail_e)
FAIL_REASON_CODE = {
    0: "ok",
    1: "not_vision_mode",
    2: "gimbal_offline",
    3: "link_offline",
    4: "fire_cmd_nonzero",
    5: "trigger_meas_nonzero",
    6: "fric_meas_nonzero",
    7: "yaw_error",
    8: "pitch_error",
}

FAIL_REASON_TEXT = {
    0: "全部通过",
    1: "云台不在视觉模式（模式6）",
    2: "yaw/pitch 电机离线",
    3: "视觉链路离线（超时或未收到帧）",
    4: "发射机构指令电流非零（禁发版不应发生）",
    5: "拨弹电机反馈电流非零",
    6: "摩擦轮反馈电流非零",
    7: "yaw 跟随误差超差",
    8: "pitch 跟随误差超差",
}


def crc16(data: bytes) -> int:
    """RoboMaster CRC16 with initial 0xffff and reflected polynomial 0x8408."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return crc


@dataclass(frozen=True)
class FeedbackFrame:
    sequence: int
    mcu_timestamp_ms: int
    quaternion_wxyz: tuple[float, float, float, float]
    yaw: float
    pitch: float
    mode: int

    @property
    def pose_is_finite(self) -> bool:
        return all(
            math.isfinite(value)
            for value in (*self.quaternion_wxyz, self.yaw, self.pitch)
        )

    @property
    def quaternion_norm(self) -> float:
        return math.sqrt(sum(value * value for value in self.quaternion_wxyz))

    @property
    def quaternion_is_unit(self) -> bool:
        return self.pose_is_finite and abs(self.quaternion_norm - 1.0) <= 0.05


@dataclass(frozen=True)
class DiagFrame:
    """Read-only no-fire verification status reported by the firmware."""
    sequence: int
    flags: int
    fail_reason: int
    fire_permission: int
    last_rx_gap_ms: int
    rx_frame_cnt: int
    yaw_err_rad: float
    pitch_err_rad: float
    trigger_cmd: int
    fric1_cmd: int
    fric2_cmd: int
    trigger_meas: int
    fric1_meas: int
    fric2_meas: int
    target_yaw: float
    target_pitch: float

    @property
    def link_online(self) -> bool:
        return bool(self.flags & FLAG_LINK_ONLINE)

    @property
    def angle_ok(self) -> bool:
        return bool(self.flags & FLAG_ANGLE_OK)

    @property
    def fire_cmd_zero(self) -> bool:
        return bool(self.flags & FLAG_FIRE_CMD_ZERO)

    @property
    def trigger_meas_zero(self) -> bool:
        return bool(self.flags & FLAG_TRIGGER_MEAS_ZERO)

    @property
    def fric_meas_zero(self) -> bool:
        return bool(self.flags & FLAG_FRIC_MEAS_ZERO)

    @property
    def verify_pass(self) -> bool:
        return bool(self.flags & FLAG_VERIFY_PASS)

    @property
    def vision_mode(self) -> bool:
        return bool(self.flags & FLAG_VISION_MODE)

    @property
    def gimbal_online(self) -> bool:
        return bool(self.flags & FLAG_GIMBAL_ONLINE)

    @property
    def fire_permission_ok(self) -> bool:
        return bool(self.fire_permission)

    @property
    def fail_reason_code(self) -> str:
        return FAIL_REASON_CODE.get(self.fail_reason, f"unknown_{self.fail_reason}")

    @property
    def fail_reason_text(self) -> str:
        return FAIL_REASON_TEXT.get(self.fail_reason, f"未知原因({self.fail_reason})")


class FeedbackParser:
    """Parses interleaved 0xB5 feedback and 0xC5 diagnostic frames."""

    _SOF_SIZES = ((0xB5, FEEDBACK_SIZE), (0xC5, DIAG_SIZE))

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.crc_errors = 0
        self.tail_errors = 0
        self.discarded_bytes = 0
        self.feedback_frames = 0
        self.diag_frames = 0

    def feed(self, data: bytes) -> list[FeedbackFrame | DiagFrame]:
        self.buffer.extend(data)
        frames: list[FeedbackFrame | DiagFrame] = []
        while self.buffer:
            found = -1
            size = 0
            for sof, frame_size in self._SOF_SIZES:
                idx = self.buffer.find(bytes([sof]))
                if idx >= 0 and (found < 0 or idx < found):
                    found, size = idx, frame_size
            if found < 0:
                self.discarded_bytes += len(self.buffer)
                self.buffer.clear()
                break
            self.discarded_bytes += found
            del self.buffer[:found]
            if len(self.buffer) < size:
                break

            wire = bytes(self.buffer[:size])
            sof = wire[0]
            if wire[size - 2:] != b"\x5b\x5a":
                self.tail_errors += 1
            elif crc16(wire[: size - 4]) != struct.unpack_from("<H", wire, size - 4)[0]:
                self.crc_errors += 1
            else:
                if sof == 0xB5:
                    values = FEEDBACK_PAYLOAD.unpack(wire[1:34])
                    frames.append(
                        FeedbackFrame(
                            sequence=values[0],
                            mcu_timestamp_ms=values[1],
                            quaternion_wxyz=tuple(values[2:6]),
                            yaw=values[6],
                            pitch=values[7],
                            mode=values[8],
                        )
                    )
                    self.feedback_frames += 1
                else:
                    values = DIAG_PAYLOAD.unpack(wire[1:42])
                    frames.append(
                        DiagFrame(
                            sequence=values[0],
                            flags=values[1],
                            fail_reason=values[2],
                            fire_permission=values[3],
                            last_rx_gap_ms=values[4],
                            rx_frame_cnt=values[5],
                            yaw_err_rad=values[6],
                            pitch_err_rad=values[7],
                            trigger_cmd=values[8],
                            fric1_cmd=values[9],
                            fric2_cmd=values[10],
                            trigger_meas=values[11],
                            fric1_meas=values[12],
                            fric2_meas=values[13],
                            target_yaw=values[14],
                            target_pitch=values[15],
                        )
                    )
                    self.diag_frames += 1
                del self.buffer[:size]
                continue

            self.discarded_bytes += 1
            del self.buffer[:1]
        return frames


def encode_fire_permission(allowed: bool, sequence: int) -> bytes:
    """Encode the independent 0xA6 fire-permission frame.

    Wire layout (little-endian): SOF 0xA6, uint8 allow, uint16 seq,
    CRC16 over allow+seq, tail 0x5A, 0x5B.  The MCU's parser stores only
    the bytes after SOF, so the CRC is computed over those three bytes.
    """
    if type(sequence) is not int or not 0 <= sequence <= 0xFFFF:
        raise ValueError("sequence must be in [0, 65535]")
    payload = struct.pack("<BH", 1 if allowed else 0, sequence)
    return bytes([PERMISSION_SOF]) + payload + struct.pack("<H", crc16(payload)) + b"\x5a\x5b"


def encode_aim_command(yaw: float, pitch: float, *, timing=None) -> bytes:
    if not math.isfinite(yaw) or not math.isfinite(pitch):
        raise ValueError("yaw and pitch must be finite")
    begin = time.monotonic_ns() if timing is not None else 0
    packet = AIM_COMMAND.pack(0xA5, yaw, pitch, 0x5A, 0x5B)
    if timing is not None:
        end = time.monotonic_ns()
        timing(begin, end)
    return packet


class CommandGate:
    """Keeps invalid or stale aim commands off the wire."""

    def __init__(self) -> None:
        self._packet: bytes | None = None
        self._updated_at = 0.0

    def update(self, valid: bool, yaw: float, pitch: float, now: float, *, timing=None) -> bool:
        if not valid:
            self.invalidate()
            return False
        try:
            packet = encode_aim_command(yaw, pitch, timing=timing)
        except ValueError:
            self.invalidate()
            return False
        self._packet = packet
        self._updated_at = now
        return True

    def invalidate(self) -> None:
        self._packet = None
        self._updated_at = 0.0

    def packet(self, now: float, timeout: float) -> bytes | None:
        if self._packet is None or now - self._updated_at > timeout:
            self.invalidate()
            return None
        return self._packet

    def remaining_time(self, now: float, timeout: float) -> float:
        if self.packet(now, timeout) is None:
            return 0.0
        return max(0.0, timeout - (now - self._updated_at))
