#!/usr/bin/env python3
"""BAW Pony / Allview CityZEN vehicle-CAN codec (stdlib only).

Shared by the capture tool, the live monitor and pytest. See specs/changes/live-can-monitor.md.

  * SAE J1979 Mode 01 OBD-II over ISO 15765-4 (11-bit, 500 kbit/s) encode/decode
  * Linux `candump -l` log read/write:  "(1765800000.123456) can0 7E8#03410D28AAAAAAAA"
  * CAN-in-envelope mapping onto the telemetry-core wire format (sensor_id 0x0200)
  * Synthetic, homologation-consistent urban drive generator

Run directly to regenerate the committed example:
  python3 tools/baw_pony_can.py examples/baw_pony/obd_urban_drive.candump
"""

from __future__ import annotations

import math
import re
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, Iterator, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "replay"))

from packet_gen import SYNC_WORD, crc16_ccitt  # noqa: E402

# --- Vehicle constants: EU type-approval e13*168/2013*01547*05 (BAW7000UL47BEV) ---------------
TYRE_CIRCUMFERENCE_M = 1.671  # 155/65R13 nominal rolling circumference
REDUCTION_RATIO = 6.957  # rear transverse motor, fixed ratio
GOVERNOR_KMH = 90.0
WHEEL_PULSES_PER_REV = 41

SENSOR_VEHICLE_CAN = 0x0200  # reserved envelope id: never present in a calibration CSV
EXTENDED_ID_FLAG = 0x8000_0000

OBD_REQUEST_ID = 0x7DF  # functional broadcast request
OBD_RESPONSE_IDS = range(0x7E8, 0x7F0)  # physical ECU responses
OBD_PAD_REQUEST = 0x55
OBD_PAD_RESPONSE = 0xAA

PID_ENGINE_RPM = 0x0C
PID_VEHICLE_SPEED = 0x0D
PID_ACCEL_PEDAL_D = 0x49

PID_INFO: Dict[int, Tuple[str, str]] = {
    PID_VEHICLE_SPEED: ("vehicle_speed", "km/h"),
    PID_ENGINE_RPM: ("motor_rpm", "rpm"),
    PID_ACCEL_PEDAL_D: ("accel_pedal", "%"),
}


@dataclass(frozen=True)
class CanFrame:
    timestamp_s: float  # absolute (epoch) or relative seconds
    can_id: int  # 11-bit or 29-bit identifier (no flag bit)
    data: bytes
    extended: bool = False
    channel: str = "can0"


# --- Speed / motor kinematics ------------------------------------------------------------------
def kmh_to_motor_rpm(kmh: float) -> float:
    return (kmh / 3.6) / TYRE_CIRCUMFERENCE_M * REDUCTION_RATIO * 60.0


def motor_rpm_to_mps(rpm: float) -> float:
    return rpm / 60.0 / REDUCTION_RATIO * TYRE_CIRCUMFERENCE_M


def wheel_pulse_hz(mps: float) -> float:
    return mps / TYRE_CIRCUMFERENCE_M * WHEEL_PULSES_PER_REV


# --- OBD-II (SAE J1979 Mode 01) ----------------------------------------------------------------
def obd_request(pid: int) -> bytes:
    return bytes([0x02, 0x01, pid]) + bytes([OBD_PAD_REQUEST] * 5)


def obd_response(pid: int, value: float) -> bytes:
    if pid == PID_VEHICLE_SPEED:
        body = [max(0, min(255, int(round(value))))]
    elif pid == PID_ENGINE_RPM:
        raw = max(0, min(0xFFFF, int(round(value * 4.0))))
        body = [raw >> 8, raw & 0xFF]
    elif pid == PID_ACCEL_PEDAL_D:
        body = [max(0, min(255, int(round(value * 255.0 / 100.0))))]
    else:
        raise ValueError(f"unsupported PID 0x{pid:02X}")
    payload = [0x41, pid] + body
    return bytes([len(payload)] + payload + [OBD_PAD_RESPONSE] * (7 - len(payload)))


def decode_obd(can_id: int, data: bytes) -> Optional[dict]:
    """Decodes a single-frame Mode 01 request/response. Returns None for anything else."""
    if len(data) < 3:
        return None
    n = data[0]
    if can_id == OBD_REQUEST_ID and n >= 2 and data[1] == 0x01:
        name, unit = PID_INFO.get(data[2], (f"pid_0x{data[2]:02X}", ""))
        return {"kind": "request", "pid": data[2], "signal": name, "unit": unit}
    if can_id not in OBD_RESPONSE_IDS or n < 3 or n > 7 or len(data) < 1 + n or data[1] != 0x41:
        return None
    pid, a = data[2], data[3:1 + n]
    if pid == PID_VEHICLE_SPEED and len(a) >= 1:
        value = float(a[0])
    elif pid == PID_ENGINE_RPM and len(a) >= 2:
        value = (256 * a[0] + a[1]) / 4.0
    elif pid == PID_ACCEL_PEDAL_D and len(a) >= 1:
        value = a[0] * 100.0 / 255.0
    else:
        return {"kind": "response", "pid": pid, "signal": f"pid_0x{pid:02X}", "unit": "", "raw": a.hex()}
    name, unit = PID_INFO[pid]
    return {"kind": "response", "pid": pid, "signal": name, "unit": unit, "value": value}


# --- candump -l format -------------------------------------------------------------------------
_CANDUMP_RE = re.compile(r"^\((\d+\.\d+)\)\s+(\S+)\s+([0-9A-Fa-f]{3}|[0-9A-Fa-f]{8})#([0-9A-Fa-f]*)\s*$")


def format_candump(frame: CanFrame) -> str:
    cid = f"{frame.can_id:08X}" if frame.extended else f"{frame.can_id:03X}"
    return f"({frame.timestamp_s:.6f}) {frame.channel} {cid}#{frame.data.hex().upper()}"


def parse_candump_line(line: str) -> Optional[CanFrame]:
    m = _CANDUMP_RE.match(line.strip())
    if not m:
        return None
    ts, chan, cid, data = m.groups()
    if len(data) % 2 or len(data) > 16:
        return None
    return CanFrame(float(ts), int(cid, 16), bytes.fromhex(data), len(cid) == 8, chan)


def read_candump(path: Path) -> List[CanFrame]:
    """Reads `candump -l` logs. Skips CAN-FD (##), remote (R) and malformed lines."""
    frames = []
    for line in path.read_text().splitlines():
        f = parse_candump_line(line)
        if f is not None:
            frames.append(f)
    return frames


def write_candump(path: Path, frames: Iterable[CanFrame]) -> int:
    lines = [format_candump(f) for f in frames]
    path.write_text("\n".join(lines) + ("\n" if lines else ""))
    return len(lines)


# --- CAN-in-envelope (telemetry-core wire format, sensor 0x0200) ------------------------------
def pack_can_envelope(timestamp_us: int, frame: CanFrame) -> bytes:
    if len(frame.data) > 8:
        raise ValueError("classic CAN data must be <= 8 bytes")
    wire_id = frame.can_id | (EXTENDED_ID_FLAG if frame.extended else 0)
    payload = struct.pack("<IB", wire_id, len(frame.data)) + frame.data
    body = struct.pack("<HQHH", SYNC_WORD, timestamp_us, SENSOR_VEHICLE_CAN, len(payload)) + payload
    return body + struct.pack("<H", crc16_ccitt(body))


def unpack_can_envelope_payload(payload: bytes) -> Optional[Tuple[int, bool, bytes]]:
    if len(payload) < 5:
        return None
    wire_id, dlc = struct.unpack_from("<IB", payload, 0)
    if dlc > 8 or len(payload) != 5 + dlc:
        return None
    return wire_id & 0x1FFF_FFFF, bool(wire_id & EXTENDED_ID_FLAG), payload[5:5 + dlc]


def envelope_ts_us(timestamp_s: float, t0: float) -> int:
    """µs since the first frame, +1 (timestamp 0 is reserved). Clamped at 1: a wall clock that steps
    backwards (NTP) or an unsorted log must never yield a negative uint64."""
    return max(1, int(round((timestamp_s - t0) * 1e6)) + 1)


def candump_to_bin(frames: List[CanFrame]) -> bytes:
    """Converts a CAN log into a telemetry-core .bin stream (same timestamp rule as the capture tool)."""
    if not frames:
        return b""
    t0 = frames[0].timestamp_s
    return b"".join(pack_can_envelope(envelope_ts_us(f.timestamp_s, t0), f) for f in frames)


# --- Synthetic urban drive ---------------------------------------------------------------------
# (t_start_s, target_kmh): a 60 s Bucharest-style urban loop, below the 90 km/h governor.
DRIVE_PLAN = [(0.0, 0.0), (2.0, 45.0), (20.0, 20.0), (32.0, 55.0), (50.0, 0.0)]
MAX_ACCEL = 1.5  # m/s^2, ~13 kW continuous at urban speed for ~800 kg
MAX_DECEL = 2.5


def simulate_speed_profile(duration_s: float = 60.0, dt: float = 0.01) -> Iterator[Tuple[float, float, float]]:
    """Yields (t, speed_mps, accel_mps2) with jerk-free-ish rate limiting toward the plan targets."""
    v = 0.0
    for i in range(int(round(duration_s / dt)) + 1):
        t = i * dt
        target = 0.0
        for start, kmh in DRIVE_PLAN:
            if t >= start:
                target = min(kmh, GOVERNOR_KMH) / 3.6
        err = target - v
        a = max(-MAX_DECEL, min(MAX_ACCEL, 1.2 * err))
        v = max(0.0, v + a * dt)
        yield t, v, a


def generate_obd_drive(duration_s: float = 60.0, t0_epoch: float = 1_765_800_000.0) -> List[CanFrame]:
    """OBD polling every 100 ms (speed, rpm) and 200 ms (pedal); ECU answers 2-4 ms later."""
    frames: List[CanFrame] = []
    profile = {round(t, 2): (v, a) for t, v, a in simulate_speed_profile(duration_s)}
    poll_step = 0
    t = 0.0
    while t <= duration_s:
        pids = [PID_VEHICLE_SPEED, PID_ENGINE_RPM] + ([PID_ACCEL_PEDAL_D] if poll_step % 2 == 0 else [])
        for k, pid in enumerate(pids):
            t_req = t + 0.010 * k
            v, a = profile.get(round(t_req, 2), (0.0, 0.0))
            if pid == PID_VEHICLE_SPEED:
                value = v * 3.6
            elif pid == PID_ENGINE_RPM:
                value = kmh_to_motor_rpm(v * 3.6) + 6.0 * math.sin(t_req * 7.0) * (v > 0.1)  # motor ripple
            else:
                value = max(0.0, min(100.0, 8.0 + 55.0 * a / MAX_ACCEL)) if a > 0.02 else 0.0
            frames.append(CanFrame(t0_epoch + t_req, OBD_REQUEST_ID, obd_request(pid)))
            frames.append(CanFrame(t0_epoch + t_req + 0.002 + 0.001 * k, 0x7E8, obd_response(pid, value)))
        poll_step += 1
        t = round(t + 0.1, 6)
    return frames


def main() -> int:
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else REPO_ROOT / "examples" / "baw_pony" / "obd_urban_drive.candump"
    out.parent.mkdir(parents=True, exist_ok=True)
    n = write_candump(out, generate_obd_drive())
    print(f"wrote {n} CAN frames -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
