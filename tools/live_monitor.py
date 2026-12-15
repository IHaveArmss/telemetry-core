#!/usr/bin/env python3
"""Live validation monitor: watch the C++ core check every frame of a BAW Pony drive in real time.

  ./bin/live-monitor                                   # bundled example: examples/baw_pony/obd_urban_drive.candump
  ./bin/live-monitor --candump captures/pony.candump   # your own capture (tools/can_capture.py)
  ./bin/live-monitor --auto-faults 0.01                # randomly corrupt 1 % of frames

Every 50 ms tick of the drive is framed into the telemetry-core wire format and fed to the real C++ binary
(bazel-bin/src/telemetry_router). A Python reference scanner re-checks the same bytes step by step and the two
must agree exactly (counters + ISO 8855 positions). Spec: specs/changes/live-can-monitor.md. Stdlib only.
"""

from __future__ import annotations

import argparse
import json
import math
import queue
import random
import struct
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Dict, List, Optional, Tuple

TOOLS = Path(__file__).resolve().parent
REPO_ROOT = TOOLS.parent
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(REPO_ROOT / "replay"))

import baw_pony_can as can  # noqa: E402
from packet_gen import DetectionSpec, crc16_ccitt, pack_detection_frame  # noqa: E402

TICK_US = 50_000
HEADER, CRC_BYTES, MAX_PAYLOAD, DETECTION_PAYLOAD = 14, 2, 64, 12
BUMPER_X = 2.55
POS_TOL_M = 1e-3

SENSOR_META = {
    0x0100: {"name": "Front Radar", "fov_deg": 40, "range_m": 80},
    0x0101: {"name": "Front Camera", "fov_deg": 65, "range_m": 60},
    0x0102: {"name": "FL Corner Radar", "fov_deg": 90, "range_m": 30},
    0x0103: {"name": "FR Corner Radar", "fov_deg": 90, "range_m": 30},
    0x0104: {"name": "Roof LiDAR", "fov_deg": 360, "range_m": 40},
}
CLASS_NAMES = {1: "car", 2: "cyclist", 3: "static", 4: "pedestrian"}
OBJECT_SENSORS = {"lead": (0x0100, 0x0101), "cyclist": (0x0103, 0x0104, 0x0101), "bollard": (0x0104,),
                  "pedestrian": (0x0101, 0x0102, 0x0103)}


# ================================================================================================
# Calibration + ISO 8855 math (mirrors src/math_3d.hpp, R = Rz(yaw) Ry(pitch) Rx(roll))
# ================================================================================================
def load_calibration(path: Path) -> Dict[int, dict]:
    sensors: Dict[int, dict] = {}
    for raw in path.read_text().splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = [p.strip() for p in line.split(",")]
        if len(parts) != 7:
            continue
        sid = int(parts[0], 0)
        tx, ty, tz, roll, pitch, yaw = (float(x) for x in parts[1:])
        r, p, y = math.radians(roll), math.radians(pitch), math.radians(yaw)
        cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
        rot = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
               [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
               [-sp, cp * sr, cp * cr]]
        meta = SENSOR_META.get(sid, {"name": f"Sensor 0x{sid:04X}", "fov_deg": 60, "range_m": 40})
        sensors[sid] = {"id": sid, "tx": tx, "ty": ty, "tz": tz, "roll_deg": roll, "pitch_deg": pitch,
                        "yaw_deg": yaw, "R": rot, **meta}
    return sensors


def to_vehicle(s: dict, p: Tuple[float, float, float]) -> Tuple[float, float, float]:
    R = s["R"]
    return (R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2] + s["tx"],
            R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2] + s["ty"],
            R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2] + s["tz"])


def rot_vec(s: dict, v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    R = s["R"]
    return tuple(R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2] for i in range(3))  # type: ignore


def to_sensor(s: dict, p: Tuple[float, float, float]) -> Tuple[float, float, float]:
    R, d = s["R"], (p[0] - s["tx"], p[1] - s["ty"], p[2] - s["tz"])
    return tuple(R[0][i] * d[0] + R[1][i] * d[1] + R[2][i] * d[2] for i in range(3))  # type: ignore


def to_sensor_vec(s: dict, v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    R = s["R"]
    return tuple(R[0][i] * v[0] + R[1][i] * v[1] + R[2][i] * v[2] for i in range(3))  # type: ignore


# ================================================================================================
# Scenario: CAN frames from a candump + ADAS detections synthesized from the CAN-decoded ego motion
# ================================================================================================
@dataclass
class WireFrame:
    ts_us: int
    data: bytes
    kind: str  # "can" | "adas"
    label: str
    fault: Optional[str] = None
    fault_byte: Optional[int] = None


@dataclass
class Tick:
    t_us: int
    frames: List[WireFrame]
    ego_v: float
    ego_s: float
    can: Dict[str, float] = field(default_factory=dict)


def ego_speed_series(frames: List[can.CanFrame], t0: float) -> List[Tuple[float, float]]:
    """(t_rel_s, m/s) from motor rpm (0.25 rpm resolution) when present, else integer km/h speed PID."""
    rpm, kmh = [], []
    for f in frames:
        d = can.decode_obd(f.can_id, f.data)
        if d and d["kind"] == "response" and "value" in d:
            if d["pid"] == can.PID_ENGINE_RPM:
                rpm.append((f.timestamp_s - t0, can.motor_rpm_to_mps(d["value"])))
            elif d["pid"] == can.PID_VEHICLE_SPEED:
                kmh.append((f.timestamp_s - t0, d["value"] / 3.6))
    if rpm and kmh:
        # Only trust PID 0x0C as motor speed if it agrees with PID 0x0D through the 6.957:1 / 1.671 m drivetrain.
        # On some EV ECUs 0x0C is absent or means something else; then the integer km/h signal is the safer source.
        top_rpm_speed, top_kmh_speed = max(v for _, v in rpm), max(v for _, v in kmh)
        if top_kmh_speed > 1.0 and abs(top_rpm_speed - top_kmh_speed) > 0.2 * top_kmh_speed:
            return kmh
    return rpm or kmh or [(0.0, 0.0)]


def build_scenario(can_frames: List[can.CanFrame], calib: Dict[int, dict], with_adas: bool = True) -> List[Tick]:
    can_frames = sorted(can_frames, key=lambda f: f.timestamp_s)  # multi-interface logs are not always ordered
    t0 = can_frames[0].timestamp_s
    duration_us = int((can_frames[-1].timestamp_s - t0) * 1e6) + TICK_US
    n_ticks = duration_us // TICK_US + 1
    buckets: List[List[WireFrame]] = [[] for _ in range(n_ticks)]
    for f in can_frames:
        ts = int(round((f.timestamp_s - t0) * 1e6)) + 1
        d = can.decode_obd(f.can_id, f.data)
        if d is None:
            label = f"CAN 0x{f.can_id:03X}"
        elif d["kind"] == "request":
            label = f"OBD req {d['signal']}"
        else:
            label = f"OBD {d['signal']}" + (f" = {d['value']:.1f} {d['unit']}" if "value" in d else "")
        buckets[min(n_ticks - 1, ts // TICK_US)].append(
            WireFrame(ts, can.pack_can_envelope(ts, f), "can", label))

    speeds = ego_speed_series(can_frames, t0)
    ticks: List[Tick] = []
    si, v, s_ego, stopped_for, ped_t = 0, 0.0, 0.0, 0.0, None
    prev_gap: Optional[float] = None
    rng = random.Random(7)
    for k in range(n_ticks):
        t = k * TICK_US / 1e6
        while si + 1 < len(speeds) and speeds[si + 1][0] <= t:
            si += 1
        v = speeds[si][1]
        s_ego += v * TICK_US / 1e6
        frames = buckets[k]
        if with_adas and k > 0:
            ts = k * TICK_US
            objs = []
            gap = 9.0 + 1.5 * v
            rel_vx = 0.0 if prev_gap is None else (gap - prev_gap) / (TICK_US / 1e6)
            prev_gap = gap
            objs.append(("lead", 1, 1, (BUMPER_X + gap, 0.25 * math.sin(t * 0.4), 0.6), (rel_vx, 0.0)))
            cyc_x = 40.0 + 4.5 * t - s_ego
            objs.append(("cyclist", 2, 2, (cyc_x, -2.6 + 0.15 * math.sin(t * 1.3), 0.9), (4.5 - v, 0.0)))
            first = int((s_ego - 10.0) // 25.0) + 1
            for b in range(max(first, 0), int((s_ego + 38.0) // 25.0) + 1):
                objs.append(("bollard", 10 + b % 50, 3, (15.0 + 25.0 * b - s_ego, -3.6, 0.5), (-v, 0.0)))
            stopped_for = stopped_for + TICK_US / 1e6 if v < 0.3 else 0.0
            if ped_t is None and stopped_for > 1.0:
                ped_t = t
            if ped_t is not None:
                py = -5.0 + 1.3 * (t - ped_t)
                if py > 5.0:
                    ped_t = None
                else:
                    objs.append(("pedestrian", 3, 4, (BUMPER_X + 3.2, py, 0.9), (0.0, 1.3)))
            for name, track, cls, pos, vel in objs:
                for sid in OBJECT_SENSORS[name]:
                    s = calib.get(sid)
                    if s is None:
                        continue
                    lp = to_sensor(s, pos)
                    rng_m = math.hypot(lp[0], lp[1])
                    if rng_m > s["range_m"] or rng_m < 0.5:
                        continue
                    if s["fov_deg"] < 360 and abs(math.degrees(math.atan2(lp[1], lp[0]))) > s["fov_deg"] / 2:
                        continue
                    lv = to_sensor_vec(s, (vel[0], vel[1], 0.0))
                    noise = 0.02 if sid != 0x0104 else 0.01
                    det = DetectionSpec(ts, sid, track, lp[0] + rng.gauss(0, noise), lp[1] + rng.gauss(0, noise), lp[2],
                                        max(-327.0, min(327.0, lv[0])), max(-12.7, min(12.7, lv[1])),
                                        13 if sid == 0x0101 else 15, cls)
                    frames.append(WireFrame(ts, pack_detection_frame(det), "adas",
                                            f"{s['name']} T{track} {CLASS_NAMES[cls]}"))
        frames.sort(key=lambda w: w.ts_us)
        ticks.append(Tick(k * TICK_US, frames, v, s_ego))
    return ticks


# ================================================================================================
# Fault injection
# ================================================================================================
FAULTS = {
    "crc": "Flip one payload bit (CRC must catch it)",
    "sync": "Corrupt the 0xAA55 sync word",
    "truncate": "Cut the last 4 bytes off a frame",
    "length": "Set payload_len to 255 (> 64)",
}


def apply_fault(w: WireFrame, kind: str, rng: random.Random) -> WireFrame:
    b = bytearray(w.data)
    plen = struct.unpack_from("<H", b, 12)[0]
    if kind == "crc":
        idx = HEADER + rng.randrange(plen)
        b[idx] ^= 1 << rng.randrange(8)
    elif kind == "sync":
        idx = 1
        b[1] ^= 0xFF
    elif kind == "truncate":
        idx = len(b) - 4
        b = b[:-4]
    elif kind == "length":
        idx = 12
        b[12], b[13] = 0xFF, 0x00
    else:
        raise ValueError(kind)
    return WireFrame(w.ts_us, bytes(b), w.kind, w.label, kind, idx)


# ================================================================================================
# Python reference scanner: byte-for-byte mirror of FrameRouter::IngestStreamBlocking + ProcessFrame
# ================================================================================================
ERRORS = {1: "kTruncatedHeader", 2: "kInvalidSync", 3: "kInvalidPayloadLength", 4: "kTruncatedFrame", 5: "kCrcMismatch"}


def parse_at(buf: bytes, off: int) -> Tuple[int, int, List[dict], dict]:
    """Returns (error_code, bytes_consumed, steps, fields). Mirrors src/frame_parser.cpp check order."""
    view = buf[off:]
    steps: List[dict] = []
    fields: dict = {}
    ok = len(view) >= HEADER + CRC_BYTES
    steps.append({"name": "Header present", "ok": ok, "detail": f"{len(view)} B available, need >= 16"})
    if not ok:
        return 1, 0, steps, fields
    sync = view[0] | view[1] << 8
    ok = sync == 0xAA55
    steps.append({"name": "Sync word", "ok": ok, "detail": f"0x{sync:04X} {'==' if ok else '!='} 0xAA55"})
    if not ok:
        return 2, 0, steps, fields
    plen = view[12] | view[13] << 8
    ok = 1 <= plen <= MAX_PAYLOAD
    steps.append({"name": "payload_len", "ok": ok, "detail": f"{plen} B, allowed 1..64"})
    if not ok:
        return 3, 0, steps, fields
    total = HEADER + plen + CRC_BYTES
    ok = len(view) >= total
    steps.append({"name": "Complete frame", "ok": ok, "detail": f"{len(view)} B available, frame is {total} B"})
    if not ok:
        return 4, 0, steps, fields
    wire = view[HEADER + plen] | view[HEADER + plen + 1] << 8
    calc = crc16_ccitt(bytes(view[:HEADER + plen]))
    ok = wire == calc
    fields = {"plen": plen, "total": total, "crc_wire": wire, "crc_calc": calc,
              "ts_us": struct.unpack_from("<Q", view, 2)[0], "sensor_id": view[10] | view[11] << 8}
    steps.append({"name": "CRC-16/CCITT-FALSE", "ok": ok,
                  "detail": f"computed 0x{calc:04X} {'==' if ok else '!='} wire 0x{wire:04X} over {HEADER + plen} B"})
    if not ok:
        return 5, 0, steps, fields
    return 0, total, steps, fields


@dataclass
class RefResult:
    entries: List[dict]
    counts: Dict[str, int]
    emitted: List[dict]


def reference_scan(buf: bytes, sources: List[Tuple[int, WireFrame]], calib: Dict[int, dict]) -> RefResult:
    counts = {"frames_parsed": 0, "frames_rejected_parse": 0, "frames_unknown_sensor": 0, "frames_emitted": 0}
    entries: List[dict] = []
    emitted: List[dict] = []

    def source_at(off: int) -> Tuple[Optional[WireFrame], int]:
        found, start = None, 0
        for st, w in sources:
            if st <= off:
                found, start = w, st
            else:
                break
        return found, start

    off, resync = 0, None
    while off < len(buf):
        err, consumed, steps, fields = parse_at(buf, off)
        if err == 2 and resync is not None and resync["end"] == off:  # collapse 1-byte resync walks
            resync["end"] = off + 1
            resync["skipped"] += 1
            counts["frames_rejected_parse"] += 1
            off += 1
            continue
        src, src_start = source_at(off)
        entry = {"offset": off, "ts_us": src.ts_us if src else 0, "label": src.label if src else "?",
                 "kind": src.kind if src else "?", "fault": src.fault if src and off == src_start else None,
                 "fault_byte": (src.fault_byte if src and off == src_start else None), "steps": steps}
        if err:
            counts["frames_rejected_parse"] += 1
            entry["verdict"] = "rejected"
            entry["error"] = ERRORS[err]
            end = off + (fields["total"] if fields else min(len(buf) - off, 80))
            entry["hex"] = buf[off:min(end, off + 80)].hex()
            entry["fields"] = fields and {k: v for k, v in fields.items() if k in ("plen", "total")}
            entries.append(entry)
            if err in (1, 4):
                entry["steps"].append({"name": "Stream", "ok": False, "detail": "tail cannot hold a full frame: stop"})
                break
            off += 1
            resync = {"start": off, "end": off, "skipped": 0}
            entry["resync"] = resync
            continue
        resync = None
        counts["frames_parsed"] += 1
        sid = fields["sensor_id"]
        payload = buf[off + HEADER: off + HEADER + fields["plen"]]
        entry.update({"hex": buf[off:off + consumed].hex(), "sensor_id": sid, "fields": {"plen": fields["plen"],
                      "total": consumed, "crc": fields["crc_wire"]}})
        s = calib.get(sid)
        if s is None:
            counts["frames_unknown_sensor"] += 1
            entry["verdict"] = "passthrough"
            note = "not in calibration -> frames_unknown_sensor, skipped (spec 03)"
            if sid == can.SENSOR_VEHICLE_CAN:
                c = can.unpack_can_envelope_payload(payload)
                if c:
                    d = can.decode_obd(c[0], c[2])
                    entry["can"] = {"id": f"0x{c[0]:03X}", "data": c[2].hex(" ").upper(), "obd": d}
                    note = "vehicle CAN envelope: CRC-validated, then skipped by the C++ core as designed"
            steps.append({"name": f"Route sensor 0x{sid:04X}", "ok": True, "detail": note, "info": True})
        elif fields["plen"] != DETECTION_PAYLOAD:
            counts["frames_rejected_parse"] += 1
            entry["verdict"] = "rejected"
            entry["error"] = "UnpackDetectionPayload: payload_len != 12"
            steps.append({"name": "Unpack detection", "ok": False, "detail": f"{fields['plen']} B, need 12"})
        else:
            tid, xc, yc, zc, vxc, vyd, meta = struct.unpack("<HhhhhbB", payload)
            local = (xc * 0.01, yc * 0.01, zc * 0.01)
            veh = to_vehicle(s, local)
            vv = rot_vec(s, (vxc * 0.01, vyd * 0.1, 0.0))
            det = {"ts_us": fields["ts_us"], "sensor_id": sid, "track_id": tid, "x": veh[0], "y": veh[1], "z": veh[2],
                   "vx": vv[0], "vy": vv[1], "conf": (meta >> 4) / 15.0, "cls": meta & 0x0F}
            emitted.append(det)
            counts["frames_emitted"] += 1
            entry["verdict"] = "accepted"
            entry["detection"] = det
            steps.append({"name": f"Unpack + calibrate 0x{sid:04X}", "ok": True,
                          "detail": f"sensor ({local[0]:.2f}, {local[1]:.2f}, {local[2]:.2f}) -> ISO 8855 "
                                    f"({veh[0]:.2f}, {veh[1]:.2f}, {veh[2]:.2f}) m"})
        entries.append(entry)
        off += consumed
    for e in entries:
        r = e.pop("resync", None)
        if r and r["skipped"]:
            e["steps"].append({"name": "Resynchronise", "ok": True, "info": True,
                               "detail": f"advance 1 B at a time: {r['skipped'] + 1} rejects until next 0xAA55"})
            e["resync_bytes"] = r["skipped"] + 1
    return RefResult(entries, counts, emitted)


# ================================================================================================
# C++ black box
# ================================================================================================
def find_binary() -> Path:
    b = REPO_ROOT / "bazel-bin" / "src" / "telemetry_router"
    if not b.exists():
        print("[live-monitor] building C++ core: bazel build -c opt //src:telemetry_router", file=sys.stderr)
        subprocess.run(["bazel", "build", "-c", "opt", "//src:telemetry_router"], cwd=REPO_ROOT, check=True)
    return b


def run_cpp(binary: Path, buf: bytes, calib_path: Path, scratch: Path) -> Tuple[List[dict], dict, float]:
    scratch.write_bytes(buf)
    t0 = time.perf_counter()
    proc = subprocess.run([str(binary), "--input", str(scratch), "--output", "-", "--calibration", str(calib_path)],
                          capture_output=True, text=True, check=True)
    wall_ms = (time.perf_counter() - t0) * 1000.0
    dets = [json.loads(ln) for ln in proc.stdout.splitlines() if ln.strip()]
    stats = json.loads([ln for ln in proc.stderr.splitlines() if ln.startswith("{")][-1])
    return dets, stats, wall_ms


def reconcile(ref: RefResult, dets: List[dict], stats: dict) -> List[str]:
    problems = [f"{k}: C++ {stats.get(k)} vs reference {v}" for k, v in ref.counts.items() if stats.get(k) != v]
    if len(dets) != len(ref.emitted):
        problems.append(f"emitted rows: C++ {len(dets)} vs reference {len(ref.emitted)}")
    for c, r in zip(dets, ref.emitted):
        if (c["ts_us"], c["sensor_id"], c["track_id"]) != (r["ts_us"], r["sensor_id"], r["track_id"]):
            problems.append(f"order/id mismatch at ts {c['ts_us']}")
            break
        err = max(abs(c["x"] - r["x"]), abs(c["y"] - r["y"]), abs(c["z"] - r["z"]))
        r["cpp_err_m"] = err
        if err > POS_TOL_M:
            problems.append(f"T{c['track_id']} 0x{c['sensor_id']:04X}: position differs by {err:.4f} m")
    return problems


# ================================================================================================
# Engine + SSE server
# ================================================================================================
class Engine:
    def __init__(self, ticks: List[Tick], calib: Dict[int, dict], calib_path: Path, binary: Path, info: dict,
                 auto_fault_p: float) -> None:
        self.ticks, self.calib, self.calib_path, self.binary, self.info = ticks, calib, calib_path, binary, info
        self.lock = threading.Lock()
        self.clients: List[queue.Queue] = []
        self.pending_faults: List[str] = []
        self.auto_fault_p = auto_fault_p
        self.paused, self.speed, self.idx = False, 1.0, 0
        self.rng = random.Random(11)
        self.scratch = Path(tempfile.mkdtemp(prefix="live_monitor_")) / "tick.bin"
        self.reset_totals()

    def reset_totals(self) -> None:
        self.totals = {"frames_parsed": 0, "frames_rejected_parse": 0, "frames_unknown_sensor": 0,
                       "frames_emitted": 0, "frames_sent": 0, "faults_injected": 0, "mismatch_ticks": 0,
                       "ticks": 0, "p99_us_max": 0.0}
        self.can_state: Dict[str, float] = {}

    def init_event(self) -> dict:
        sensors = {sid: {k: v for k, v in s.items() if k != "R"} for sid, s in self.calib.items()}
        return {"type": "init", "info": self.info, "sensors": sensors, "faults": FAULTS, "tick_ms": TICK_US / 1000,
                "n_ticks": len(self.ticks), "paused": self.paused, "speed": self.speed,
                "auto_fault_p": self.auto_fault_p}

    def broadcast(self, ev: dict) -> None:
        msg = json.dumps(ev, separators=(",", ":"))
        with self.lock:
            for q in list(self.clients):
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    try:
                        q.get_nowait()
                        q.put_nowait(msg)
                    except queue.Empty:
                        pass

    def control(self, body: dict) -> dict:
        with self.lock:
            a = body.get("action")
            if a == "pause":
                self.paused = True
            elif a == "play":
                self.paused = False
            elif a == "speed":
                self.speed = max(0.1, min(8.0, float(body.get("value", 1.0))))
            elif a == "restart":
                self.idx = len(self.ticks)  # loop wraps on next step
            elif a == "fault" and body.get("kind") in FAULTS:
                self.pending_faults.append(body["kind"])
            elif a == "auto_faults":
                self.auto_fault_p = max(0.0, min(0.5, float(body.get("value", 0.0))))
            return {"paused": self.paused, "speed": self.speed, "auto_fault_p": self.auto_fault_p,
                    "pending_faults": len(self.pending_faults)}

    def step(self) -> dict:
        tick = self.ticks[self.idx]
        frames = list(tick.frames)
        with self.lock:
            faults, self.pending_faults = self.pending_faults, []
            p = self.auto_fault_p
        # Manual faults prefer ADAS frames (so the BEV visibly loses a point); fall back to any frame.
        for kind in faults:
            cands = [i for i, w in enumerate(frames) if w.kind == "adas" and not w.fault] or \
                    [i for i, w in enumerate(frames) if not w.fault]
            if cands:
                i = self.rng.choice(cands)
                frames[i] = apply_fault(frames[i], kind, self.rng)
            else:
                with self.lock:
                    self.pending_faults.append(kind)
        for i, w in enumerate(frames):
            if p and not w.fault and self.rng.random() < p:
                frames[i] = apply_fault(w, self.rng.choice(list(FAULTS)), self.rng)

        sources, buf, off = [], bytearray(), 0
        for w in frames:
            sources.append((off, w))
            buf += w.data
            off += len(w.data)
        ref = reference_scan(bytes(buf), sources, self.calib)
        if buf:
            dets, stats, wall_ms = run_cpp(self.binary, bytes(buf), self.calib_path, self.scratch)
        else:
            dets, stats, wall_ms = [], {k: 0 for k in ref.counts}, 0.0
        problems = reconcile(ref, dets, stats)
        for e, r in zip([e for e in ref.entries if e.get("detection")], ref.emitted):
            e["cpp_err_m"] = r.get("cpp_err_m")

        for e in ref.entries:
            obd = (e.get("can") or {}).get("obd")
            if obd and obd["kind"] == "response" and "value" in obd:
                self.can_state[obd["signal"]] = obd["value"]
        cs = dict(self.can_state)
        if "vehicle_speed" in cs:
            cs["motor_rpm_expected"] = can.kmh_to_motor_rpm(cs["vehicle_speed"])
            cs["wheel_pulse_hz"] = can.wheel_pulse_hz(cs["vehicle_speed"] / 3.6)
            if "motor_rpm" in cs:
                dev = abs(cs["motor_rpm"] - cs["motor_rpm_expected"])
                # speed PID is integer km/h -> +-0.5 km/h quantisation ~ +-35 rpm, plus timing skew
                cs["ratio_ok"] = dev <= 80 + 0.05 * cs["motor_rpm_expected"]
        lead = [d for d in dets if d["track_id"] == 1 and d["sensor_id"] == 0x0100]
        n_faults = sum(1 for w in frames if w.fault)

        t = self.totals
        for k in ("frames_parsed", "frames_rejected_parse", "frames_unknown_sensor", "frames_emitted"):
            t[k] += stats.get(k, 0)
        t["frames_sent"] += len(frames)
        t["faults_injected"] += n_faults
        t["ticks"] += 1
        t["mismatch_ticks"] += bool(problems)
        t["p99_us_max"] = max(t["p99_us_max"], float(stats.get("p99_latency_us", 0.0)))
        return {"type": "tick", "tick": self.idx, "t_s": tick.t_us / 1e6, "ego": {"v": tick.ego_v, "s": tick.ego_s},
                "can": cs, "lead_gap_m": (lead[0]["x"] - BUMPER_X) if lead else None, "detections": dets,
                "entries": ref.entries, "tick_counts": {**stats, "frames_sent": len(frames), "faults": n_faults},
                "ref_counts": ref.counts, "problems": problems, "totals": dict(t), "cpp_wall_ms": round(wall_ms, 2),
                "bytes": len(buf)}

    def run(self) -> None:
        while True:
            with self.lock:
                paused, speed = self.paused, self.speed
            if paused or not self.clients:
                time.sleep(0.05)
                continue
            if self.idx >= len(self.ticks):
                self.idx = 0
                self.reset_totals()
                self.broadcast({"type": "restart"})
            started = time.monotonic()
            try:
                ev = self.step()
            except Exception as exc:  # keep the server alive; surface the problem in the UI
                ev = {"type": "error", "message": f"{type(exc).__name__}: {exc}", "tick": self.idx}
            self.broadcast(ev)
            self.idx += 1
            time.sleep(max(0.0, TICK_US / 1e6 / speed - (time.monotonic() - started)))


def make_handler(engine: Engine, html: bytes):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args) -> None:  # quiet
            pass

        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html)
            elif self.path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                q: queue.Queue = queue.Queue(maxsize=400)
                q.put(json.dumps(engine.init_event()))
                with engine.lock:
                    engine.clients.append(q)
                try:
                    while True:
                        try:
                            msg = q.get(timeout=10)
                            self.wfile.write(f"data: {msg}\n\n".encode())
                        except queue.Empty:
                            self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    with engine.lock:
                        if q in engine.clients:
                            engine.clients.remove(q)
            else:
                self.send_error(404)

        def do_POST(self) -> None:
            if self.path != "/api/control":
                self.send_error(404)
                return
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                out = json.dumps(engine.control(body)).encode()
            except (ValueError, TypeError) as exc:
                self.send_error(400, str(exc))
                return
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(out)

    return Handler


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Live C++ frame-validation monitor for BAW Pony CAN + ADAS")
    ap.add_argument("--candump", type=Path, default=REPO_ROOT / "examples" / "baw_pony" / "obd_urban_drive.candump",
                    help="candump -l log (default: bundled BAW Pony example; or a capture from tools/can_capture.py)")
    ap.add_argument("--calibration", type=Path, default=REPO_ROOT / "configs" / "allview_cityzen.csv")
    ap.add_argument("--no-adas", action="store_true", help="Only replay the CAN log (no synthetic ADAS tracks)")
    ap.add_argument("--auto-faults", type=float, default=0.0, help="Probability of corrupting each frame (e.g. 0.01)")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-open", action="store_true", help="Do not open a browser")
    args = ap.parse_args(argv)

    can_frames = can.read_candump(args.candump)
    if not can_frames:
        print(f"error: no CAN frames in {args.candump}", file=sys.stderr)
        return 1
    calib = load_calibration(args.calibration)
    ticks = build_scenario(can_frames, calib, with_adas=not args.no_adas)
    synthetic = args.candump.name == "obd_urban_drive.candump"
    info = {"vehicle": "BAW Pony / Allview CityZEN (BAW7000UL47BEV)",
            "candump": args.candump.name, "calibration": args.calibration.name, "can_frames": len(can_frames),
            "duration_s": round(len(ticks) * TICK_US / 1e6, 1), "synthetic_can": synthetic,
            "adas": "synthetic, driven by CAN ego speed" if not args.no_adas else "off"}
    engine = Engine(ticks, calib, args.calibration.resolve(), find_binary(), info, args.auto_faults)
    threading.Thread(target=engine.run, daemon=True).start()

    html = (TOOLS / "live_monitor_ui.html").read_bytes()
    try:
        server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(engine, html))
    except OSError as e:
        print(f"error: port {args.port} unavailable ({e}). Another live-monitor running? Use --port 8766", file=sys.stderr)
        return 1
    server.daemon_threads = True
    url = f"http://127.0.0.1:{args.port}/"
    print(f"[live-monitor] {len(can_frames)} CAN frames from {args.candump.name}, {len(ticks)} ticks")
    print(f"[live-monitor] open {url}   (Ctrl-C to stop)")
    if not args.no_open:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
