#!/usr/bin/env python3
"""Vehicle CAN capture tool for telemetry-core (stdlib only). Full guide: docs/capture.md

Records CAN traffic from a real car (BAW Pony / Allview CityZEN or any ISO 15765-4 vehicle) and writes
the standard formats the rest of the repo consumes:

  <out>.candump    Linux `candump -l` text log   (portable: can-utils, SavvyCAN, python-can, cantools)
  <out>.bin        telemetry-core wire stream    (0xAA55 envelope, sensor 0x0200, CRC-16) -> black box / live monitor
  <out>.meta.json  capture metadata              (source, timing, per-ID counts, decoded signal ranges)

Sources:
  socketcan   Linux SocketCAN interface (e.g. can0 on a Raspberry Pi + CAN HAT / USB-CAN). Listen-only unless --obd-poll.
  elm327      ELM327 / OBDLink / vLinker USB or Bluetooth-serial adapter (macOS + Linux). Polls OBD-II Mode 01 PIDs.
  candump     Convert an existing `candump -l` log into the standard trio.
  simulate    Real-time synthetic BAW Pony urban drive (no hardware; for testing the pipeline).

Examples:
  ./bin/can-capture simulate --duration 20 --out captures/sim_test
  ./bin/can-capture elm327 --port /dev/cu.usbserial-1420 --discover
  ./bin/can-capture elm327 --port /dev/cu.usbserial-1420 --duration 300 --out captures/pony_city_loop
  ./bin/can-capture elm327 --port tcp://192.168.0.10:35000 --monitor --out captures/pony_sniff
  ./bin/can-capture socketcan --iface can0 --obd-poll --duration 300 --out captures/pony_city_loop
  ./bin/can-capture candump --log candump-2026-12-15_101500.log --out captures/pony_from_pi
"""

from __future__ import annotations

import argparse
import json
import os
import select
import socket
import struct
import sys
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Dict, Iterator, List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))
REPO_ROOT = Path(__file__).resolve().parent.parent

import baw_pony_can as can  # noqa: E402
from baw_pony_can import (  # noqa: E402
    OBD_REQUEST_ID,
    PID_ACCEL_PEDAL_D,
    PID_ENGINE_RPM,
    PID_VEHICLE_SPEED,
    CanFrame,
    decode_obd,
    format_candump,
    generate_obd_drive,
    obd_request,
    pack_can_envelope,
    read_candump,
)

TOOL_VERSION = "1.0.0"
DEFAULT_PIDS = [PID_VEHICLE_SPEED, PID_ENGINE_RPM, PID_ACCEL_PEDAL_D]
VEHICLE = "BAW Pony / Allview CityZEN (BAW7000UL47BEV, e13*168/2013*01547*05)"


# ================================================================================================
# Output: streams candump + .bin to disk as frames arrive (crash-safe), then writes metadata.
# ================================================================================================
class CaptureWriter:
    def __init__(self, out_stem: Path, source_desc: dict) -> None:
        out_stem.parent.mkdir(parents=True, exist_ok=True)
        self.stem = out_stem
        self.paths = {
            "candump": out_stem.with_suffix(".candump"),
            "bin": out_stem.with_suffix(".bin"),
            "meta": out_stem.with_suffix(".meta.json"),
        }
        self._log = self.paths["candump"].open("w", buffering=1)
        self._bin = self.paths["bin"].open("wb")
        self.source = source_desc
        self.started_utc = datetime.now(timezone.utc).isoformat(timespec="seconds")
        self.t0: Optional[float] = None
        self.t_last = 0.0
        self.count = 0
        self.per_id: Counter = Counter()
        self.signals: Dict[str, dict] = {}
        self._last_flush = 0.0

    def write(self, frame: CanFrame) -> Optional[dict]:
        if self.t0 is None:
            self.t0 = frame.timestamp_s
        self.t_last = frame.timestamp_s
        self._log.write(format_candump(frame) + "\n")
        ts_us = can.envelope_ts_us(frame.timestamp_s, self.t0)  # clamped: wall clock may step backwards
        self._bin.write(pack_can_envelope(ts_us, frame))
        if time.time() - self._last_flush > 0.5:  # survive a kill / laptop sleep with <0.5 s data loss
            self._bin.flush()
            self._last_flush = time.time()
        self.count += 1
        self.per_id[f"0x{frame.can_id:03X}"] += 1
        decoded = decode_obd(frame.can_id, frame.data)
        if decoded and decoded["kind"] == "response" and "value" in decoded:
            s = self.signals.setdefault(
                decoded["signal"], {"unit": decoded["unit"], "min": decoded["value"], "max": decoded["value"], "n": 0}
            )
            s["min"] = min(s["min"], decoded["value"])
            s["max"] = max(s["max"], decoded["value"])
            s["n"] += 1
        return decoded

    def close(self, notes: str = "") -> dict:
        self._log.close()
        self._bin.close()
        meta = {
            "tool": f"telemetry-core can_capture {TOOL_VERSION}",
            "vehicle": VEHICLE,
            "source": self.source,
            "started_utc": self.started_utc,
            "duration_s": round(self.t_last - self.t0, 3) if self.t0 is not None else 0.0,
            "frames": self.count,
            "frames_per_can_id": dict(sorted(self.per_id.items())),
            "decoded_signals": self.signals,
            "files": {k: p.name for k, p in self.paths.items()},
            "bin_format": "specs/01-binary-protocol.md envelope, sensor_id 0x0200 (specs/changes/live-can-monitor.md)",
            "notes": notes,
        }
        self.paths["meta"].write_text(json.dumps(meta, indent=2) + "\n")
        return meta


# ================================================================================================
# Sources: each yields CanFrame objects until stop() returns True.
# ================================================================================================
StopFn = Callable[[], bool]


def source_simulate(stop: StopFn, speed: float) -> Iterator[CanFrame]:
    frames = generate_obd_drive()
    wall0, sim0 = time.time(), frames[0].timestamp_s
    for f in frames:
        delay = wall0 + (f.timestamp_s - sim0) / speed - time.time()
        if delay > 0:
            time.sleep(delay)
        if stop():
            return
        yield CanFrame(wall0 + (f.timestamp_s - sim0) / speed, f.can_id, f.data, f.extended, "sim0")


def source_candump(log: Path) -> Iterator[CanFrame]:
    frames = read_candump(log)
    if not frames:
        raise SystemExit(f"error: no classic CAN frames found in {log} (expected `candump -l` format)")
    yield from frames


# ---- Linux SocketCAN ---------------------------------------------------------------------------
CAN_FRAME_FMT = "=IB3x8s"
CAN_EFF_FLAG, CAN_RTR_FLAG, CAN_ERR_FLAG = 0x8000_0000, 0x4000_0000, 0x2000_0000


def source_socketcan(stop: StopFn, iface: str, poll_pids: Optional[List[int]], poll_hz: float) -> Iterator[CanFrame]:
    if not hasattr(socket, "AF_CAN"):
        raise SystemExit("error: SocketCAN needs Linux. On macOS use the `elm327` source or record on a Pi with candump.")
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        sock.bind((iface,))
    except OSError as e:
        raise SystemExit(f"error: cannot bind {iface}: {e}. Bring it up: sudo ip link set {iface} up type can bitrate 500000")
    sock.setblocking(False)
    next_poll, idx, tx_errors = time.time(), 0, 0
    period = 1.0 / (poll_hz * len(poll_pids)) if poll_pids else 0.0
    try:
        while not stop():
            now = time.time()
            if poll_pids and now >= next_poll:
                data = obd_request(poll_pids[idx % len(poll_pids)])
                idx += 1
                next_poll = now + period
                try:
                    sock.send(struct.pack(CAN_FRAME_FMT, OBD_REQUEST_ID, len(data), data))
                    yield CanFrame(now, OBD_REQUEST_ID, data, False, iface)  # own TX is not looped back by default
                except OSError as e:  # TX queue full / no ACK / interface listen-only: keep receiving
                    tx_errors += 1
                    if tx_errors in (1, 100, 1000):
                        print(f"\n[socketcan] WARNING: transmit failed ({e}); {tx_errors} so far. Listen-only interface?"
                              " Recording continues.", file=sys.stderr)
            ready, _, _ = select.select([sock], [], [], 0.005)
            if not ready:
                continue
            raw = sock.recv(16)
            can_id, dlc, data = struct.unpack(CAN_FRAME_FMT, raw)
            if can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG):
                continue
            ext = bool(can_id & CAN_EFF_FLAG)
            yield CanFrame(time.time(), can_id & (0x1FFF_FFFF if ext else 0x7FF), data[:dlc], ext, iface)
    finally:
        sock.close()


# ---- ELM327-compatible serial adapters ---------------------------------------------------------
class Elm327:
    """Minimal ELM327 driver over a raw termios serial port (no pyserial dependency)."""

    def __init__(self, port: str, baud: int) -> None:
        self._sock: Optional[socket.socket] = None
        if port.startswith("tcp://"):  # Wi-Fi ELM327 clones: tcp://192.168.0.10:35000
            host, _, tcp_port = port[6:].rpartition(":")
            try:
                self._sock = socket.create_connection((host, int(tcp_port)), timeout=5)
            except (OSError, ValueError) as e:
                raise SystemExit(f"error: cannot connect to {port}: {e}. Join the adapter's Wi-Fi network first.")
            self.fd = self._sock.fileno()
            return
        import termios

        try:
            # O_NONBLOCK: on macOS opening /dev/tty.* otherwise blocks forever waiting for carrier detect.
            self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            raise SystemExit(f"error: cannot open {port}: {e}. List adapters with: ls /dev/cu.* /dev/ttyUSB* 2>/dev/null")
        import fcntl

        fcntl.fcntl(self.fd, fcntl.F_SETFL, fcntl.fcntl(self.fd, fcntl.F_GETFL) & ~os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        speed = getattr(termios, f"B{baud}", None)
        if speed is None:
            raise SystemExit(f"error: unsupported baud rate {baud}")
        attrs[0] = 0  # iflag
        attrs[1] = 0  # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag
        attrs[3] = 0  # lflag (raw)
        attrs[4] = attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 1
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def command(self, cmd: str, timeout: float = 2.0) -> List[str]:
        os.write(self.fd, (cmd + "\r").encode("ascii"))
        buf, deadline = b"", time.time() + timeout
        while time.time() < deadline:
            r, _, _ = select.select([self.fd], [], [], 0.05)
            if r:
                buf += os.read(self.fd, 256)
                if buf.rstrip().endswith(b">"):
                    break
        text = buf.decode("ascii", "replace").replace(">", "")
        return [ln.strip() for ln in text.replace("\r", "\n").split("\n") if ln.strip() and ln.strip() != cmd]

    def read_lines(self, timeout: float) -> List[str]:
        """Monitor mode: returns whatever complete lines arrived within `timeout`."""
        r, _, _ = select.select([self.fd], [], [], timeout)
        if r:
            self._pending += os.read(self.fd, 4096)
        *lines, self._pending = self._pending.replace(b"\r", b"\n").split(b"\n")
        return [ln.decode("ascii", "replace").strip().lstrip(">") for ln in lines if ln.strip()]

    _pending = b""

    def close(self) -> None:
        try:
            os.write(self.fd, b"\r")  # any byte stops ATMA monitor mode
        except OSError:
            pass
        if self._sock is not None:
            self._sock.close()
        else:
            os.close(self.fd)


ELM_NOISE = ("SEARCHING", "NO DATA", "CAN ERROR", "STOPPED", "BUS INIT", "?", "OK", "UNABLE", "BUFFER FULL", "ERROR")


def parse_elm_line(line: str, extended: bool = False) -> Optional[CanFrame]:
    """Parses a header-on, spaces-on ELM line: '7E8 03 41 0D 28' or '18 DA F1 10 03 41 0D 28'.

    The header width is detected from the line (3-char token = 11-bit, four 2-char tokens = 29-bit), so
    `--protocol 0` (auto) works on either kind of car. `extended` is kept for API compatibility only.
    """
    if line.upper().startswith(ELM_NOISE):
        return None
    tokens = line.split()
    try:
        if len(tokens) >= 5 and all(len(t) == 2 for t in tokens[:4]):
            can_id, data_tok, extended = int("".join(tokens[:4]), 16), tokens[4:], True
        elif len(tokens) >= 2 and len(tokens[0]) == 3:
            can_id, data_tok, extended = int(tokens[0], 16), tokens[1:], False
        else:
            return None
        data = bytes(int(t, 16) for t in data_tok)
    except ValueError:
        return None
    if len(data) > 8 or any(len(t) != 2 for t in data_tok):
        return None
    return CanFrame(time.time(), can_id, data, extended, "elm0")


def elm_open(port: str, baud: int, protocol: str) -> Elm327:
    elm = Elm327(port, baud)
    reset = elm.command("ATZ", timeout=3.0)
    print(f"[elm327] {' '.join(reset) or 'no banner (check port/baud: ELM327 v1.x = 38400, OBDLink = 115200)'}")
    for cmd in ("ATE0", "ATL0", "ATS1", "ATH1", "ATCAF1", f"ATSP{protocol}"):
        elm.command(cmd)
    return elm


def elm_discover(elm: Elm327, extended: bool) -> List[int]:
    """Mode 01 PID 0x00/0x20/0x40/... bitmaps -> list of PIDs the ECU says it supports."""
    supported: List[int] = []
    base = 0x00
    while base <= 0xC0:
        frames = [f for f in (parse_elm_line(ln, extended) for ln in elm.command(f"01{base:02X}", 5.0)) if f]
        resp = next((f for f in frames if len(f.data) >= 7 and f.data[1] == 0x41 and f.data[2] == base), None)
        if resp is None:
            break
        bits = int.from_bytes(resp.data[3:7], "big")
        supported += [base + i + 1 for i in range(32) if bits & (1 << (31 - i))]
        if not bits & 1:
            break
        base += 0x20
    return [p for p in supported if p % 0x20 != 0]


def source_elm327(stop: StopFn, elm: Elm327, pids: List[int], extended: bool) -> Iterator[CanFrame]:
    idx, silent = 0, 0
    suffix = "1"  # "010D1": return after the first ECU reply (ELM327 >= v1.3); old clones answer "?"
    while not stop():
        pid = pids[idx % len(pids)]
        idx += 1
        t_req = time.time()
        yield CanFrame(t_req, OBD_REQUEST_ID, obd_request(pid), False, "elm0")
        got = False
        lines = elm.command(f"01{pid:02X}{suffix}", timeout=1.0)
        if suffix and lines and all(ln.strip() == "?" for ln in lines):
            print("\n[elm327] adapter rejects the fast-poll suffix (firmware < v1.3): using plain requests",
                  file=sys.stderr)
            suffix = ""
            lines = elm.command(f"01{pid:02X}", timeout=1.5)
        for line in lines:
            frame = parse_elm_line(line, extended)
            if frame is not None:
                got = True
                yield frame
        silent = 0 if got else silent + 1
        if silent and silent % (3 * len(pids)) == 0:
            print(f"\n[elm327] WARNING: no ECU answer for {silent} requests. Ignition ON (READY)? "
                  "Try --discover, --protocol 0, or passive --monitor.", file=sys.stderr)


def source_elm327_monitor(stop: StopFn, elm: Elm327, extended: bool) -> Iterator[CanFrame]:
    """Passive sniffing (ATMA): records every frame the adapter sees, transmits nothing on the bus."""
    elm.command("ATCAF0")  # raw frames: show all data bytes, no ISO-TP formatting
    os.write(elm.fd, b"ATMA\r")
    overflow_warned = False
    while not stop():
        for line in elm.read_lines(0.05):
            if "BUFFER FULL" in line.upper() and not overflow_warned:
                overflow_warned = True
                print("\n[elm327] WARNING: adapter BUFFER FULL - bus is faster than serial link; frames dropped. "
                      "Use --baud 115200+ (OBDLink) or a SocketCAN interface for full-rate logging.", file=sys.stderr)
            frame = parse_elm_line(line, extended)
            if frame is not None:
                yield frame


# ================================================================================================
def parse_pids(text: str) -> List[int]:
    return [int(p, 16) for p in text.split(",") if p.strip()]


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Capture vehicle CAN into telemetry-core standard formats (docs/capture.md)")
    sub = ap.add_subparsers(dest="source", required=True)

    def common(p: argparse.ArgumentParser) -> None:
        p.add_argument("--out", type=Path, default=None, help="Output stem (default: captures/<source>_<UTC time>)")
        p.add_argument("--duration", type=float, default=0.0, help="Stop after N seconds (default: until Ctrl-C)")
        p.add_argument("--notes", default="", help="Free text stored in <out>.meta.json (route, weather, driver...)")
        p.add_argument("--quiet", action="store_true")

    p = sub.add_parser("simulate", help="Real-time synthetic BAW Pony drive (no hardware)")
    common(p)
    p.add_argument("--speed", type=float, default=1.0, help="Playback speed factor (default 1.0 = real time)")

    p = sub.add_parser("candump", help="Convert an existing `candump -l` log")
    common(p)
    p.add_argument("--log", type=Path, required=True)

    p = sub.add_parser("socketcan", help="Linux SocketCAN interface (listen-only unless --obd-poll)")
    common(p)
    p.add_argument("--iface", default="can0")
    p.add_argument("--obd-poll", action="store_true", help="Actively transmit OBD-II Mode 01 requests on 0x7DF")
    p.add_argument("--pids", type=parse_pids, default=DEFAULT_PIDS, help="Hex PID list, e.g. 0D,0C,49")
    p.add_argument("--poll-hz", type=float, default=10.0, help="Poll rate per PID (default 10 Hz)")

    p = sub.add_parser("elm327", help="ELM327 / OBDLink serial adapter (macOS + Linux)")
    common(p)
    p.add_argument("--port", required=True,
                   help="/dev/cu.usbserial-XXXX (macOS USB/Bluetooth), /dev/ttyUSB0 (Linux), tcp://192.168.0.10:35000 (Wi-Fi)")
    p.add_argument("--baud", type=int, default=38400, help="38400 (ELM327 v1.x clones) or 115200 (OBDLink SX/EX)")
    p.add_argument("--protocol", default="6", help="ATSP: 6=ISO15765 11bit/500k (default), 7=29bit/500k, 0=auto")
    p.add_argument("--pids", type=parse_pids, default=DEFAULT_PIDS, help="Hex PID list, e.g. 0D,0C,49")
    p.add_argument("--discover", action="store_true", help="Only list the Mode 01 PIDs the car supports, then exit")
    p.add_argument("--monitor", action="store_true", help="Passive sniff of all bus traffic (ATMA); transmits nothing")

    args = ap.parse_args(argv)
    t_start = time.time()

    def stop() -> bool:
        return args.duration > 0 and time.time() - t_start >= args.duration

    elm: Optional[Elm327] = None
    extended = getattr(args, "protocol", "6") in ("7", "9")
    if args.source == "simulate":
        frames = source_simulate(stop, args.speed)
        desc = {"type": "simulate", "speed": args.speed, "synthetic": True}
    elif args.source == "candump":
        frames = source_candump(args.log)
        desc = {"type": "candump", "log": str(args.log)}
    elif args.source == "socketcan":
        frames = source_socketcan(stop, args.iface, args.pids if args.obd_poll else None, args.poll_hz)
        desc = {"type": "socketcan", "iface": args.iface, "obd_poll": args.obd_poll,
                "pids": [f"0x{p:02X}" for p in args.pids] if args.obd_poll else []}
    else:
        elm = elm_open(args.port, args.baud, args.protocol)
        if args.discover:
            pids = elm_discover(elm, extended)
            elm.close()
            print("Supported Mode 01 PIDs:", " ".join(f"{p:02X}" for p in pids) or "none (ignition on? protocol?)")
            print(f"Capture them with: --pids {','.join(f'{p:02X}' for p in pids if p in (0x0C, 0x0D, 0x49)) or '0D'}")
            return 0
        if args.monitor:
            frames = source_elm327_monitor(stop, elm, extended)
        else:
            frames = source_elm327(stop, elm, args.pids, extended)
        desc = {"type": "elm327", "port": args.port, "baud": args.baud, "protocol": args.protocol,
                "mode": "monitor" if args.monitor else "obd_poll",
                "pids": [] if args.monitor else [f"0x{p:02X}" for p in args.pids]}

    stem = args.out or REPO_ROOT / "captures" / f"{args.source}_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}"
    writer = CaptureWriter(stem, desc)
    print(f"[capture] {args.source} -> {stem}.{{candump,bin,meta.json}}  (Ctrl-C to stop)")
    latest: Dict[str, float] = {}
    last_print = 0.0
    try:
        for frame in frames:
            decoded = writer.write(frame)
            if decoded and "value" in decoded:
                latest[decoded["signal"]] = decoded["value"]
            if not args.quiet and time.time() - last_print > 0.5:
                last_print = time.time()
                sig = "  ".join(f"{k}={v:.1f}" for k, v in sorted(latest.items()))
                print(f"\r[capture] {writer.count:6d} frames  {sig}   ", end="", flush=True)
            # Sources check stop() themselves between request/response cycles, so no half-cycle is cut off.
    except KeyboardInterrupt:
        pass
    except BaseException:
        # Source failed before/while capturing (bad interface, adapter unplugged...): keep what was
        # recorded, but do not leave empty placeholder files behind.
        if elm is not None:
            elm.close()
        writer.close(args.notes)
        if writer.count == 0:
            for path in writer.paths.values():
                path.unlink(missing_ok=True)
        raise
    if elm is not None:
        elm.close()
    meta = writer.close(args.notes)
    print(f"\n[capture] done: {meta['frames']} frames in {meta['duration_s']} s")
    for k, path in writer.paths.items():
        print(f"  {k:8s} {path}")
    print(f"Next: ./bin/telemetry-blackbox {writer.paths['bin']} -   |   ./bin/live-monitor --candump {writer.paths['candump']}")
    return 0 if meta["frames"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
