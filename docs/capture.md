# Vehicle CAN Capture Guide (`./bin/can-capture`)

Record CAN data from a real BAW Pony / Allview CityZEN (or any ISO 15765-4 car). Captures are saved in the standard
formats the rest of `telemetry-core` reads: the C++ black box, the live monitor and `pytest` regression tests.

```text
  car OBD port ──▶ adapter ──▶ ./bin/can-capture ──▶ captures/<name>.candump    (Linux candump -l text, any CAN tool reads it)
                                                 ├─▶ captures/<name>.bin        (telemetry-core 0xAA55 + CRC-16 wire stream)
                                                 └─▶ captures/<name>.meta.json  (source, duration, per-ID counts, signal ranges)
```

Python 3.9+ standard library only. No `pip install` is needed for the tool or its adapters.

---

## 1. Car-day checklist (print this)

**The day before, at your desk (5 min)**

```bash
./bin/can-capture simulate --duration 10 --out captures/desk_check      # must print "done: ~2000 frames"
./bin/telemetry-blackbox captures/desk_check.bin - > /dev/null          # stderr: frames_rejected_parse = 0
./bin/live-monitor --candump captures/desk_check.candump                # browser opens, ticks run
```

- [ ] Laptop charged, plus a car charger. Disable sleep while the lid is open: `caffeinate -dims` in a spare terminal.
- [ ] Adapter plugged into the laptop once, so you know its port name (see §2).
- [ ] Build the C++ core while you still have internet: `bazel build -c opt //src:telemetry_router`.

**At the car**

1. Find the OBD-II port. On the Pony it's in the **footwell** (homologation drawing `BAW7000UL47BEV-47`).
2. Plug the adapter into the OBD port, and the USB cable into the laptop (or pair Bluetooth / join the Wi-Fi).
3. Switch the car to **READY / ignition ON**. Many EV control units don't answer while the car is off.
4. **Discover** what the car answers to:
   ```bash
   ./bin/can-capture elm327 --port /dev/cu.usbserial-XXXX --discover
   ```
   You get `Supported Mode 01 PIDs: …` and a suggested `--pids` line. Write it down.
5. **Stationary test** (30 s, car not moving): check that numbers update live in the terminal:
   ```bash
   ./bin/can-capture elm327 --port /dev/cu.usbserial-XXXX --pids 0D,0C,49 --duration 30 --out captures/pony_static
   ```
6. **Drive capture**. A passenger runs the laptop. Press Ctrl-C at the end, or set `--duration`:
   ```bash
   ./bin/can-capture elm327 --port /dev/cu.usbserial-XXXX --pids 0D,0C,49 \
       --notes "city loop, dry, driver A" --out captures/pony_city_loop_01
   ```
7. If step 4 found nothing, record passively instead (§4): `--monitor`.
8. **Unplug the adapter** when you're done. ELM327 adapters drain the 12 V battery of a parked car.

> **Safety.** The driver never touches the laptop. `--obd-poll`/ELM polling only sends read-only **Mode 01** requests
> (the same ones a garage scan tool sends). `--monitor` and listen-only SocketCAN send **nothing** on the bus.
> The tool never sends any other diagnostic mode.

---

## 2. Hardware & port names

| Adapter | Source | `--port` / `--iface` | Notes |
| :--- | :--- | :--- | :--- |
| ELM327 USB clone | `elm327` | macOS `/dev/cu.usbserial-*` / `/dev/cu.wchusbserial-*`, Linux `/dev/ttyUSB0` | `--baud 38400` (default) |
| OBDLink SX / EX (USB) | `elm327` | as above | `--baud 115200`; fast enough for `--monitor` |
| ELM327 Bluetooth | `elm327` | macOS: pair it first, then `/dev/cu.<adapter-name>` | PIN usually `1234` or `0000` |
| ELM327 Wi-Fi | `elm327` | `tcp://192.168.0.10:35000` | Join the adapter's Wi-Fi network first |
| Raspberry Pi + CAN HAT / USB-CAN (PCAN, CANable) | `socketcan` | `can0` | Linux only; records **every** frame at full bus rate |

Find the port on macOS: `ls /dev/cu.*`, then plug the adapter in and run it again. The new entry is the adapter.
Use `/dev/cu.*`, not `/dev/tty.*`. The tool handles both, but `cu` is the correct one for outgoing connections.

SocketCAN setup (Linux, 500 kbit/s per ISO 15765-4):

```bash
sudo ip link set can0 up type can bitrate 500000 listen-only on    # hardware listen-only: safest for passive logging
./bin/can-capture socketcan --iface can0 --duration 600 --out captures/pony_raw_01
# To poll OBD-II too, the interface must NOT be listen-only:
sudo ip link set can0 down && sudo ip link set can0 up type can bitrate 500000
./bin/can-capture socketcan --iface can0 --obd-poll --pids 0D,0C,49 --out captures/pony_raw_obd_01
```

You can also record on the Pi with plain `candump -l can0`, copy the log over and convert it (§3, `candump` source).

---

## 3. Command reference

```text
./bin/can-capture <source> [options]

sources
  simulate    Real-time synthetic BAW Pony drive (no hardware)     --speed <factor>
  elm327      ELM327 / OBDLink adapter                             --port <dev|tcp://host:port> [--baud 38400]
                                                                   [--protocol 6] [--pids 0D,0C,49]
                                                                   [--discover] [--monitor]
  socketcan   Linux SocketCAN                                      --iface can0 [--obd-poll] [--pids ..] [--poll-hz 10]
  candump     Convert an existing `candump -l` log                 --log <file>

common
  --out <stem>        output path without extension (default captures/<source>_<UTC time>)
  --duration <s>      stop automatically (default: run until Ctrl-C)
  --notes "<text>"    stored in meta.json (route, weather, tyre pressure, driver...)
  --quiet             no live terminal readout
```

`--protocol` (ELM `ATSP`): `6` = ISO 15765-4 CAN 11-bit/500 k (default, standard for EU cars from 2008 onwards). `7` = 29-bit/500 k.
`0` = let the adapter auto-detect.

Default PIDs (SAE J1979 Mode 01), decoded by `tools/baw_pony_can.py`:

| PID | Signal | Decode |
| :---: | :--- | :--- |
| `0D` | vehicle speed | `A` km/h |
| `0C` | motor speed (reported as engine rpm) | `(256A+B)/4` rpm |
| `49` | accelerator pedal D | `100·A/255` % |

Other PIDs (`--pids 0D,0C,49,5B,42`) are captured and stored. The live monitor shows their raw bytes.

---

## 4. If the car doesn't answer

| Symptom | Fix |
| :--- | :--- |
| `no banner (check port/baud…)` | Wrong port, or try `--baud 115200` (OBDLink) / `--baud 9600` (some Bluetooth clones) |
| `cannot open … Resource busy` | Another app (Car Scanner, Torque, screen) holds the port: close it |
| `Supported Mode 01 PIDs: none` | Car not READY; try `--protocol 0`; then `--protocol 7` (29-bit) |
| `WARNING: no ECU answer for N requests` | Same as above. Some L7e quadricycles only partly implement OBD Mode 01 |
| Speed answers but `0C` doesn't | Normal for some EVs. Capture `--pids 0D,49` |
| Nothing works in polling mode | `--monitor`: record whatever the VCU/ABS broadcast on the port (passive) |
| `BUFFER FULL` in monitor mode | The bus is faster than the adapter's serial link. Use OBDLink at 115200, or SocketCAN |
| Capture stops when the lid closes | Run `caffeinate -dims` (macOS) before starting |

There is **no public DBC** for the BAW Pony. Monitor-mode captures contain the car's own broadcast frames (`0x3A1`, …),
which have to be reverse-engineered, for example by correlating byte changes with `0D` speed recorded in a polled run.

---

## 5. Using a capture afterwards

```bash
# 1. Black box: every frame must pass sync/length/CRC (frames_rejected_parse = 0)
./bin/telemetry-blackbox captures/pony_city_loop_01.bin -

# 2. Watch it live: C++ checks every frame, speed/rpm charts, fault-injection buttons
./bin/live-monitor --candump captures/pony_city_loop_01.candump

# 3. Regression tests: every captures/*.meta.json is picked up automatically
pytest -v replay/test_captures.py

# 4. Promote a good capture to a permanent fixture (committed; captures/ itself is gitignored)
cp captures/pony_city_loop_01.{candump,bin,meta.json} tests/fixtures/
```

`replay/test_captures.py` checks three things for each capture:
- The `.bin` is exactly the envelope encoding of the `.candump`.
- The C++ core parses every frame with zero rejects.
- The decoded signals respect the homologation limits: under the 90 km/h governor, and rpm consistent with the
  `6.957:1` reduction and the `1.671 m` tyre.

A plausibility failure on real data is a finding (for example, PID `0C` isn't motor speed on this ECU), not
necessarily a bug.

Formats:
- **`.candump`**: `(epoch.µs) <iface> <ID>#<hex data>`, one frame per line. Readable by `canplayer`, SavvyCAN,
  `python-can`, `cantools`. OBD requests the tool sends are logged too, so request/response timing is preserved.
- **`.bin`**: one `specs/01-binary-protocol.md` frame per CAN frame. `sensor_id = 0x0200` and the payload is
  `can_id (u32 LE, bit31 = extended) + dlc (u8) + data`. Timestamps are µs relative to the first frame, +1.
  See `specs/changes/live-can-monitor.md`.
- **`.meta.json`**: tool version, source and adapter settings, UTC start, duration, frames per CAN ID, and min/max of
  every decoded signal, plus your `--notes`.

> **Privacy.** A capture can contain the VIN (Mode 09) and location-correlated timing. `captures/` is gitignored on
> purpose. Review a file before you copy it into `tests/fixtures/`.
