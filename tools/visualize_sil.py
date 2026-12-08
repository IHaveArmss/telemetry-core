#!/usr/bin/env python3
"""Zero-dependency ISO 8855 Bird's-Eye-View (BEV) SIL Visualizer for telemetry-core.

Usage:
  ./tools/visualize_sil.py                         # Generates a BAW Pony demo, runs C++ blackbox, opens BEV UI
  ./tools/visualize_sil.py --input drive.bin       # Replays any .bin through ./bin/telemetry-blackbox & opens UI
  ./tools/visualize_sil.py --input drive.bin --calibration configs/generic_sedan.csv
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import tempfile
import webbrowser
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "replay"))

from packet_gen import (  # noqa: E402
    ALLVIEW_EXTRINSICS,
    SENSOR_FRONT_CAMERA,
    SENSOR_FRONT_LEFT_CORNER,
    SENSOR_FRONT_RADAR,
    SENSOR_FRONT_RIGHT_CORNER,
    SENSOR_ROOF_LIDAR,
    DetectionSpec,
    pack_detection_frame,
)

SENSOR_META = {
    SENSOR_FRONT_RADAR: {"name": "Front Radar", "color": "#38bdf8", "fov_deg": 40},
    SENSOR_FRONT_CAMERA: {"name": "Front Camera", "color": "#a78bfa", "fov_deg": 65},
    SENSOR_FRONT_LEFT_CORNER: {"name": "FL Corner Radar", "color": "#34d399", "fov_deg": 90},
    SENSOR_FRONT_RIGHT_CORNER: {"name": "FR Corner Radar", "color": "#fbbf24", "fov_deg": 90},
    SENSOR_ROOF_LIDAR: {"name": "Roof LiDAR", "color": "#f472b6", "fov_deg": 360},
}


def load_calibration_csv(path: Path) -> dict[int, dict]:
    sensors: dict[int, dict] = {}
    for raw in path.read_text().splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = [p.strip() for p in line.split(",")]
        if len(parts) != 7:
            continue
        sid = int(parts[0], 0)
        tx, ty, tz, roll, pitch, yaw = (float(x) for x in parts[1:])
        meta = SENSOR_META.get(sid, {"name": f"Sensor 0x{sid:04X}", "color": "#94a3b8", "fov_deg": 60})
        sensors[sid] = {
            "id": sid,
            "name": meta["name"],
            "color": meta["color"],
            "fov_deg": meta["fov_deg"],
            "tx": tx,
            "ty": ty,
            "tz": tz,
            "yaw_deg": yaw,
        }
    return sensors


def generate_demo_recording(out_bin: Path) -> None:
    """Builds a realistic 120-step (6s @ 20Hz) multi-sensor BAW Pony urban scenario."""
    stream = bytearray()
    dt = 0.05  # 20 Hz

    for step in range(120):
        t = step * dt
        ts_us = int((step + 1) * 50_000)

        # Track 1: Lead car ahead slowing down (Front Radar + Front Camera)
        lead_x_s = max(4.5, 22.0 - 2.4 * t + 0.15 * math.sin(t))
        lead_y_s = 0.25 * math.sin(t * 0.7)
        stream.extend(
            pack_detection_frame(
                DetectionSpec(ts_us, SENSOR_FRONT_RADAR, 1, lead_x_s, lead_y_s, 0.2, -2.4, 0.1, 15, 1)
            )
        )
        stream.extend(
            pack_detection_frame(
                DetectionSpec(ts_us, SENSOR_FRONT_CAMERA, 1, lead_x_s + 1.1, lead_y_s, -0.5, -2.4, 0.1, 14, 1)
            )
        )

        # Track 2: Passing vehicle in left lane (Front-Left Corner Radar, +45 deg yaw)
        # Convert desired sensor-local coordinates for +45 deg mounted radar
        pass_veh_x = 2.0 + 3.2 * t
        pass_veh_y = 3.2
        dx, dy = pass_veh_x - 2.35, pass_veh_y - 0.68
        ang = math.radians(-45.0)
        sx = dx * math.cos(ang) - dy * math.sin(ang)
        sy = dx * math.sin(ang) + dy * math.cos(ang)
        if 1.0 <= sx <= 25.0:
            stream.extend(
                pack_detection_frame(
                    DetectionSpec(ts_us, SENSOR_FRONT_LEFT_CORNER, 2, sx, sy, 0.1, 2.3, -2.3, 13, 1)
                )
            )

        # Track 3: Cyclist on right shoulder (Front-Right Corner Radar, -45 deg yaw)
        cyc_veh_x = 18.0 - 1.8 * t
        cyc_veh_y = -2.4 + 0.3 * math.sin(t * 1.5)
        dx, dy = cyc_veh_x - 2.35, cyc_veh_y - (-0.68)
        ang = math.radians(45.0)
        sx = dx * math.cos(ang) - dy * math.sin(ang)
        sy = dx * math.sin(ang) + dy * math.cos(ang)
        if 1.0 <= sx <= 25.0:
            stream.extend(
                pack_detection_frame(
                    DetectionSpec(ts_us, SENSOR_FRONT_RIGHT_CORNER, 3, sx, sy, 0.0, -1.3, -1.3, 12, 2)
                )
            )

        # Track 4: Static roadside bollard on Roof LiDAR
        pole_x = 26.0 - 4.0 * t
        if -4.0 <= pole_x <= 26.0:
            stream.extend(
                pack_detection_frame(
                    DetectionSpec(ts_us, SENSOR_ROOF_LIDAR, 4, pole_x - 1.10, -3.4, -1.0, -4.0, 0.0, 15, 3)
                )
            )

        # Inject occasional corrupted CRC bytes every 30 steps to prove deterministic rejection
        if step in (25, 60, 95):
            bad = bytearray(
                pack_detection_frame(
                    DetectionSpec(ts_us, SENSOR_FRONT_RADAR, 99, 10.0, 0.0, 0.0, 0.0, 0.0)
                )
            )
            bad[-3] ^= 0xAA
            stream.extend(bytes(bad))

    out_bin.write_bytes(bytes(stream))


def run_blackbox(bin_path: Path, calibration_path: Path) -> tuple[list[dict], dict]:
    blackbox = REPO_ROOT / "bin" / "telemetry-blackbox"
    proc = subprocess.run(
        [str(blackbox), str(bin_path), "-", "--calibration", str(calibration_path)],
        capture_output=True,
        text=True,
        check=True,
    )
    detections = [json.loads(line) for line in proc.stdout.splitlines() if line.strip()]
    stderr_lines = [l for l in proc.stderr.splitlines() if l.strip().startswith("{")]
    summary = json.loads(stderr_lines[-1]) if stderr_lines else {}
    return detections, summary


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>telemetry-core — BAW Pony ISO 8855 BEV Visualizer</title>
<style>
  :root {
    --bg: #0b1120; --panel: #111827; --border: #1f2937;
    --text: #e5e7eb; --muted: #9ca3af; --accent: #38bdf8; --ok: #34d399; --warn: #fbbf24;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: var(--bg); color: var(--text); font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, monospace; display: flex; flex-direction: column; height: 100vh; overflow: hidden; }
  header { display: flex; align-items: center; justify-content: space-between; padding: 12px 20px; background: var(--panel); border-bottom: 1px solid var(--border); }
  header h1 { font-size: 15px; font-weight: 600; letter-spacing: 0.3px; }
  header .sub { font-size: 12px; color: var(--muted); }
  .metrics { display: flex; gap: 16px; font-size: 12px; }
  .metric { background: #0f172a; border: 1px solid var(--border); padding: 5px 10px; border-radius: 6px; }
  .metric b { color: var(--accent); }
  .metric.ok b { color: var(--ok); }
  .metric.warn b { color: var(--warn); }
  main { display: grid; grid-template-columns: 1fr 290px; flex: 1; min-height: 0; }
  .canvas-wrap { position: relative; background: radial-gradient(circle at 50% 72%, #131c31 0%, #090e1a 75%); }
  canvas { width: 100%; height: 100%; display: block; }
  aside { background: var(--panel); border-left: 1px solid var(--border); padding: 14px; display: flex; flex-direction: column; gap: 14px; overflow-y: auto; font-size: 12px; }
  .card { background: #0f172a; border: 1px solid var(--border); border-radius: 8px; padding: 10px 12px; }
  .card h2 { font-size: 11px; text-transform: uppercase; letter-spacing: 0.8px; color: var(--muted); margin-bottom: 8px; }
  .sensor-row { display: flex; align-items: center; justify-content: space-between; padding: 4px 0; cursor: pointer; user-select: none; }
  .dot { width: 10px; height: 10px; border-radius: 50%; display: inline-block; margin-right: 8px; }
  .obj-row { display: flex; justify-content: space-between; padding: 4px 0; border-bottom: 1px solid #1e293b; font-variant-numeric: tabular-nums; }
  .obj-row:last-child { border-bottom: none; }
  footer { display: flex; align-items: center; gap: 12px; padding: 10px 20px; background: var(--panel); border-top: 1px solid var(--border); }
  button { background: #1e293b; color: var(--text); border: 1px solid #334155; padding: 6px 14px; border-radius: 6px; cursor: pointer; font-size: 12px; font-weight: 600; }
  button:hover { border-color: var(--accent); color: var(--accent); }
  input[type=range] { flex: 1; accent-color: var(--accent); }
  select { background: #1e293b; color: var(--text); border: 1px solid #334155; padding: 5px 8px; border-radius: 6px; font-size: 12px; }
  .time-lbl { font-size: 12px; min-width: 110px; text-align: right; color: var(--muted); font-variant-numeric: tabular-nums; }
</style>
</head>
<body>
<header>
  <div>
    <h1>telemetry-core · ISO 8855 Bird's-Eye-View SIL Replay</h1>
    <div class="sub" id="subtitle"></div>
  </div>
  <div class="metrics">
    <div class="metric ok">Emitted: <b id="m-emitted">0</b></div>
    <div class="metric warn">CRC Rejected: <b id="m-rejected">0</b></div>
    <div class="metric">p99 Latency: <b id="m-p99">0 µs</b></div>
  </div>
</header>
<main>
  <div class="canvas-wrap"><canvas id="bev"></canvas></div>
  <aside>
    <div class="card">
      <h2>Sensors (click to toggle)</h2>
      <div id="sensor-list"></div>
    </div>
    <div class="card">
      <h2>Vehicle Envelope (ISO 8855)</h2>
      <div style="color:#cbd5e1;line-height:1.6">
        Model: <b>BAW7000UL47BEV</b> (CityZEN)<br/>
        Size: 3.06 m × 1.48 m × 1.585 m<br/>
        Wheelbase: 2.05 m · Front bumper: +2.55 m<br/>
        Origin (0, 0): Rear axle center
      </div>
    </div>
    <div class="card">
      <h2>Active Detections (Frame)</h2>
      <div id="obj-list"></div>
    </div>
  </aside>
</main>
<footer>
  <button id="play-btn">Pause</button>
  <input id="scrubber" type="range" min="0" max="0" value="0" />
  <select id="speed">
    <option value="0.25">0.25×</option>
    <option value="0.5">0.5×</option>
    <option value="1" selected>1.0×</option>
    <option value="2">2.0×</option>
  </select>
  <div class="time-lbl" id="time-lbl">0 / 0</div>
</footer>

<script>
const PAYLOAD = __PAYLOAD_JSON__;
const canvas = document.getElementById('bev');
const ctx = canvas.getContext('2d');

// Group detections by timestamp_us
const framesMap = new Map();
for (const d of PAYLOAD.detections) {
  if (!framesMap.has(d.ts_us)) framesMap.set(d.ts_us, []);
  framesMap.get(d.ts_us).push(d);
}
const timestamps = Array.from(framesMap.keys()).sort((a, b) => a - b);
const enabledSensors = new Set(Object.keys(PAYLOAD.sensors).map(Number));

// Header metrics
document.getElementById('subtitle').textContent =
  `Calibration: ${PAYLOAD.calibration_name} · Source: ${PAYLOAD.input_name}`;
document.getElementById('m-emitted').textContent = PAYLOAD.summary.frames_emitted ?? PAYLOAD.detections.length;
document.getElementById('m-rejected').textContent = PAYLOAD.summary.frames_rejected_parse ?? 0;
document.getElementById('m-p99').textContent = `${(PAYLOAD.summary.p99_latency_us ?? 0).toFixed(1)} µs`;

// Build sensor toggles
const sensorList = document.getElementById('sensor-list');
for (const [idStr, s] of Object.entries(PAYLOAD.sensors)) {
  const id = Number(idStr);
  const row = document.createElement('div');
  row.className = 'sensor-row';
  row.innerHTML = `<span><span class="dot" style="background:${s.color}"></span>${s.name}</span><span style="color:#64748b">0x${id.toString(16).padStart(4,'0')}</span>`;
  row.onclick = () => {
    if (enabledSensors.has(id)) { enabledSensors.delete(id); row.style.opacity = '0.35'; }
    else { enabledSensors.add(id); row.style.opacity = '1'; }
    draw();
  };
  sensorList.appendChild(row);
}

const scrubber = document.getElementById('scrubber');
scrubber.max = Math.max(0, timestamps.length - 1);
let frameIdx = 0;
let playing = true;
let speed = 1.0;

document.getElementById('play-btn').onclick = (e) => {
  playing = !playing;
  e.target.textContent = playing ? 'Pause' : 'Play';
};
scrubber.oninput = (e) => { frameIdx = Number(e.target.value); draw(); };
document.getElementById('speed').onchange = (e) => { speed = Number(e.target.value); };

function resize() {
  const dpr = window.devicePixelRatio || 1;
  canvas.width = canvas.clientWidth * dpr;
  canvas.height = canvas.clientHeight * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  draw();
}
window.addEventListener('resize', resize);

// World (ISO 8855: +X forward/up on screen, +Y left/left on screen) -> Canvas px
function worldToCanvas(wx, wy) {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  const ppm = Math.min(w / 22, h / 32); // pixels per meter
  const cx = w * 0.5 - wy * ppm;
  const cy = h * 0.78 - wx * ppm;
  return [cx, cy, ppm];
}

function draw() {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  ctx.clearRect(0, 0, w, h);
  const [ox, oy, ppm] = worldToCanvas(0, 0);

  // Metric grid & range rings
  ctx.strokeStyle = 'rgba(148,163,184,0.12)';
  ctx.lineWidth = 1;
  for (let x = -10; x <= 35; x += 5) {
    const [, py] = worldToCanvas(x, 0);
    ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(w, py); ctx.stroke();
    ctx.fillStyle = '#475569'; ctx.font = '10px monospace';
    ctx.fillText(`${x}m`, 8, py - 3);
  }
  for (let y = -15; y <= 15; y += 5) {
    const [px] = worldToCanvas(0, y);
    ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, h); ctx.stroke();
  }
  for (const r of [5, 10, 15, 20, 25]) {
    ctx.beginPath(); ctx.arc(ox, oy, r * ppm, 0, Math.PI * 2); ctx.stroke();
  }

  // Sensor FOV cones
  for (const [idStr, s] of Object.entries(PAYLOAD.sensors)) {
    if (!enabledSensors.has(Number(idStr))) continue;
    const [sx, sy] = worldToCanvas(s.tx, s.ty);
    const radius = 14 * ppm;
    const yawCanvas = -Math.PI / 2 - (s.yaw_deg * Math.PI / 180);
    const halfFov = (s.fov_deg * Math.PI / 180) / 2;
    ctx.fillStyle = s.color + '14';
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.arc(sx, sy, radius, yawCanvas - halfFov, yawCanvas + halfFov);
    ctx.closePath();
    ctx.fill();
  }

  // BAW Pony vehicle footprint: rear overhang -0.51m, front bumper +2.55m, width 1.48m
  const [vx1, vy1] = worldToCanvas(2.55, 0.74);
  const [vx2, vy2] = worldToCanvas(-0.51, -0.74);
  ctx.fillStyle = '#1e293b';
  ctx.strokeStyle = '#38bdf8';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.roundRect(vx1, vy1, vx2 - vx1, vy2 - vy1, 6);
  ctx.fill(); ctx.stroke();

  // Rear axle ISO 8855 origin crosshair
  ctx.strokeStyle = '#ef4444'; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ox, oy - 18); ctx.stroke(); // +X
  ctx.strokeStyle = '#22c55e';
  ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ox - 18, oy); ctx.stroke(); // +Y

  // Sensor mount dots
  for (const [idStr, s] of Object.entries(PAYLOAD.sensors)) {
    if (!enabledSensors.has(Number(idStr))) continue;
    const [sx, sy] = worldToCanvas(s.tx, s.ty);
    ctx.fillStyle = s.color;
    ctx.beginPath(); ctx.arc(sx, sy, 4, 0, Math.PI * 2); ctx.fill();
  }

  // Recent trail (last 12 frames)
  const startTrail = Math.max(0, frameIdx - 12);
  for (let i = startTrail; i < frameIdx; i++) {
    const alpha = ((i - startTrail + 1) / 14) * 0.45;
    for (const d of (framesMap.get(timestamps[i]) || [])) {
      if (!enabledSensors.has(d.sensor_id)) continue;
      const [px, py] = worldToCanvas(d.x, d.y);
      const s = PAYLOAD.sensors[d.sensor_id];
      ctx.fillStyle = s ? s.color : '#fff';
      ctx.globalAlpha = alpha;
      ctx.beginPath(); ctx.arc(px, py, 2.5, 0, Math.PI * 2); ctx.fill();
    }
  }
  ctx.globalAlpha = 1.0;

  // Current frame detections + velocity arrows
  const curTs = timestamps[frameIdx] ?? 0;
  const objs = (framesMap.get(curTs) || []).filter(d => enabledSensors.has(d.sensor_id));
  const objList = document.getElementById('obj-list');
  objList.innerHTML = '';

  for (const d of objs) {
    const s = PAYLOAD.sensors[d.sensor_id] || { name: 'Unknown', color: '#f8fafc' };
    const [px, py] = worldToCanvas(d.x, d.y);
    const [vxEnd, vyEnd] = worldToCanvas(d.x + d.vx * 0.6, d.y + d.vy * 0.6);

    // Velocity vector
    ctx.strokeStyle = s.color; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(vxEnd, vyEnd); ctx.stroke();

    // Detection box
    ctx.fillStyle = s.color;
    ctx.beginPath(); ctx.arc(px, py, 6, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#f8fafc'; ctx.font = '11px monospace';
    ctx.fillText(`T${d.track_id} (${d.x.toFixed(1)}, ${d.y.toFixed(1)})`, px + 9, py + 4);

    const row = document.createElement('div');
    row.className = 'obj-row';
    row.innerHTML = `<span><span class="dot" style="background:${s.color}"></span>T${d.track_id}</span><span>x:${d.x.toFixed(1)}m y:${d.y.toFixed(1)}m</span>`;
    objList.appendChild(row);
  }

  document.getElementById('time-lbl').textContent =
    `Frame ${frameIdx + 1}/${timestamps.length} (${(curTs / 1e6).toFixed(2)}s)`;
  scrubber.value = frameIdx;
}

let lastTick = performance.now();
function loop(now) {
  if (playing && timestamps.length > 1 && now - lastTick >= 50 / speed) {
    frameIdx = (frameIdx + 1) % timestamps.length;
    lastTick = now;
    draw();
  }
  requestAnimationFrame(loop);
}

resize();
requestAnimationFrame(loop);
</script>
</body>
</html>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description="telemetry-core ISO 8855 BEV Visualizer")
    parser.add_argument("--input", type=Path, default=None, help="Input .bin recording (omit for BAW Pony demo)")
    parser.add_argument(
        "--calibration",
        type=Path,
        default=REPO_ROOT / "configs" / "allview_cityzen.csv",
        help="Vehicle calibration CSV",
    )
    parser.add_argument("--output", type=Path, default=None, help="Output HTML file path")
    parser.add_argument("--no-open", action="store_true", help="Do not launch browser automatically")
    args = parser.parse_args()

    with tempfile.TemporaryDirectory() as tmpdir:
        if args.input is None:
            bin_path = Path(tmpdir) / "baw_pony_demo.bin"
            generate_demo_recording(bin_path)
            input_name = "BAW Pony Synthetic Demo (6s @ 20Hz)"
        else:
            bin_path = args.input.resolve()
            input_name = bin_path.name

        detections, summary = run_blackbox(bin_path, args.calibration.resolve())

    sensors = load_calibration_csv(args.calibration.resolve())
    payload = {
        "input_name": input_name,
        "calibration_name": args.calibration.name,
        "sensors": sensors,
        "summary": summary,
        "detections": detections,
    }

    out_html = args.output or (REPO_ROOT / "bev_viewer.html")
    out_html.write_text(HTML_TEMPLATE.replace("__PAYLOAD_JSON__", json.dumps(payload)))
    print(f"BEV visualizer ready: {out_html}")
    print(f"Summary: {json.dumps(summary)}")

    if not args.no_open:
        webbrowser.open(out_html.resolve().as_uri())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
