"""Synthetic CAN/ADAS binary sensor recording generator matching specs/01-binary-protocol.md."""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import Tuple

SYNC_WORD = 0xAA55

SENSOR_FRONT_RADAR = 0x0100
SENSOR_FRONT_CAMERA = 0x0101
SENSOR_FRONT_LEFT_CORNER = 0x0102
SENSOR_FRONT_RIGHT_CORNER = 0x0103
SENSOR_ROOF_LIDAR = 0x0104

# Allview CityZEN / BAW Pony mounting offsets: (tx, ty, tz, roll_deg, pitch_deg, yaw_deg)
ALLVIEW_EXTRINSICS = {
    SENSOR_FRONT_RADAR: (2.55, 0.00, 0.48, 0.0, 0.0, 0.0),
    SENSOR_FRONT_CAMERA: (1.45, 0.00, 1.32, 0.0, 3.0, 0.0),
    SENSOR_FRONT_LEFT_CORNER: (2.35, 0.68, 0.50, 0.0, 0.0, 45.0),
    SENSOR_FRONT_RIGHT_CORNER: (2.35, -0.68, 0.50, 0.0, 0.0, -45.0),
    SENSOR_ROOF_LIDAR: (1.10, 0.00, 1.62, 0.0, 0.0, 0.0),
}


def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, check('123456789') == 0x29B1."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class DetectionSpec:
    timestamp_us: int
    sensor_id: int
    track_id: int
    x_m: float
    y_m: float
    z_m: float
    vx_m_s: float
    vy_m_s: float
    confidence_4bit: int = 15
    object_class: int = 1


def pack_detection_frame(det: DetectionSpec) -> bytes:
    x_cm = int(round(det.x_m * 100.0))
    y_cm = int(round(det.y_m * 100.0))
    z_cm = int(round(det.z_m * 100.0))
    vx_cm_s = int(round(det.vx_m_s * 100.0))
    vy_dm_s = int(round(det.vy_m_s * 10.0))
    meta_bits = ((det.confidence_4bit & 0x0F) << 4) | (det.object_class & 0x0F)

    payload = struct.pack(
        "<HhhhhbB",
        det.track_id,
        x_cm,
        y_cm,
        z_cm,
        vx_cm_s,
        vy_dm_s,
        meta_bits,
    )
    header = struct.pack(
        "<HQHH",
        SYNC_WORD,
        det.timestamp_us,
        det.sensor_id,
        len(payload),
    )
    body = header + payload
    crc = crc16_ccitt(body)
    return body + struct.pack("<H", crc)


def reference_transform_iso8855(
    sensor_id: int,
    x_m: float,
    y_m: float,
    z_m: float,
    vx_m_s: float,
    vy_m_s: float,
) -> Tuple[float, float, float, float, float]:
    """Python reference 4x4 extrinsic transform matching specs/03-math-and-calibration.md."""
    tx, ty, tz, roll_d, pitch_d, yaw_d = ALLVIEW_EXTRINSICS[sensor_id]
    r, p, y = map(math.radians, (roll_d, pitch_d, yaw_d))
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)

    r00, r01, r02 = cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr
    r10, r11, r12 = sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr
    r20, r21, r22 = -sp, cp * sr, cp * cr

    # Quantize to wire precision for exact comparison
    qx = round(x_m * 100.0) * 0.01
    qy = round(y_m * 100.0) * 0.01
    qz = round(z_m * 100.0) * 0.01
    qvx = round(vx_m_s * 100.0) * 0.01
    qvy = round(vy_m_s * 10.0) * 0.1

    veh_x = r00 * qx + r01 * qy + r02 * qz + tx
    veh_y = r10 * qx + r11 * qy + r12 * qz + ty
    veh_z = r20 * qx + r21 * qy + r22 * qz + tz

    veh_vx = r00 * qvx + r01 * qvy
    veh_vy = r10 * qvx + r11 * qvy
    return veh_x, veh_y, veh_z, veh_vx, veh_vy
