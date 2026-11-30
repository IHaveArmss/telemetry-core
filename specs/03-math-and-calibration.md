# 03 — 3D Coordinate Math, Calibration & Output Interface

## 1. Coordinate System Convention (ISO 8855)

All output detections in `VehicleDetectedObject` MUST be expressed in the **ISO 8855** vehicle coordinate frame:

- **Origin**: Center of the rear axle projected onto the ground plane (or vehicle reference datum at ground height $z = 0$).
- **`+X`**: Forward (direction of travel).
- **`+Y`**: Left (from driver's perspective).
- **`+Z`**: Up (vertical, perpendicular to ground plane).
- **Handedness**: Right-handed coordinate system.
- **Rotations (Euler ZYX intrinsic / XYZ extrinsic)**:
  - `yaw` ($\psi$): rotation about `+Z` (counter-clockwise looking from above = turning left).
  - `pitch` ($\theta$): rotation about `+Y` (nose down is positive).
  - `roll` ($\phi$): rotation about `+X` (right side down is positive).

## 2. Linear Algebra Primitives (`src/math_3d.hpp`)

- **`Vec3`**: `struct Vec3 { float x{0.0f}; float y{0.0f}; float z{0.0f}; };`
- **`Mat4`**: Row-major `std::array<float, 16>` representing a $4 \times 4$ homogeneous transformation matrix:

$$
T_{\text{veh} \leftarrow \text{sens}} =
\begin{bmatrix}
R_{00} & R_{01} & R_{02} & t_x \\
R_{10} & R_{11} & R_{12} & t_y \\
R_{20} & R_{21} & R_{22} & t_z \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

- **Required operations**:
  - `Mat4::Identity()`
  - `Mat4::FromEulerZYX(float roll_rad, float pitch_rad, float yaw_rad, Vec3 translation_m)` where $R = R_z(\psi) R_y(\theta) R_x(\phi)$.
  - `TransformPoint(const Mat4& m, const Vec3& p)` → applies $R p + t$.
  - `TransformVector(const Mat4& m, const Vec3& v)` → applies $R v$ (rotation only, used for velocity vectors so mounting translation does not corrupt velocity).

## 3. Allview CityZEN / BAW Pony (UTAC 2027) Extrinsic Calibration Table

Reference vehicle envelope: compact electric micro-car (~3.16 m length, ~1.49 m width, ~1.58 m height, ~2.05 m wheelbase).

Default sensor mounting extrinsics (`src/calibration.hpp`) from sensor frame to ISO 8855 vehicle frame:

| `SensorId` (uint16_t) | Name | $t_x$ (m) | $t_y$ (m) | $t_z$ (m) | Roll (deg) | Pitch (deg) | Yaw (deg) |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `0x0100` | `kFrontRadar` | `+2.55` | `0.00` | `+0.48` | `0.0` | `0.0` | `0.0` |
| `0x0101` | `kFrontCamera` | `+1.45` | `0.00` | `+1.32` | `0.0` | `+3.0` | `0.0` |
| `0x0102` | `kFrontLeftCornerRadar` | `+2.35` | `+0.68` | `+0.50` | `0.0` | `0.0` | `+45.0` |
| `0x0103` | `kFrontRightCornerRadar` | `+2.35` | `-0.68` | `+0.50` | `0.0` | `0.0` | `-45.0` |
| `0x0104` | `kRoofLidar` | `+1.10` | `0.00` | `+1.62` | `0.0` | `0.0` | `0.0` |

- Any `sensor_id` not present in the `CalibrationRegistry` MUST NOT crash; `FrameRouter` increments `frames_unknown_sensor` and skips emission deterministically.
- `CalibrationRegistry` MUST allow registering/overriding custom sensor extrinsics in unit tests.

## 4. Output Struct & Hardware-Decoupled `IFrameSink`

```cpp
struct VehicleDetectedObject {
  uint64_t timestamp_us{0};
  uint16_t sensor_id{0};
  uint16_t track_id{0};
  Vec3 position_m{};       // ISO 8855 vehicle frame (m)
  Vec3 velocity_m_s{};     // ISO 8855 vehicle frame (m/s)
  float confidence{0.0f};  // [0.0, 1.0]
  uint8_t object_class{0}; // 0..15
  uint64_t processing_latency_ns{0}; // Ingestion-to-emit latency
};

class IFrameSink {
 public:
  virtual ~IFrameSink() = default;
  virtual void OnObjectDetected(const VehicleDetectedObject& obj) = 0;
};
```

- **Production sink**: `JsonlFrameSink` writes one compact JSON line per `VehicleDetectedObject` to a provided `std::ostream&` (used by `main.cpp` for SIL replay verification).
- **Test sink**: `MockFrameSink` using GoogleMock `MOCK_METHOD(void, OnObjectDetected, (const VehicleDetectedObject&), (override))`.
