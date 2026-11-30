# 01 — Binary Wire Protocol & Frame Validation

## 1. Design Goals

- **Zero heap allocations** on the ingestion hot path (`std::span<const std::byte>`).
- **Deterministic rejection** of truncated, misaligned, oversized, or checksum-corrupted frames before they reach the ring buffer.
- **Explicit little-endian** wire encoding (host-endian independent decoding via byte shifts, avoiding undefined behavior from unaligned `reinterpret_cast`).

## 2. Wire Frame Layout

Every sensor/CAN telemetry packet on the wire has the following exact byte layout:

| Offset (bytes) | Size (bytes) | Field | Type (Wire) | Description |
| :---: | :---: | :--- | :--- | :--- |
| `0` | `2` | `sync` | `uint16_t` LE | Magic sync word: `0xAA55` (bytes `0x55, 0xAA`) |
| `2` | `8` | `timestamp_us` | `uint64_t` LE | Monotonic capture timestamp in microseconds |
| `10` | `2` | `sensor_id` | `uint16_t` LE | Sensor identifier (see `specs/03-math-and-calibration.md`) |
| `12` | `2` | `payload_len` | `uint16_t` LE | Payload byte length (`1` to `kMaxPayloadBytes = 64`) |
| `14` | `N` | `payload` | `std::byte[N]` | Raw packed sensor payload (`N == payload_len`) |
| `14 + N` | `2` | `crc16` | `uint16_t` LE | CRC-16-CCITT computed over bytes `[0 .. 14 + N - 1]` |

- **Header size**: `kHeaderBytes = 14`
- **CRC trailer size**: `kCrcBytes = 2`
- **Minimum frame size**: `14 + 1 + 2 = 17` bytes
- **Maximum payload size**: `kMaxPayloadBytes = 64` bytes
- **Maximum frame size**: `14 + 64 + 2 = 80` bytes

## 3. Standard Object Detection Payload (12 Bytes)

For standard ADAS obstacle detection frames (`payload_len == 12`), the payload packs a single sensor-local detection in little-endian bit order:

| Payload Offset | Size | Field | Wire Type | Scaling / Units |
| :---: | :---: | :--- | :--- | :--- |
| `0` | `2` | `track_id` | `uint16_t` LE | Object track ID (`0..65535`) |
| `2` | `2` | `x_cm` | `int16_t` LE | Sensor-local $x_s$ in centimeters (`val * 0.01f` → meters, range `±327.67 m`) |
| `4` | `2` | `y_cm` | `int16_t` LE | Sensor-local $y_s$ in centimeters (`val * 0.01f` → meters) |
| `6` | `2` | `z_cm` | `int16_t` LE | Sensor-local $z_s$ in centimeters (`val * 0.01f` → meters) |
| `8` | `2` | `vx_cm_s` | `int16_t` LE | Relative radial/longitudinal velocity in cm/s (`val * 0.01f` → m/s) |
| `10` | `1` | `vy_dm_s` | `int8_t` | Relative lateral velocity in dm/s (`val * 0.1f` → m/s) |
| `11` | `1` | `meta_bits` | `uint8_t` | Packed bitfield: bits `[0..3]` = `object_class` (`0..15`), bits `[4..7]` = `confidence_4bit` (`0..15`, mapped to `confidence = val / 15.0f`) |

> Note: Using fixed-point `int16_t` / bitfield packing mirrors real automotive CAN/DBC signal encoding and avoids floating-point wire portability issues.

## 4. CRC-16-CCITT Specification

- **Variant**: CRC-16/CCITT-FALSE
- **Polynomial**: `0x1021`
- **Initial value**: `0xFFFF`
- **RefIn / RefOut**: `false` / `false`
- **XorOut**: `0x0000`
- **Check value**: CRC of ASCII `"123456789"` MUST equal `0x29B1` (mandatory unit test vector).
- **Coverage**: All bytes from `offset 0` (`sync` byte 0) through `offset 14 + payload_len - 1` (last payload byte).

## 5. Validation & Rejection Rules

`ParseFrame(std::span<const std::byte> buffer)` returns a `ParseResult`:

```cpp
enum class ParseError : uint8_t {
  kNone = 0,
  kTruncatedHeader,      // buffer.size() < kHeaderBytes + kCrcBytes
  kInvalidSync,          // sync != 0xAA55
  kInvalidPayloadLength, // payload_len == 0 || payload_len > kMaxPayloadBytes
  kTruncatedFrame,       // buffer.size() < kHeaderBytes + payload_len + kCrcBytes
  kCrcMismatch,          // computed_crc != wire_crc
};
```

Validation order MUST be deterministic and follow the exact sequence above:
1. Check `buffer.size() >= kHeaderBytes + kCrcBytes`; else `kTruncatedHeader`.
2. Decode `sync`; if `sync != 0xAA55`, return `kInvalidSync`.
3. Decode `payload_len`; if `payload_len == 0 || payload_len > kMaxPayloadBytes`, return `kInvalidPayloadLength`.
4. Compute `total_len = kHeaderBytes + payload_len + kCrcBytes`; if `buffer.size() < total_len`, return `kTruncatedFrame`.
5. Compute CRC-16-CCITT over `buffer.subspan(0, kHeaderBytes + payload_len)` and compare against trailing 2-byte LE `crc16`; if unequal, return `kCrcMismatch`.
6. Populate fixed-size `RawFrame` (containing `std::array<std::byte, kMaxPayloadBytes> payload`, `payload_len`, `timestamp_us`, `sensor_id`, `bytes_consumed = total_len`) and return `kNone`.

## 6. Stream Framing (`.bin` Replay Files)

A `.bin` recording file is a contiguous sequence of wire frames. The stream reader advances by `result.bytes_consumed` on success. On `kInvalidSync` or `kCrcMismatch` during stream recovery, it increments the corresponding rejection counter and advances by 1 byte to resynchronize on the next `0xAA55` sync word.
