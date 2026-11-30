#pragma once

#include <istream>
#include <optional>
#include <string>

#include "src/calibration.hpp"

namespace telemetry {

// Parses a CSV calibration stream:
//   sensor_id(hex or dec), tx_m, ty_m, tz_m, roll_deg, pitch_deg, yaw_deg
// Ignores blank lines and '#' comment lines. Returns std::nullopt on malformed rows.
[[nodiscard]] std::optional<CalibrationRegistry> LoadCalibrationFromStream(std::istream& in);

// Loads a CalibrationRegistry from a file path. Returns std::nullopt if unreadable or invalid.
[[nodiscard]] std::optional<CalibrationRegistry> LoadCalibrationFromFile(const std::string& path);

}  // namespace telemetry
