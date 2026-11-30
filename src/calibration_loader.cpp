#include "src/calibration_loader.hpp"

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>

namespace telemetry {

namespace {

std::string Trim(const std::string& s) {
  const auto start = s.find_first_not_of(" \t\r\n");
  if (start == std::string::npos) {
    return "";
  }
  const auto end = s.find_last_not_of(" \t\r\n");
  return s.substr(start, end - start + 1);
}

bool ParseLine(const std::string& line, uint16_t& sensor_id, Mat4& mat) {
  std::stringstream ss(line);
  std::string fields[7];
  for (int i = 0; i < 7; ++i) {
    if (!std::getline(ss, fields[i], ',')) {
      return false;
    }
    fields[i] = Trim(fields[i]);
    if (fields[i].empty()) {
      return false;
    }
  }
  std::string extra;
  if (std::getline(ss, extra, ',')) {
    return false;
  }

  try {
    std::size_t idx = 0;
    const unsigned long id_val = std::stoul(fields[0], &idx, 0);
    if (idx != fields[0].size() || id_val > 0xFFFFul) {
      return false;
    }
    auto parse_float = [](const std::string& tok, float& out) -> bool {
      std::size_t pos = 0;
      out = std::stof(tok, &pos);
      return pos == tok.size();
    };
    float vals[6]{};
    for (int i = 0; i < 6; ++i) {
      if (!parse_float(fields[i + 1], vals[i])) {
        return false;
      }
    }
    sensor_id = static_cast<uint16_t>(id_val);
    mat = Mat4::FromEulerZYX(DegToRad(vals[3]), DegToRad(vals[4]), DegToRad(vals[5]),
                             Vec3{vals[0], vals[1], vals[2]});
    return true;
  } catch (...) {
    return false;
  }
}

}  // namespace

std::optional<CalibrationRegistry> LoadCalibrationFromStream(std::istream& in) {
  CalibrationRegistry reg;
  std::string line;
  std::size_t loaded = 0;
  while (std::getline(in, line)) {
    const std::string trimmed = Trim(line);
    if (trimmed.empty() || trimmed[0] == '#') {
      continue;
    }
    uint16_t sensor_id = 0;
    Mat4 mat = Mat4::Identity();
    if (!ParseLine(trimmed, sensor_id, mat) || !reg.Register(sensor_id, mat)) {
      return std::nullopt;
    }
    ++loaded;
  }
  if (loaded == 0) {
    return std::nullopt;
  }
  return reg;
}

std::optional<CalibrationRegistry> LoadCalibrationFromFile(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    return std::nullopt;
  }
  return LoadCalibrationFromStream(in);
}

}  // namespace telemetry
