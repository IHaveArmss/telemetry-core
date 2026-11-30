#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "src/calibration_loader.hpp"
#include "src/frame_sink.hpp"
#include "src/router.hpp"

namespace {

double ComputeP99Us(std::vector<uint64_t> latencies_ns) {
  if (latencies_ns.empty()) {
    return 0.0;
  }
  std::sort(latencies_ns.begin(), latencies_ns.end());
  const std::size_t idx =
      std::min(latencies_ns.size() - 1,
               static_cast<std::size_t>(static_cast<double>(latencies_ns.size()) * 0.99));
  return static_cast<double>(latencies_ns[idx]) / 1000.0;
}

void PrintUsage() {
  std::cerr << "Usage: telemetry_router --input <file.bin> [--output <file.jsonl | ->]"
               " [--calibration <file.csv>]\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string input_path;
  std::string output_path = "-";
  std::string calibration_path;

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--input" && i + 1 < argc) {
      input_path = argv[++i];
    } else if (arg == "--output" && i + 1 < argc) {
      output_path = argv[++i];
    } else if (arg == "--calibration" && i + 1 < argc) {
      calibration_path = argv[++i];
    } else {
      PrintUsage();
      return 2;
    }
  }

  if (input_path.empty()) {
    PrintUsage();
    return 2;
  }

  telemetry::CalibrationRegistry calibration =
      telemetry::CalibrationRegistry::AllviewCityZenDefaults();
  if (!calibration_path.empty()) {
    const auto loaded = telemetry::LoadCalibrationFromFile(calibration_path);
    if (!loaded.has_value()) {
      std::cerr << "Error: invalid or unreadable calibration file: " << calibration_path << "\n";
      return 1;
    }
    calibration = *loaded;
  }

  std::ifstream in(input_path, std::ios::binary | std::ios::ate);
  if (!in) {
    std::cerr << "Error: cannot open input file: " << input_path << "\n";
    return 1;
  }
  const std::streamsize size = in.tellg();
  in.seekg(0, std::ios::beg);

  std::vector<std::byte> raw_bytes(static_cast<std::size_t>(size > 0 ? size : 0));
  if (size > 0 && !in.read(reinterpret_cast<char*>(raw_bytes.data()), size)) {
    std::cerr << "Error: failed to read input file: " << input_path << "\n";
    return 1;
  }

  std::ofstream out_file;
  std::array<char, 65536> io_buf{};
  std::ostream* out_stream = &std::cout;
  if (output_path != "-") {
    out_file.rdbuf()->pubsetbuf(io_buf.data(), static_cast<std::streamsize>(io_buf.size()));
    out_file.open(output_path, std::ios::out | std::ios::trunc);
    if (!out_file) {
      std::cerr << "Error: cannot open output file: " << output_path << "\n";
      return 1;
    }
    out_stream = &out_file;
  }

  telemetry::JsonlFrameSink sink(*out_stream, /*record_latencies=*/true);
  telemetry::FrameRouter router(sink, calibration);
  router.IngestStreamBlocking(raw_bytes);
  router.StopAndDrain();
  out_stream->flush();

  const auto stats = router.Stats();
  const double p99_us = ComputeP99Us(sink.LatenciesNs());
  std::cerr << "{\"frames_parsed\":" << stats.frames_parsed
            << ",\"frames_rejected_parse\":" << stats.frames_rejected_parse
            << ",\"frames_dropped_full\":" << stats.frames_dropped_full
            << ",\"frames_unknown_sensor\":" << stats.frames_unknown_sensor
            << ",\"frames_emitted\":" << stats.frames_emitted
            << ",\"p99_latency_us\":" << p99_us << "}\n";
  return 0;
}
