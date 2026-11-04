#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rf2o {

// ROS-independent so the exact input path can be tested without DDS or hardware.
struct ScanConfig {
  int beams = 1080;
  double angle_min = -3.141592653589793;
  double angle_span = 6.283185307179586;
  double max_interpolation_gap = 0.01;       // radians
  double max_interpolation_range_jump = 0.05; // metres
  bool median_filter = true;
  double median_max_range_jump = 0.03;
  double outlier_range_jump = 0.10;
  double min_valid_ratio = 0.70;
  double max_scan_age = 0.50;
  double max_scan_gap = 0.50;
  double min_scan_interval = 0.02;
  double max_future_offset = 0.10;
};

struct ScanMetadata {
  double angle_min, angle_max, angle_increment;
  double range_min, range_max, scan_time, time_increment;
  std::int64_t stamp_ns;
  std::string frame;
};

struct PreparedScan {
  std::vector<float> ranges;
  double angle_min = 0, angle_max = 0, angle_increment = 0, valid_ratio = 0;
  bool reseed = false;
};

class ScanPreprocessor {
public:
  explicit ScanPreprocessor(ScanConfig config = ScanConfig());
  bool prepare(const std::vector<float>& ranges, const ScanMetadata& metadata,
               std::int64_t now_ns, PreparedScan& output, std::string& error);
private:
  ScanConfig config_;
  std::int64_t last_stamp_ns_ = 0;
  std::string frame_;
};
} // namespace rf2o
