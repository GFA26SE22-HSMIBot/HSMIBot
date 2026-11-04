#include "rf2o_laser_odometry/ScanPreprocessor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace rf2o {
namespace {
constexpr double TAU = 6.283185307179586;
bool positive(double value) { return std::isfinite(value) && value > 0; }
}

ScanPreprocessor::ScanPreprocessor(ScanConfig config) : config_(std::move(config)) {
  if (config_.beams < 64 || config_.beams > 4096 || !std::isfinite(config_.angle_min) ||
      std::abs(config_.angle_min) > TAU || !positive(config_.angle_span) || config_.angle_span > TAU ||
      !positive(config_.max_interpolation_gap) || !positive(config_.max_interpolation_range_jump) ||
      !positive(config_.median_max_range_jump) || !positive(config_.outlier_range_jump) ||
      !positive(config_.min_valid_ratio) || config_.min_valid_ratio > 1 ||
      !positive(config_.max_scan_age) || !positive(config_.max_scan_gap) ||
      !positive(config_.min_scan_interval) || config_.min_scan_interval >= config_.max_scan_gap ||
      !std::isfinite(config_.max_future_offset) || config_.max_future_offset < 0)
    throw std::invalid_argument("Invalid RF2O scan preprocessing parameters");
}

bool ScanPreprocessor::prepare(const std::vector<float>& ranges, const ScanMetadata& m,
    std::int64_t now_ns, PreparedScan& out, std::string& error) {
  out = PreparedScan();
  auto reject = [&error](const char* reason) { error = reason; return false; };
  if (ranges.size() < 2 || ranges.size() > 20000 || m.frame.empty() ||
      !std::isfinite(m.angle_min) || !std::isfinite(m.angle_max) || !std::isfinite(m.angle_increment) ||
      std::abs(m.angle_min) > 4 * TAU || std::abs(m.angle_max) > 4 * TAU ||
      m.angle_increment == 0 || !std::isfinite(m.range_min) || m.range_min < 0 ||
      !positive(m.range_max) || m.range_max <= m.range_min ||
      !std::isfinite(m.scan_time) || m.scan_time < 0 || !std::isfinite(m.time_increment) || m.time_increment < 0)
    return reject("INVALID_SCAN_METADATA");
  const double step = std::abs(m.angle_increment);
  const double last_angle = m.angle_min + (ranges.size() - 1) * m.angle_increment;
  if (std::abs(last_angle - m.angle_max) > std::max(1e-5, step * 0.1) ||
      step * (ranges.size() - 1) > TAU + 1e-4)
    return reject("INCONSISTENT_SCAN_GEOMETRY");
  if (m.stamp_ns <= 0 || now_ns <= 0 || m.stamp_ns <= last_stamp_ns_)
    return reject("NON_MONOTONIC_SCAN_TIME");
  if (last_stamp_ns_ > 0 && static_cast<double>(m.stamp_ns-last_stamp_ns_) * 1e-9 < config_.min_scan_interval)
    return reject("SCAN_INTERVAL_TOO_SHORT");
  const double age = static_cast<double>(now_ns - m.stamp_ns) * 1e-9;
  if (age > config_.max_scan_age || age < -config_.max_future_offset)
    return reject("STALE_OR_FUTURE_SCAN");
  if (!frame_.empty() && frame_ != m.frame) return reject("SCAN_FRAME_CHANGED");

  std::vector<float> clean(ranges.size(), 0.f);
  for (std::size_t i = 0; i < ranges.size(); ++i)
    if (std::isfinite(ranges[i]) && ranges[i] > 0 && ranges[i] >= m.range_min && ranges[i] <= m.range_max)
      clean[i] = ranges[i];
  const auto raw = clean;
  for (std::size_t i = 1; i + 1 < raw.size(); ++i) {
    const float left = raw[i - 1], center = raw[i], right = raw[i + 1];
    if (left <= 0 || center <= 0 || right <= 0) continue;
    // Remove isolated FAR spikes only. A thin foreground obstacle is never deleted.
    if (std::abs(left - right) <= config_.median_max_range_jump &&
        center - std::max(left, right) > config_.outlier_range_jump) clean[i] = 0;
    else if (config_.median_filter && std::max({left, center, right}) - std::min({left, center, right}) <= config_.median_max_range_jump)
      clean[i] = std::max(std::min(left, center), std::min(std::max(left, center), right));
  }

  out.angle_min = config_.angle_min;
  // A full revolution is half-open: 1080 distinct directions, no duplicated endpoint.
  out.angle_increment = config_.angle_span / (std::abs(config_.angle_span - TAU) < 1e-6 ? config_.beams : config_.beams - 1);
  out.angle_max = out.angle_min + (config_.beams - 1) * out.angle_increment;
  out.ranges.assign(config_.beams, 0.f);
  const double middle = (m.angle_min + last_angle) * 0.5;
  for (int i = 0; i < config_.beams; ++i) {
    const double target = out.angle_min + i * out.angle_increment;
    const double angle = target + TAU * std::round((middle - target) / TAU);
    const double index = (angle - m.angle_min) / m.angle_increment;
    if (index < -1e-5 || index > static_cast<double>(clean.size() - 1) + 1e-5) continue;
    const auto nearest = static_cast<std::size_t>(std::llround(std::max(0.0, std::min(index, static_cast<double>(clean.size() - 1)))));
    if (std::abs(index - nearest) < 1e-4) out.ranges[i] = clean[nearest];
    else if (index >= 0 && index < static_cast<double>(clean.size() - 1) && step <= config_.max_interpolation_gap) {
      const auto lo = static_cast<std::size_t>(std::floor(index));
      const float a = clean[lo], b = clean[lo + 1];
      if (a > 0 && b > 0) {
        // Do not blend a foreground edge into its background.
        out.ranges[i] = std::abs(a - b) <= config_.max_interpolation_range_jump
          ? static_cast<float>(a + (index - lo) * (b - a)) : clean[nearest];
      }
    }
  }
  // A single close obstacle can fall between output directions when downsampling.
  // Retain its actual return in the nearest angular bin (<= half a bin), without
  // filling invalid gaps or blending it with the background.
  for (std::size_t i=1; i+1<clean.size(); ++i) {
    if (clean[i] <= 0 || clean[i-1] <= 0 || clean[i+1] <= 0 ||
        std::min(clean[i-1], clean[i+1])-clean[i] <= config_.outlier_range_jump) continue;
    const double angle = m.angle_min+i*m.angle_increment;
    const double target_middle = (out.angle_min+out.angle_max)*0.5;
    const double wrapped = angle+TAU*std::round((target_middle-angle)/TAU);
    const auto bin = static_cast<int>(std::llround((wrapped-out.angle_min)/out.angle_increment));
    if (bin >= 0 && bin < config_.beams && out.ranges[bin] > clean[i]) out.ranges[bin] = clean[i];
  }
  const auto valid = std::count_if(out.ranges.begin(), out.ranges.end(), [](float r) { return r > 0; });
  out.valid_ratio = static_cast<double>(valid) / config_.beams;
  if (out.valid_ratio < config_.min_valid_ratio) return reject("INSUFFICIENT_VALID_SCAN_COVERAGE");
  out.reseed = last_stamp_ns_ > 0 && static_cast<double>(m.stamp_ns - last_stamp_ns_) * 1e-9 > config_.max_scan_gap;
  last_stamp_ns_ = m.stamp_ns;
  frame_ = m.frame;
  error.clear();
  return true;
}
} // namespace rf2o
