#include "obstacle_analysis.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <utility>

namespace radar {
namespace {

bool positive(double value) { return std::isfinite(value) && value > 0.0; }

// 대응 각도 오차는 0.0001 rad 이내이면서 각 격자 간격의 1/4 이하여야 한다.
double bearing_tolerance(double current_step, double previous_step) {
  double tolerance = 0.0001;
  for (double step : {current_step, previous_step}) {
    if (step > 0.0) {
      tolerance = std::min(tolerance, step / 4.0);
    }
  }
  return tolerance;
}

}  // namespace

const char * label(Risk risk) {
  switch (risk) {
    case Risk::safe: return "SAFE";
    case Risk::warning: return "WARNING";
    case Risk::danger: return "DANGER";
    case Risk::unknown: return "UNKNOWN";
  }
  return "UNKNOWN";
}

const char * label(Approach approach) {
  switch (approach) {
    case Approach::steady: return "NOT_APPROACHING";
    case Approach::approaching: return "APPROACHING";
    case Approach::unknown: return "UNKNOWN";
  }
  return "UNKNOWN";
}

ObstacleAnalysis::ObstacleAnalysis(MonitorSettings settings) : settings_(settings) {
  if (!positive(settings.danger_m) || !positive(settings.warning_m) ||
      settings.danger_m >= settings.warning_m ||
      !std::isfinite(settings.hysteresis_m) || settings.hysteresis_m < 0.0 ||
      settings.hysteresis_m >= settings.warning_m - settings.danger_m ||
      !positive(settings.approach_delta_m) || !positive(settings.approach_rate_mps) ||
      settings.approach_confirmations < 2 || !positive(settings.max_pair_interval_s)) {
    throw std::invalid_argument("invalid obstacle_monitor thresholds, hysteresis or confirmation settings");
  }
}

// 위험도가 높아지는 경계는 포함한다. 해제는 해당 경계에 히스테리시스를 더한 뒤 판단한다.
Risk ObstacleAnalysis::classify(float distance_m) const {
  // LaserScan 거리는 float32이므로 경계도 같은 정밀도로 비교한다.
  const auto danger = static_cast<float>(settings_.danger_m +
      (risk_ == Risk::danger ? settings_.hysteresis_m : 0.0));
  const auto warning = static_cast<float>(settings_.warning_m +
      (risk_ == Risk::danger || risk_ == Risk::warning ? settings_.hysteresis_m : 0.0));
  if (distance_m <= danger) {
    return Risk::danger;
  }
  return distance_m <= warning ? Risk::warning : Risk::safe;
}

// 매 방향에서 직전 스캔의 표본을 찾고, 각 표본 시각으로 계산한 간격(s)과 감소량(m)을 본다.
// 같은 방향에서 연속 확인한 경우만 경고한다. 강한 증거는 가장 빠른 확인 감소량을 기록한다.
void ObstacleAnalysis::detect_approach(const Cycle & previous, Cycle & current,
                                       Assessment & result) const {
  if (previous.stamp_ns <= 0 || current.stamp_ns <= previous.stamp_ns) {
    return;
  }
  const double scan_elapsed_s = (current.stamp_ns - previous.stamp_ns) * 1e-9;
  const double tolerance = bearing_tolerance(current.step_rad, previous.step_rad);
  auto before = previous.points.begin();
  bool compared = false;
  bool pending = false;
  for (auto & point : current.points) {
    while (before != previous.points.end() && before->angle_rad < point.angle_rad - tolerance) {
      ++before;
    }
    if (before == previous.points.end() || before->angle_rad > point.angle_rad + tolerance) {
      continue;
    }
    const double elapsed_s = scan_elapsed_s + point.offset_s - before->offset_s;
    if (!positive(elapsed_s) || elapsed_s > settings_.max_pair_interval_s) {
      continue;
    }
    compared = true;
    const double reduction_m = static_cast<double>(before->distance_m) - point.distance_m;
    if (reduction_m < settings_.approach_delta_m ||
        reduction_m / elapsed_s < settings_.approach_rate_mps) {
      continue;
    }
    const auto required = settings_.approach_confirmations;
    point.reductions = before->reductions < required ? before->reductions + 1 : required;
    if (point.reductions < required) {
      pending = true;
      continue;
    }
    if (!result.change || reduction_m / elapsed_s >
        result.change->reduction_m / result.change->elapsed_s) {
      result.change = RangeChange{reduction_m, elapsed_s, point.angle_rad};
    }
  }
  if (result.change) {
    result.approach = Approach::approaching;
  } else if (compared && !pending) {
    result.approach = Approach::steady;
  }
}

Assessment ObstacleAnalysis::analyze(const ScanView & scan) {
  if (scan.frame != frame_ || (!history_.empty() && scan.stamp_ns < history_.back().stamp_ns)) {
    reset();
    frame_ = scan.frame;
  }
  Cycle current{scan.stamp_ns, std::abs(scan.angle_increment_rad), {}};
  Assessment result;
  if (std::isfinite(scan.range_min_m) && std::isfinite(scan.range_max_m) &&
      scan.range_min_m >= 0.0f && scan.range_min_m <= scan.range_max_m &&
      std::isfinite(scan.angle_min_rad) && std::isfinite(scan.angle_increment_rad) &&
      (scan.ranges_m.size() <= 1 || current.step_rad > 0.0)) {
    const double time_increment = std::isfinite(scan.time_increment_s) && scan.time_increment_s >= 0.0
        ? scan.time_increment_s : std::numeric_limits<double>::quiet_NaN();
    for (std::size_t index = 0; index < scan.ranges_m.size(); ++index) {
      const float distance = scan.ranges_m[index];
      const double angle = scan.angle_min_rad + index * scan.angle_increment_rad;
      if (!std::isfinite(distance) || distance < scan.range_min_m || distance > scan.range_max_m ||
          !std::isfinite(angle)) {
        continue;
      }
      current.points.push_back({distance, angle, index * time_increment});
      if (!result.nearest || distance < result.nearest->distance_m) {
        result.nearest = current.points.back();
      }
    }
  }
  if (scan.angle_increment_rad < 0.0) {
    std::reverse(current.points.begin(), current.points.end());
  }
  result.valid_count = current.points.size();
  result.risk = result.nearest ? classify(result.nearest->distance_m) : Risk::unknown;
  risk_ = result.risk;
  if (!history_.empty()) {
    detect_approach(history_.back(), current, result);
  }
  if (history_.size() == history_limit) {
    history_.pop_front();
  }
  history_.push_back(std::move(current));
  return result;
}

void ObstacleAnalysis::reset() {
  history_.clear();
  risk_ = Risk::unknown;
  frame_.clear();
}

// 빈 필드로 미측정과 0 m를 구분하고, 순번과 첫 표본 시각(ns)을 함께 남긴다.
void write_assessment_csv(std::ostream & out, std::uint64_t sequence, std::int64_t stamp_ns,
                          const Assessment & result) {
  out << std::fixed << std::setprecision(6) << sequence << ',' << stamp_ns << ','
      << result.valid_count << ',';
  if (result.nearest) {
    out << result.nearest->distance_m;
  }
  out << ',' << label(result.risk) << ',' << label(result.approach) << ',';
  if (result.change) {
    out << result.change->reduction_m << ',' << result.change->elapsed_s << ',' << result.change->angle_rad;
  } else {
    out << ",,";
  }
  out << '\n';
}

}  // namespace radar
