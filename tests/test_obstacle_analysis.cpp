#include "obstacle_analysis.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>

// 센서나 ROS 설치 없이 위험도, 방향 일치, 스캔 순서와 CSV 형식을 검사한다.
namespace {
using namespace radar;
constexpr auto nan = std::numeric_limits<float>::quiet_NaN();
constexpr auto inf = std::numeric_limits<float>::infinity();

void check(bool condition, const char * message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

Assessment assess(ObstacleAnalysis & analysis, int seconds, std::vector<float> ranges,
                  double first = 0.0, double step = 0.25, double interval = 0.085,
                  const std::string & frame = "radar_link") {
  return analysis.analyze({frame, seconds * 1000000000LL, first, step, interval, 0.02f, 2.0f, ranges});
}

void check_risk() {
  ObstacleAnalysis analysis;
  check(assess(analysis, 1, {2.0f}).risk == Risk::safe, "maximum is a valid SAFE reading");
  check(assess(analysis, 2, {1.0f}).risk == Risk::warning, "1.0 m is WARNING");
  check(assess(analysis, 3, {1.04f}).risk == Risk::warning, "WARNING hysteresis");
  check(assess(analysis, 4, {1.05f}).risk == Risk::warning, "WARNING inclusive recovery boundary");
  check(assess(analysis, 5, {1.051f}).risk == Risk::safe, "WARNING recovery");
  check(assess(analysis, 6, {0.5f}).risk == Risk::danger, "0.5 m is DANGER");
  check(assess(analysis, 7, {0.55f}).risk == Risk::danger, "DANGER inclusive recovery boundary");
  check(assess(analysis, 8, {0.551f}).risk == Risk::warning, "DANGER recovery to WARNING");
  const auto invalid = assess(analysis, 9, {nan, inf, -inf, -0.1f, 0.019f, 2.01f});
  check(invalid.risk == Risk::unknown && invalid.approach == Approach::unknown &&
        invalid.valid_count == 0 && !invalid.nearest && analysis.history().back().points.empty(),
        "all invalid readings must be unknown and excluded from visualization");
  const auto partial = assess(analysis, 10, {nan, 0.02f, inf, 0.8f, 0.01f, 2.0f});
  check(partial.valid_count == 3 && partial.risk == Risk::danger &&
        partial.nearest->distance_m == 0.02f && partial.nearest->angle_rad == 0.25,
        "inclusive sensor range and nearest valid bearing");
  check(assess(analysis, 11, {}).risk == Risk::unknown, "empty scan");
  check(assess(analysis, 12, {0.1f}, inf).risk == Risk::unknown, "invalid angle geometry");

  MonitorSettings settings;
  settings.danger_m = 0.7;
  settings.warning_m = 1.5;
  ObstacleAnalysis configured(settings);
  check(assess(configured, 1, {0.7f}).risk == Risk::danger, "configured float32 boundary");
  settings.warning_m = settings.danger_m;
  try {
    ObstacleAnalysis invalid_settings(settings);
    throw std::runtime_error("invalid thresholds accepted");
  } catch (const std::invalid_argument &) {
  }
}

void check_approach() {
  ObstacleAnalysis analysis;
  check(assess(analysis, 1, {1.5f}).approach == Approach::unknown, "first scan has no pair");
  check(assess(analysis, 2, {1.35f}).approach == Approach::unknown, "one reduction cannot alert");
  const auto closing = assess(analysis, 3, {1.2f});
  check(closing.approach == Approach::approaching && closing.change &&
        std::abs(closing.change->reduction_m - 0.15) < 1e-6 && closing.change->elapsed_s == 1.0,
        "two same-bearing reductions alert with evidence");
  check(assess(analysis, 4, {1.199f}).approach == Approach::steady, "small variation recovers");
  check(assess(analysis, 5, {1.05f}).approach == Approach::unknown &&
        assess(analysis, 6, {1.20f}).approach == Approach::steady &&
        assess(analysis, 7, {1.05f}).approach == Approach::unknown,
        "isolated noise drops cannot accumulate");
  check(assess(analysis, 10, {0.96f}).approach == Approach::steady, "reduction rate uses seconds");
  check(assess(analysis, 15, {0.65f}).approach == Approach::unknown, "long time gap is unknown");
  check(assess(analysis, 15, {0.40f}).approach == Approach::unknown, "duplicate timestamp is unknown");
  check(assess(analysis, 16, {0.30f}, 0.0, 0.25, 0.085, "other").approach == Approach::unknown &&
        analysis.history().size() == 1, "frame change clears comparisons and historical markers");

  analysis.reset();
  assess(analysis, 1, {1.4f, nan});
  check(assess(analysis, 2, {nan, 0.9f}).approach == Approach::unknown &&
        assess(analysis, 3, {0.5f, nan}).approach == Approach::unknown,
        "moving minimum across angles is not an approach");
  analysis.reset();
  assess(analysis, 1, {1.50f, 1.60f});
  assess(analysis, 2, {1.35f, 1.60f});
  check(assess(analysis, 3, {1.35f, 1.40f}).approach == Approach::unknown,
        "streaks cannot be transferred across bearings");

  analysis.reset();
  assess(analysis, 1, {nan, 1.5f});
  assess(analysis, 2, {1.3f}, 0.25);
  const auto shifted = assess(analysis, 3, {nan, 1.1f}, 0.50, -0.25);
  check(shifted.approach == Approach::approaching && shifted.change->angle_rad == 0.25 &&
        std::abs(shifted.change->elapsed_s - 1.085) < 1e-9,
        "matching shifted and reversed grids uses sample offsets");
  check(assess(analysis, 4, {1.0f}, 0.25, 0.25, nan).approach == Approach::unknown,
        "malformed sample timing is unknown");
  check(assess(analysis, 3, {1.0f}, 0.25).approach == Approach::unknown &&
        analysis.history().size() == 1, "clock rollback clears previous observations");
}

void check_history_and_csv() {
  ObstacleAnalysis analysis;
  for (int sequence = 1; sequence <= 11; ++sequence) {
    assess(analysis, sequence, {1.0f + sequence * 0.01f, nan});
  }
  check(analysis.history().size() == 10 && analysis.history().front().stamp_ns == 2000000000LL &&
        analysis.history().back().stamp_ns == 11000000000LL &&
        analysis.history().back().points.size() == 1, "history holds only the latest ten cycles");

  const auto invalid = assess(analysis, 12, {nan});
  assess(analysis, 13, {1.4f});
  assess(analysis, 14, {1.3f});
  const auto closing = assess(analysis, 15, {1.125f});
  std::ostringstream csv;
  csv << assessment_csv_header;
  write_assessment_csv(csv, 12, 12000000000LL, invalid);
  write_assessment_csv(csv, 15, 15000000000LL, closing);
  check(csv.str() == "sequence,stamp_ns,valid_count,min_distance_m,risk,approach,reduction_m,"
        "pair_interval_s,angle_rad\n12,12000000000,0,,UNKNOWN,UNKNOWN,,,\n"
        "15,15000000000,1,1.125000,SAFE,APPROACHING,0.175000,1.000000,0.000000\n",
        "CSV columns, measured timestamp, evidence and empty fields");
}
}  // namespace

int main() {
  try {
    check_risk();
    check_approach();
    check_history_and_csv();
    std::cout << "risk, approach, history and assessment CSV passed\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
