#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

// ROS와 독립적으로 거리 위험도, 방향별 접근, 최근 관측을 계산한다.
namespace radar {

enum class Risk { unknown, safe, warning, danger };
enum class Approach { unknown, steady, approaching };
const char * label(Risk risk);
const char * label(Approach approach);

struct MonitorSettings {
  double danger_m = 0.5;
  double warning_m = 1.0;
  double hysteresis_m = 0.05;  // 위험도가 내려갈 때 경계에 더하는 거리(m)
  double approach_delta_m = 0.05;
  double approach_rate_mps = 0.05;
  std::int64_t approach_confirmations = 2;
  double max_pair_interval_s = 4.0;
};

struct ScanView {
  const std::string & frame;
  std::int64_t stamp_ns;
  double angle_min_rad;
  double angle_increment_rad;
  double time_increment_s;
  float range_min_m;
  float range_max_m;
  const std::vector<float> & ranges_m;
};

struct Observation {
  float distance_m;
  double angle_rad;
  double offset_s;  // 스캔 첫 표본부터 해당 방향의 측정까지 걸린 시간(s)
  std::int64_t reductions = 0;
};

struct Cycle {
  std::int64_t stamp_ns;
  double step_rad;
  std::vector<Observation> points;  // 유효한 표본만 각도 오름차순으로 저장
};

struct RangeChange {
  double reduction_m;
  double elapsed_s;
  double angle_rad;
};

struct Assessment {
  std::size_t valid_count = 0;
  Risk risk = Risk::unknown;
  Approach approach = Approach::unknown;
  std::optional<Observation> nearest;
  std::optional<RangeChange> change;
};

class ObstacleAnalysis {
public:
  static constexpr std::size_t history_limit = 10;
  explicit ObstacleAnalysis(MonitorSettings settings = {});
  Assessment analyze(const ScanView & scan);
  const std::deque<Cycle> & history() const { return history_; }
  void reset();

private:
  Risk classify(float distance_m) const;
  void detect_approach(const Cycle & previous, Cycle & current, Assessment & result) const;

  MonitorSettings settings_;
  std::string frame_;
  Risk risk_ = Risk::unknown;
  std::deque<Cycle> history_;
};

inline constexpr char assessment_csv_header[] =
    "sequence,stamp_ns,valid_count,min_distance_m,risk,approach,reduction_m,pair_interval_s,angle_rad\n";
void write_assessment_csv(std::ostream & out, std::uint64_t sequence, std::int64_t stamp_ns,
                          const Assessment & result);

}  // namespace radar
