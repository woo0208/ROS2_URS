
#include "scan_data.hpp"

#include <algorithm>
#include <limits>

namespace radar {

// F07: MCU에서 받은 스캔 정보를 확인하고 저장한다.
// 스캔 번호, 각도 범위, 표본 수, 측정 시간이 올바른지 검사한다.
Scan::Scan(const Metadata & metadata, std::int32_t requested_id)
    : id(requested_id),
      geometry{static_cast<int>(metadata[width_deg]), static_cast<int>(metadata[step_deg])},
      first_ms(metadata[first_tick_ms]), sweep_duration_ms(metadata[sweep_ms]),
      scan_period_ms(metadata[period_ms]), scan_age_ms(metadata[age_ms]) {

  // MCU와 Linux의 데이터 형식이 다르거나, 스캔이 완료되지 않았다면 오류 처리한다.
  // 예상한 스캔 ID·각도·표본 수·시간 정보가 맞는지도 함께 확인한다.
  if (metadata[version] != protocol_version || metadata[status] != ready ||
      id <= 0 || metadata[scan_id] != static_cast<std::uint32_t>(id) ||
      metadata[width_deg] > 180 || metadata[step_deg] > 180 || !geometry.valid() ||
      metadata[count] != static_cast<std::uint32_t>(geometry.count()) ||
      sweep_duration_ms == 0 || scan_period_ms == 0 || scan_age_ms < sweep_duration_ms) {
    throw std::runtime_error("invalid scan metadata");
  }

  // 현재 스캔의 표본 수만큼 저장 공간을 미리 확보한다.
  samples.reserve(geometry.count());
}

/**
 * F08: MCU에서 받은 측정값을 순서대로 하나의 스캔에 추가한다.
 *
 * 측정값은 한 번에 최대 4개씩 전달된다. (Arduino Bridge의 응답 크기 제한(256바이트)을 고려)
 * 11개 표본이라면 4개 → 4개 → 3개 순서로 받는다.
 *
 * 스캔 ID, 각도, 거리, 측정 순서를 검사하고
 * 묶음 전체가 정상이면 저장한다.
 */
void Scan::append(const Chunk & chunk) {
  const int next = next_index();
  const int expected = std::min(chunk_capacity, geometry.count() - next);

  // 측정 결과가 사라졌거나 MCU가 재시작한 경우
  if (chunk[0] == 0) {
    throw SnapshotExpired("scan snapshot expired or MCU restarted");
  }

  // 요청한 개수와 실제 받은 표본 수가 다르면 오류 처리한다.
  if (expected == 0 || chunk[0] != expected) {
    throw std::runtime_error("invalid record count");
  }

  // 받은 표본을 임시로 저장하고, 모든 검사를 통과하면 실제 배열에 추가한다.
  std::array<Measurement, chunk_capacity> pending_samples{};

  for (int i = 0; i < expected; ++i) {
    const auto * record = &chunk[1 + i * record_fields];
    const auto offset = static_cast<std::uint32_t>(record[offset_ms]);
    const auto index = next + i;

    // 이전 표본보다 측정 시각이 늦어야 하므로 시간 순서를 확인한다.
    const auto previous_offset = i > 0
        ? pending_samples[i - 1].timestamp_ms - first_ms
        : (next > 0 ? samples.back().timestamp_ms - first_ms : 0);

    const bool valid = record[valid_flag] == 1;
    const auto range = record[range_mm];

    // 다른 스캔의 데이터, 잘못된 측정 순서·각도·거리·시간을 거부한다.
    // 연속 측정 사이의 간격도 60ms를 초과해야 한다.
    if (record[record_id] != id || record[sample_index] != index ||
        record[angle_deg] != geometry.angle(index) || record[valid_flag] < 0 ||
        record[valid_flag] > 1 || (valid ? (range < min_range_mm || range > max_range_mm) : range != 0) ||
        record[offset_ms] < 0 || offset >= sweep_duration_ms ||
        (index == 0 ? offset != 0 : (offset <= previous_offset || offset - previous_offset <= 60))) {
      throw std::runtime_error("invalid or out-of-order measurement");
    }

    // 검사를 통과한 측정값을 임시 배열에 저장한다.
    pending_samples[i] = {id, index, record[angle_deg], range, valid, first_ms + offset};
  }

  // 묶음의 모든 표본이 정상일 때만 최종 스캔에 추가한다.
  samples.insert(samples.end(), pending_samples.begin(), pending_samples.begin() + expected);
}

// 지금까지 저장한 표본 수를 반환한다.
int Scan::next_index() const { return static_cast<int>(samples.size()); }

// 설정된 표본 수만큼 모두 수신했는지 확인한다.
bool Scan::complete() const { return next_index() == geometry.count(); }

/**
 * ROS 2 LaserScan에 사용할 표본 간 평균 시간 간격을 계산한다.
 * 첫 번째와 마지막 측정 시각의 차이를 측정 구간 수로 나눈다.
 * 단위는 초(s)이다.
 */
float Scan::time_increment() const {
  if (!complete()) {
    throw std::logic_error("scan is incomplete");
  }

  const auto elapsed = samples.back().timestamp_ms - first_ms;
  return (elapsed / 1000.0f) / (geometry.count() - 1);
}

/**
 * 측정 거리를 mm에서 m로 변환하여 ROS 2에 전달할 배열을 만든다.
 * 측정 실패 위치는 NaN으로 표시해 각도별 표본 순서를 유지한다.
 */
std::vector<float> Scan::ranges_m() const {
  if (!complete()) {
    throw std::logic_error("scan is incomplete");
  }

  std::vector<float> result;
  result.reserve(samples.size());

  for (const auto & sample : samples) {
    result.push_back(sample.valid ? sample.distance_mm / 1000.0f
                                  : std::numeric_limits<float>::quiet_NaN());
  }

  return result;
}

}  // namespace radar
