
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

// MCU와 Linux가 동일한 데이터 구조와 통신 규칙을 사용하도록 정의한 공통 파일이다.
// 스캔 각도 계산, 거리 변환, Arduino Bridge 통신 형식을 관리한다.
namespace radar {

// HC-SR04의 사용 거리 범위를 20~2000mm로 제한한다.
// 측정 안정성을 고려해 최대 거리를 2m로 설정했다.
constexpr int min_range_mm = 20;
constexpr int max_range_mm = 2000;

// 스캔 범위는 최대 180°, 최소 간격은 1°로 설정한다.
// 따라서 최대 표본 수는 181개이다.
constexpr int max_samples = 181;
constexpr int max_scan_id = 0x7fffffff;

/**
 * 스캔 범위와 측정 각도를 계산하는 구조체이다.
 * 범위와 간격을 설정값으로 분리해 120°·150°·180° 실험에 재사용한다.
 */
struct Geometry {
  int width_deg;  // 전체 스캔 범위(°)
  int step_deg;   // 측정 각도 간격(°)

  // 설정값이 허용된 범위인지 검사한다.
  constexpr bool valid() const {
    return width_deg >= 2 && width_deg <= 180 && width_deg % 2 == 0 &&
           step_deg >= 1 && step_deg <= width_deg;
  }

  // 정면 0°를 기준으로 스캔 시작 각도를 계산한다.
  constexpr int start() const { return -width_deg / 2; }

  // 양 끝의 측정 위치를 포함하여 표본 수를 계산한다.
  constexpr int count() const { return valid() ? width_deg / step_deg + 1 : 0; }

  // 표본 인덱스를 실제 측정 각도로 변환한다.
  constexpr int angle(int index) const { return start() + index * step_deg; }
};

// 최초 개발 기준: 120° 범위, 10° 간격, 13개 표본
constexpr Geometry default_geometry{120, 10};

/**
 * HC-SR04의 ECHO 펄스폭(µs)을 거리(mm)로 변환한다.
 *
 * 거리 = 왕복 시간 × 음속 ÷ 2
 * 음속 343m/s를 기준으로 계산하며, 정수 연산으로 처리한다.
 *
 * 정수 연산을 선택한 이유:
 * MCU에서 불필요한 부동소수점 연산을 피하고 계산 결과를 일정하게 유지하기 위해서다.
 *
 * 허용 범위를 벗어나거나 측정에 실패한 경우 0을 반환한다.
 */
constexpr int distance_mm(std::uint32_t echo_us) {
  // 곱셈 과정에서 정수 오버플로를 방지하기 위해 64비트로 변환한다.
  const auto scaled = static_cast<std::uint64_t>(echo_us) * 343;

  // 유효 거리 검사 후 가장 가까운 mm 단위로 반올림한다.
  return scaled >= min_range_mm * 2000u && scaled <= max_range_mm * 2000u
             ? static_cast<int>((scaled + 1000) / 2000)
             : 0;
}

// 한 측정 위치에서 생성되는 데이터 구조이다.
// scan_id와 sample_index를 포함해 서로 다른 스캔이나 측정 순서가 섞이지 않도록 한다.
struct Measurement {
  std::int32_t scan_id;        // 스캔 식별 번호
  int sample_index;           // 스캔 내부 측정 순번
  int angle_deg;              // 측정 각도(°)
  int distance_mm;            // 측정 거리(mm)
  bool valid;                 // 측정 성공 여부
  std::uint32_t timestamp_ms; // MCU 기준 측정 시각(ms)
};

// Arduino Bridge를 통해 Linux에서 호출할 RPC 함수 이름이다.
// MCU와 Linux가 동일한 이름을 사용해야 원격 함수 호출이 가능하다.
constexpr const char *scan_method = "urs_radar_scan";
constexpr const char *read_method = "urs_radar_read";

// Linux에서 Arduino Router와 통신할 때 사용하는 Unix 소켓 경로
constexpr const char *socket_path = "/var/run/arduino-router.sock";

// 통신 데이터 형식의 버전이다. 향후 구조 변경 시 호환성 확인에 사용한다.
constexpr std::uint32_t protocol_version = 1;

// 스캔 진행 상태를 숫자로 구분하여 Linux에 전달한다.
enum ScanStatus : std::uint32_t {
  pending,      // 측정 대기 또는 진행 중
  ready,        // 측정 완료
  busy,         // 다른 스캔 진행 중 또는 요청 불가
  servo_fault   // 서보 초기화 실패
};

// MCU가 Linux에 반환하는 스캔 상태·설정·시간 정보의 필드 순서이다.
// 양측이 동일한 순서를 사용하도록 명시적으로 정의한다.
enum MetadataField : std::size_t {
  version, status, scan_id, width_deg, step_deg, count, first_tick_ms,
  sweep_ms, period_ms, age_ms, metadata_fields
};

// 스캔 메타데이터를 고정 크기 정수 배열로 표현한다.
// MessagePack을 통한 전송과 필드별 접근을 단순화하기 위해 선택했다.
using Metadata = std::array<std::uint32_t, metadata_fields>;

// 측정 데이터는 한 번에 최대 4개씩 전달한다.
// Arduino Bridge 응답 크기 제한(256바이트)을 고려한 설계값이다.
constexpr int chunk_capacity = 4;

// 각 측정 레코드에 포함되는 6개 필드의 순서를 정의한다.
enum RecordField : std::size_t {
  record_id, sample_index, angle_deg, range_mm, valid_flag, offset_ms, record_fields
};

// 첫 번째 요소는 레코드 개수이고, 나머지는 최대 4개의 측정 데이터이다.
// 고정 배열을 사용해 MCU와 Linux 간 데이터 크기와 구조를 일정하게 유지한다.
using Chunk = std::array<std::int32_t, 1 + chunk_capacity * record_fields>;

}  // namespace radar
