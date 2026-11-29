
#include <Arduino.h>
#include <Arduino_HardwareServo.h>
#include <Arduino_RouterBridge.h>

#include "radar_config.hpp"

// F01~F06: 서보 제어 → 초음파 측정 → 데이터 저장 → Arduino Bridge 통신
namespace {
namespace cfg = radar_config;
using radar::Measurement;
using ClockMs = std::uint32_t;

// 스캔 상태: 대기 → 측정 → 시작 위치 복귀 → 완료
enum class Phase { parked, measuring, returning, complete };

HardwareServo servo;
Phase phase = Phase::parked;
bool servo_ok = false;      // 서보 초기화 성공 여부
bool triggered = false;     // 이전 초음파 발사 여부
std::int32_t active_id = 0; // 현재 스캔 식별 번호
int next_index = 0;         // 다음 측정 위치의 인덱스

// 시간 관리 변수 (단위: ms)
ClockMs moved_at = 0;    // 마지막 서보 이동 명령 시각
ClockMs last_ping = 0;   // 마지막 초음파 발사 시각
ClockMs first_ping = 0;  // 현재 스캔의 첫 측정 시각
ClockMs sweep_ms = 0;    // 첫 측정부터 복귀 완료까지의 시간
ClockMs period_ms = 0;   // 스캔 시작 시각 사이의 간격

// 한 사이클의 각도별 측정값을 저장하는 배열
std::array<Measurement, cfg::geometry.count()> samples{};

/**
 * 서보모터를 지정된 각도로 이동한다.
 * 레이더 기준 -75°~+75°를 서보 기준 15°~165°로 변환한다.
 * 이동 완료를 직접 감지하지 않으므로 이동 명령 시각을 기록한다.
 */
void move_servo(int angle_deg) {
  servo.write(90 + (cfg::reverse_servo ? -angle_deg : angle_deg));
  moved_at = millis();
}

/**
 * HC-SR04의 ECHO 펄스폭을 µs 단위로 측정한다.
 * TRIG를 12µs 발사하고 ECHO가 HIGH인 시간을 측정한다.
 * 제한 시간 내에 정상 신호를 받지 못하면 0을 반환한다.
 */
std::uint32_t read_echo_us() {
  if (digitalRead(cfg::echo_pin) != LOW) {
    return 0;
  }
  digitalWrite(cfg::trigger_pin, HIGH);
  delayMicroseconds(12);
  digitalWrite(cfg::trigger_pin, LOW);

  // 하드웨어 사이클 카운터를 이용해 µs 단위로 시간을 측정한다.
  const auto started = k_cycle_get_32();
  std::uint32_t edge;
  do {
    edge = k_cycle_get_32();
    if (k_cyc_to_us_floor32(edge - started) >= cfg::echo_timeout_us) {
      return 0;
    }
  } while (digitalRead(cfg::echo_pin) == LOW);

  const auto rising = edge;
  do {
    edge = k_cycle_get_32();
    if (k_cyc_to_us_floor32(edge - started) >= cfg::echo_timeout_us) {
      return 0;
    }
  } while (digitalRead(cfg::echo_pin) == HIGH);

  // ECHO 상승~하강 사이의 시간을 반환한다.
  return k_cyc_to_us_floor32(edge - rising);
}

/**
 * Arduino Bridge를 통해 Linux에서 호출하는 스캔 제어 함수.
 * 새 스캔 ID를 받으면 측정을 시작하고, 같은 ID는 현재 상태만 반환한다.
 * 이렇게 하여 통신 재시도로 인한 중복 측정을 방지한다.
 */
radar::Metadata scan_status(std::int32_t id) {
  auto status = radar::pending;
  if (!servo_ok) {
    status = radar::servo_fault;
  } else if (id <= 0 || (active_id != id &&
             (phase == Phase::measuring || phase == Phase::returning))) {
    status = radar::busy;
  } else if (active_id != id) {
    active_id = id;
    next_index = 0;
    phase = Phase::measuring;
  } else if (phase == Phase::complete) {
    status = radar::ready;
  }

  // 스캔 설정과 진행 상태를 Linux에 반환한다.
  radar::Metadata data{radar::protocol_version, status, static_cast<std::uint32_t>(id),
                       cfg::geometry.width_deg, cfg::geometry.step_deg, cfg::geometry.count()};

  // 측정 완료 시 스캔 시간과 데이터 경과 시간을 포함한다.
  if (status == radar::ready) {
    data[radar::first_tick_ms] = first_ping;
    data[radar::sweep_ms] = sweep_ms;
    data[radar::period_ms] = period_ms;
    data[radar::age_ms] = static_cast<ClockMs>(millis()) - first_ping;
  }
  return data;
}

/**
 * 완료된 측정 데이터를 Linux로 전달한다.
 * 한 번에 최대 4개 표본씩 반환하며, 스캔 ID와 인덱스를 검사한다.
 * Arduino Bridge가 정수 배열을 MessagePack으로 직렬화한다.
 */
radar::Chunk read_samples(std::int32_t id, std::int32_t first) {
  radar::Chunk result{};
  if (phase != Phase::complete || id != active_id || first < 0 || first >= cfg::geometry.count()) {
    return result;
  }

  for (int i = first; i < cfg::geometry.count() && i < first + radar::chunk_capacity; ++i) {
    const auto & sample = samples[i];
    const auto base = 1 + result[0] * radar::record_fields;

    // 각 표본의 ID·순번·각도·거리·유효성·상대 시각을 정해진 순서로 저장한다.
    result[base + radar::record_id] = sample.scan_id;
    result[base + radar::sample_index] = sample.sample_index;
    result[base + radar::angle_deg] = sample.angle_deg;
    result[base + radar::range_mm] = sample.distance_mm;
    result[base + radar::valid_flag] = sample.valid ? 1 : 0;
    result[base + radar::offset_ms] = sample.timestamp_ms - first_ping;
    ++result[0];
  }
  return result;
}

// 최초 1회 실행: GPIO·서보·Arduino Bridge를 초기화한다.
void setup() {
  pinMode(cfg::trigger_pin, OUTPUT);
  digitalWrite(cfg::trigger_pin, LOW);
  pinMode(cfg::echo_pin, INPUT);

  servo.attach(cfg::servo_pin, cfg::servo_min_us, cfg::servo_max_us);
  servo_ok = servo.attached();
  if (servo_ok) {
    move_servo(cfg::geometry.start());
  }

  Bridge.begin();

  // Linux에서 원격 호출할 스캔 상태 조회·데이터 읽기 함수를 등록한다.
  Bridge.provide_safe(radar::scan_method, scan_status);
  Bridge.provide_safe(radar::read_method, read_samples);
}

/**
 * 반복 실행되는 메인 제어 함수.
 * 서보 안정화 및 초음파 발사 간격을 확인한 뒤 각도별로 측정한다.
 * 모든 표본 측정 후 시작 위치로 복귀하면 스캔을 완료한다.
 */
void loop() {
  const ClockMs now = millis();

  // 시작 위치로 복귀할 시간이 지났으면 스캔 완료 상태로 변경한다.
  if (phase == Phase::returning && now - moved_at >= cfg::return_ms) {
    sweep_ms = now - first_ping;
    if (period_ms == 0) {
      period_ms = sweep_ms;
    }
    phase = Phase::complete;
  }

  const auto settle = next_index == 0 ? cfg::return_ms : cfg::settle_ms;

  // 측정 조건: 스캔 진행 중 + 서보 안정화 완료 + 초음파 발사 간격 충족
  if (phase == Phase::measuring && now - moved_at >= settle &&
      (!triggered || now - last_ping >= cfg::ping_interval_ms)) {

    if (next_index == 0) {
      period_ms = triggered ? now - first_ping : 0;
      first_ping = now;
    }

    // ECHO 왕복 시간을 거리(mm)로 변환하고 측정 결과를 저장한다.
    const int distance = radar::distance_mm(read_echo_us());
    samples[next_index] = {active_id, next_index, cfg::geometry.angle(next_index),
                           distance, distance != 0, now};

    last_ping = now;
    triggered = true;

    if (++next_index < cfg::geometry.count()) {
      // 다음 측정 각도로 이동한다.
      move_servo(cfg::geometry.angle(next_index));
    } else {
      // 마지막 표본 측정 후 시작 위치로 복귀한다. 복귀 중에는 측정하지 않는다.
      move_servo(cfg::geometry.start());
      phase = Phase::returning;
    }
  }
  delay(1);
}
