
#include <Arduino.h>
#include <Arduino_HardwareServo.h>
#include <Arduino_RouterBridge.h>

#include "radar_config.hpp"

// STM32에서 서보모터 제어, 거리 측정, 측정 결과 저장을 담당한다.
// Linux의 ROS 2 프로그램이 Arduino Bridge를 통해 측정을 요청하면 스캔을 시작한다.
namespace {
namespace cfg = radar_config;
using radar::Measurement;
using ClockMs = std::uint32_t;

// 스캔 진행 상태: 대기 → 측정 → 시작 위치 복귀 → 완료
enum class Phase { parked, measuring, returning, complete };

HardwareServo servo;
Phase phase = Phase::parked;

bool servo_ok = false;       // 서보 초기화 성공 여부
bool triggered = false;      // 초음파 측정 이력이 있는지 확인
std::int32_t active_id = 0;  // 현재 스캔 번호 (다른 스캔과 구분)
int next_index = 0;          // 다음에 측정할 각도의 순번

// 서보 이동과 초음파 측정 시간을 관리한다. 단위: ms(밀리초)
ClockMs moved_at = 0;    // 마지막 서보 이동 명령 시각
ClockMs last_ping = 0;   // 마지막 초음파 발사 시각
ClockMs first_ping = 0;  // 이번 스캔의 첫 측정 시각
ClockMs sweep_ms = 0;    // 첫 측정부터 시작 위치 복귀 완료까지의 시간
ClockMs period_ms = 0;   // 연속된 스캔의 시작 시각 간격

// 한 번의 스캔에서 측정한 각도별 거리 정보를 저장한다.
// 현재 150°를 15° 간격으로 측정하므로 총 11개가 저장된다.
std::array<Measurement, cfg::geometry.count()> samples{};

/**
 * 서보모터를 원하는 각도로 이동시키는 함수.
 * 센서 기준 0°(정면)를 서보의 90°에 대응시킨다.
 *
 * 예: 센서 -75° → 서보 15°, 센서 +75° → 서보 165°
 * 실제 회전 완료는 알 수 없으므로 이동 명령을 내린 시각을 기록한다.
 */
void move_servo(int angle_deg) {
  servo.write(90 + (cfg::reverse_servo ? -angle_deg : angle_deg));
  moved_at = millis();
}

/**
 * 초음파가 물체에 반사되어 돌아오는 시간을 측정하는 함수.
 *
 * TRIG: 초음파 발사를 요청하는 신호
 * ECHO: 반사 신호의 왕복 시간을 나타내는 신호
 *
 * ECHO가 HIGH인 시간(µs, 마이크로초)을 반환한다.
 * 정상적으로 측정하지 못하면 0을 반환한다.
 */
std::uint32_t read_echo_us() {
  // ECHO가 이미 HIGH라면 정상적인 측정을 시작할 수 없으므로 실패 처리
  if (digitalRead(cfg::echo_pin) != LOW) {
    return 0;
  }

  // TRIG에 12µs 신호를 보내 초음파 측정을 시작한다.
  digitalWrite(cfg::trigger_pin, HIGH);
  delayMicroseconds(12);
  digitalWrite(cfg::trigger_pin, LOW);

  // 짧은 초음파 왕복 시간을 정확히 측정하기 위해 하드웨어 시간을 사용한다.
  const auto started = k_cycle_get_32();
  std::uint32_t edge;

  // ECHO가 LOW에서 HIGH로 바뀔 때까지 기다린다.
  do {
    edge = k_cycle_get_32();
    if (k_cyc_to_us_floor32(edge - started) >= cfg::echo_timeout_us) {
      return 0;  // 제한 시간 안에 신호가 오지 않으면 측정 실패
    }
  } while (digitalRead(cfg::echo_pin) == LOW);

  const auto rising = edge;

  // ECHO가 HIGH에서 LOW로 바뀔 때까지 기다린다.
  do {
    edge = k_cycle_get_32();
    if (k_cyc_to_us_floor32(edge - started) >= cfg::echo_timeout_us) {
      return 0;  // 반사 신호가 끝나지 않아도 측정 실패
    }
  } while (digitalRead(cfg::echo_pin) == HIGH);

  // ECHO가 HIGH였던 시간을 µs 단위로 반환한다.
  return k_cyc_to_us_floor32(edge - rising);
}

/**
 * Linux에서 측정을 요청하거나 진행 상태를 확인할 때 호출하는 함수.
 *
 * 새로운 scan_id(스캔 번호)를 받으면 측정을 시작한다.
 * 같은 번호로 다시 요청하면 새로 측정하지 않고 현재 상태만 알려준다.
 * 이를 통해 통신 오류로 요청을 재전송해도 중복 측정을 방지한다.
 */
radar::Metadata scan_status(std::int32_t id) {
  auto status = radar::pending;

  if (!servo_ok) {
    status = radar::servo_fault;  // 서보 초기화 실패
  } else if (id <= 0 || (active_id != id &&
             (phase == Phase::measuring || phase == Phase::returning))) {
    status = radar::busy;         // 잘못된 요청 또는 다른 스캔 진행 중
  } else if (active_id != id) {
    active_id = id;
    next_index = 0;
    phase = Phase::measuring;     // 새로운 스캔 시작
  } else if (phase == Phase::complete) {
    status = radar::ready;        // 측정 결과를 읽을 수 있는 상태
  }

  // 스캔 번호, 각도 범위, 간격, 표본 수 등 기본 정보를 반환한다.
  radar::Metadata data{radar::protocol_version, status, static_cast<std::uint32_t>(id),
                       cfg::geometry.width_deg, cfg::geometry.step_deg, cfg::geometry.count()};

  // 측정이 끝났으면 소요 시간과 측정 시각 정보도 반환한다.
  if (status == radar::ready) {
    data[radar::first_tick_ms] = first_ping;
    data[radar::sweep_ms] = sweep_ms;
    data[radar::period_ms] = period_ms;
    data[radar::age_ms] = static_cast<ClockMs>(millis()) - first_ping;
  }
  return data;
}

/**
 * Linux에서 완료된 측정 결과를 가져갈 때 호출하는 함수.
 *
 * 한 번에 최대 4개씩 데이터를 반환한다. (Arduino Bridge의 응답 크기 제한(256바이트)을 고려)
 * 예: 11개 표본 → 4개 + 4개 + 3개
 *
 * Arduino Bridge가 정수 배열을 MessagePack 형식으로 변환해 전달한다.
 */
radar::Chunk read_samples(std::int32_t id, std::int32_t first) {
  radar::Chunk result{};

  // 스캔이 완료되지 않았거나 번호·인덱스가 잘못되면 빈 결과를 반환한다.
  if (phase != Phase::complete || id != active_id || first < 0 || first >= cfg::geometry.count()) {
    return result;
  }

  for (int i = first; i < cfg::geometry.count() && i < first + radar::chunk_capacity; ++i) {
    const auto & sample = samples[i];
    const auto base = 1 + result[0] * radar::record_fields;

    // 각 표본의 스캔 번호, 순번, 각도, 거리, 유효성, 측정 시각을 저장한다.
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

}  // namespace

// 프로그램 시작 시 한 번 실행하며 센서, 서보모터, Arduino Bridge를 준비한다.
void setup() {
  pinMode(cfg::trigger_pin, OUTPUT);
  digitalWrite(cfg::trigger_pin, LOW);
  pinMode(cfg::echo_pin, INPUT);

  servo.attach(cfg::servo_pin, cfg::servo_min_us, cfg::servo_max_us);
  servo_ok = servo.attached();

  if (servo_ok) {
    move_servo(cfg::geometry.start());  // 서보를 첫 측정 각도로 이동
  }

  Bridge.begin();

  // Linux에서 사용할 측정 요청 함수와 결과 조회 함수를 등록한다.
  // RPC(원격 함수 호출): Linux에서 MCU의 함수를 호출하는 방식
  Bridge.provide_safe(radar::scan_method, scan_status);
  Bridge.provide_safe(radar::read_method, read_samples);
}

/**
 * 스캔을 실제로 진행하는 메인 함수. 계속 반복 실행된다.
 *
 * ① 서보를 측정 각도로 이동
 * ② 모터가 안정화될 때까지 대기
 * ③ 초음파 거리 측정 및 결과 저장
 * ④ 다음 각도로 이동하여 반복
 * ⑤ 11개 측정 후 시작 위치로 복귀
 *
 * 긴 대기 함수를 반복 사용하지 않고 millis()로 경과 시간을 확인한다.
 */
void loop() {
  const ClockMs now = millis();

  // 시작 위치로 복귀할 시간이 지나면 스캔 완료 처리
  if (phase == Phase::returning && now - moved_at >= cfg::return_ms) {
    sweep_ms = now - first_ping;
    if (period_ms == 0) {
      period_ms = sweep_ms;
    }
    phase = Phase::complete;
  }

  // 첫 측정은 충분한 복귀 대기 시간, 이후에는 일반 안정화 시간을 사용
  const auto settle = next_index == 0 ? cfg::return_ms : cfg::settle_ms;

  // 모터 이동 시간과 초음파 최소 발사 간격을 모두 만족하면 측정 시작
  if (phase == Phase::measuring && now - moved_at >= settle &&
      (!triggered || now - last_ping >= cfg::ping_interval_ms)) {

    if (next_index == 0) {
      period_ms = triggered ? now - first_ping : 0;
      first_ping = now;
    }

    // 초음파 왕복 시간 → 거리(mm) 변환 후 각도별 측정 결과 저장
    const int distance = radar::distance_mm(read_echo_us());
    samples[next_index] = {active_id, next_index, cfg::geometry.angle(next_index),
                           distance, distance != 0, now};

    last_ping = now;
    triggered = true;

    if (++next_index < cfg::geometry.count()) {
      move_servo(cfg::geometry.angle(next_index));  // 다음 각도로 이동
    } else {
      move_servo(cfg::geometry.start());            // 모든 각도 측정 후 복귀
      phase = Phase::returning;
    }
  }

  delay(1);
}
