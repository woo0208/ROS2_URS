#include <Arduino.h>
#include <Arduino_HardwareServo.h>
#include <Arduino_RouterBridge.h>

#include "radar_config.hpp"

// F01~F06. MCU 메인 루프가 편도 측정과 복귀를 수행하고 Bridge에 완성 스캔을 보관한다.
namespace {
namespace cfg = radar_config;
using radar::Measurement;
using ClockMs = std::uint32_t;

enum class Phase { parked, measuring, returning, complete };
HardwareServo servo;
Phase phase = Phase::parked;
bool servo_ok = false;
bool triggered = false;
std::int32_t active_id = 0;
int next_index = 0;
ClockMs moved_at = 0;
ClockMs last_ping = 0;
ClockMs first_ping = 0;
ClockMs sweep_ms = 0;
ClockMs period_ms = 0;
std::array<Measurement, cfg::geometry.count()> samples{};

// 각도(°)를 서보 기준 0~180°로 변환한다. 라이브러리가 20 ms 주기의 펄스폭을 바꾼다.
void move_servo(int angle_deg) {
  servo.write(90 + (cfg::reverse_servo ? -angle_deg : angle_deg));
  moved_at = millis();
}

// 상승과 하강 사이의 하드웨어 사이클을 µs로 변환한다. 전체 대기에 같은 타임아웃을
// 적용하고, unsigned 차분으로 사이클 카운터의 래핑을 처리한다.
std::uint32_t read_echo_us() {
  if (digitalRead(cfg::echo_pin) != LOW) {
    return 0;
  }
  digitalWrite(cfg::trigger_pin, HIGH);
  delayMicroseconds(12);
  digitalWrite(cfg::trigger_pin, LOW);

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
  return k_cyc_to_us_floor32(edge - rising);
}

// scan_id가 새 값이면 편도 스캔을 시작한다. 같은 ID의 요청은 상태만 읽으므로
// 응답을 잃어 재시도해도 측정이 반복되지 않는다. 콜백은 메인 루프에서 실행된다.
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
  radar::Metadata data{radar::protocol_version, status, static_cast<std::uint32_t>(id),
                       cfg::geometry.width_deg, cfg::geometry.step_deg, cfg::geometry.count()};
  if (status == radar::ready) {
    data[radar::first_tick_ms] = first_ping;
    data[radar::sweep_ms] = sweep_ms;
    data[radar::period_ms] = period_ms;
    data[radar::age_ms] = static_cast<ClockMs>(millis()) - first_ping;
  }
  return data;
}

// first는 0부터 시작하는 표본 인덱스다. Arduino Bridge가 정수 배열을 MessagePack으로
// 직렬화한다. 오래된 ID나 미완료 스캔이면 count=0을 반환한다.
radar::Chunk read_samples(std::int32_t id, std::int32_t first) {
  radar::Chunk result{};
  if (phase != Phase::complete || id != active_id || first < 0 || first >= cfg::geometry.count()) {
    return result;
  }
  for (int i = first; i < cfg::geometry.count() && i < first + radar::chunk_capacity; ++i) {
    const auto & sample = samples[i];
    const auto base = 1 + result[0] * radar::record_fields;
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
  Bridge.provide_safe(radar::scan_method, scan_status);
  Bridge.provide_safe(radar::read_method, read_samples);
}

void loop() {
  const ClockMs now = millis();
  if (phase == Phase::returning && now - moved_at >= cfg::return_ms) {
    sweep_ms = now - first_ping;
    if (period_ms == 0) {
      period_ms = sweep_ms;
    }
    phase = Phase::complete;
  }
  const auto settle = next_index == 0 ? cfg::return_ms : cfg::settle_ms;
  if (phase == Phase::measuring && now - moved_at >= settle &&
      (!triggered || now - last_ping >= cfg::ping_interval_ms)) {
    if (next_index == 0) {
      period_ms = triggered ? now - first_ping : 0;
      first_ping = now;
    }
    const int distance = radar::distance_mm(read_echo_us());
    samples[next_index] = {active_id, next_index, cfg::geometry.angle(next_index),
                           distance, distance != 0, now};
    last_ping = now;
    triggered = true;
    if (++next_index < cfg::geometry.count()) {
      move_servo(cfg::geometry.angle(next_index));
    } else {
      move_servo(cfg::geometry.start());
      phase = Phase::returning;
    }
  }
  delay(1);
}
