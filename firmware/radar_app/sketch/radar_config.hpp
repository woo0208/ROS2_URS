#pragma once

#include "radar_protocol.hpp"

// UNO Q 핀맵과 현장 보정 항목이다. 핀 매핑과 배선은 README.md를 참고한다.
namespace radar_config {
constexpr int trigger_pin = 7;  // D7 / PB2
constexpr int echo_pin = 8;     // D8 / PB4
constexpr int servo_pin = 9;    // D9 / PB8 / PWM
constexpr radar::Geometry geometry{150, 15};  // 총 범위와 측정 간격 (°), 정면 0° 포함
constexpr unsigned settle_ms = 65;   // 한 스텝 이동 후 정착 시간
constexpr unsigned return_ms = 450;  // 시작 위치까지 복귀하고 정착하는 시간
constexpr unsigned ping_interval_ms = 85;  // TRIG 사이 최소 간격
constexpr unsigned echo_timeout_us = 15000; // ECHO 상승·하강을 기다리는 전체 시간

constexpr int servo_min_us = 1000;    // 보정할 펄스폭 하한과 상한 (µs)
constexpr int servo_max_us = 2000;
constexpr bool reverse_servo = false; // 증가 각도가 위에서 볼 때 반시계 방향이 되도록 보정

static_assert(geometry.valid(), "Use an even width in [2, 180] and a step in [1, width].");
static_assert(ping_interval_ms > 60, "Ultrasonic triggers need more than 60 ms spacing.");
static_assert(servo_min_us < servo_max_us, "Servo pulse limits must be ordered.");
}  // namespace radar_config
