#pragma once
#include <cstdint>

constexpr int UNINITIALIZED = -1;

// IR order: 0 front left, 1 front right, 2 back left, 3 back right.
constexpr int EMIT_1 = UNINITIALIZED;
constexpr int EMIT_2 = UNINITIALIZED;
constexpr int EMIT_3 = UNINITIALIZED;
constexpr int EMIT_4 = UNINITIALIZED;

constexpr int RECV_1 = UNINITIALIZED;
constexpr int RECV_2 = UNINITIALIZED;
constexpr int RECV_3 = UNINITIALIZED;
constexpr int RECV_4 = UNINITIALIZED;

constexpr int AIN1 = UNINITIALIZED;
constexpr int AIN2 = UNINITIALIZED;

constexpr int BIN1 = UNINITIALIZED;
constexpr int BIN2 = UNINITIALIZED;

constexpr int STBY = UNINITIALIZED;

constexpr int ACODER_a = UNINITIALIZED;
constexpr int ACODER_b = UNINITIALIZED;

constexpr int BCODER_a = UNINITIALIZED;
constexpr int BCODER_b = UNINITIALIZED;

constexpr int B_FRONT = UNINITIALIZED;
constexpr int B_BACK = UNINITIALIZED;
constexpr int BUZZER_PIN = UNINITIALIZED;

#define GYRO_INT_1 A5

// Fill these in for the built robot. Zero leaves distance and IR uncalibrated.
constexpr double WHEEL_DIAMETER_M = 0.0;
constexpr double ENCODER_COUNTS_PER_REV = 0.0;
constexpr double IR_A = 0.0;
constexpr double IR_B = 0.0;

// true: INPUT_PULLUP, pressed reads LOW.
constexpr bool BUTTON_ACTIVE_LOW = true;

inline bool pinReady(int pin) {
  return pin >= 0;
}
