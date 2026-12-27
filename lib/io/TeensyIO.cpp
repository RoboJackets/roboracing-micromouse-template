#include "TeensyIO.h"

#include <Arduino.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

constexpr double kPi = 3.14159265358979323846;

double clampUnit(double value) {
  return std::clamp(value, -1.0, 1.0);
}

double countsToMeters(long counts) {
  if (ENCODER_COUNTS_PER_REV <= 0.0 || WHEEL_DIAMETER_M <= 0.0) {
    return 0.0;
  }
  return (static_cast<double>(counts) / ENCODER_COUNTS_PER_REV) * kPi *
         WHEEL_DIAMETER_M;
}

double sensorMeters(const IRSensor &sensor) {
  if (!pinReady(sensor.EMIT) || !pinReady(sensor.RECV) || sensor.a == 0.0 ||
      sensor.b == 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  return sensor.metersFrom(sensor.readPost());
}

}  // namespace

void TeensyIO::setMotorPwm(double left, double right) {
  left = clampUnit(left);
  right = clampUnit(right);

  if (left == 0.0 && right == 0.0) {
    mLeft.brake();
    mRight.brake();
  } else {
    mLeft.drive(static_cast<int>(left * 255));
    mRight.drive(static_cast<int>(right * 255));
  }
}

void TeensyIO::poll() {
  for (size_t i = 0; i < sensors.size(); ++i) {
    sampledIr[i] = sensorMeters(sensors[i]);
  }

  gyro.update();
  sampledYaw = gyro.ypr[0];
}

namespace {

bool pinPressed(int pin) {
  if (!pinReady(pin)) {
    return false;
  }
  const int level = digitalRead(pin);
  return BUTTON_ACTIVE_LOW ? level == LOW : level == HIGH;
}

}  // namespace

bool TeensyIO::buttonPressed() {
  return pinPressed(B_FRONT) || pinPressed(B_BACK);
}

void TeensyIO::cue(int pattern) {
  if (!pinReady(BUZZER_PIN) || pattern <= 0) {
    return;
  }
  const int frequency = 880 + pattern * 220;
  tone(BUZZER_PIN, frequency, 60 + pattern * 20);
}

double TeensyIO::now() {
  const uint32_t m = micros();
  microsAccum += static_cast<uint32_t>(m - lastMicros);
  lastMicros = m;
  return microsAccum * 1e-6;
}

double TeensyIO::leftMeters() const {
  if (!leftEncoder) {
    return 0.0;
  }
  return countsToMeters(leftEncoder->read());
}

double TeensyIO::rightMeters() const {
  if (!rightEncoder) {
    return 0.0;
  }
  return countsToMeters(rightEncoder->read());
}

void TeensyIO::init() {
  lastMicros = micros();

  gyro.initializeGyro();

  for (IRSensor &sensor : sensors) {
    sensor.begin();
  }

  mLeft.begin();
  mRight.begin();

  if (pinReady(ACODER_a) && pinReady(ACODER_b)) {
    leftEncoder = std::make_unique<Encoder>(ACODER_a, ACODER_b);
  }
  if (pinReady(BCODER_a) && pinReady(BCODER_b)) {
    rightEncoder = std::make_unique<Encoder>(BCODER_a, BCODER_b);
  }

  const int buttonMode = BUTTON_ACTIVE_LOW ? INPUT_PULLUP : INPUT_PULLDOWN;
  if (pinReady(B_FRONT)) {
    pinMode(B_FRONT, buttonMode);
  }
  if (pinReady(B_BACK)) {
    pinMode(B_BACK, buttonMode);
  }
  if (pinReady(BUZZER_PIN)) {
    pinMode(BUZZER_PIN, OUTPUT);
  }

  sampledIr.fill(std::numeric_limits<double>::infinity());
}
