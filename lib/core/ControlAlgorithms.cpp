#include "ControlAlgorithms.h"

#include <cmath>

namespace {

constexpr double kStopped = 1e-9;

double frictionSign(double velocity, double acceleration) {
  if (std::abs(velocity) > kStopped) {
    return std::copysign(1.0, velocity);
  }
  if (std::abs(acceleration) > kStopped) {
    return std::copysign(1.0, acceleration);
  }
  return 0;
}

}  // namespace

TrapezoidalProfile::TrapezoidalProfile(double maxVelocity, double maxAcceleration)
    : maxVelocity(maxVelocity), maxAcceleration(maxAcceleration) {}

void TrapezoidalProfile::start(double startPosition, double goalPosition) {
  this->startPosition = startPosition;
  this->goalPosition = goalPosition;
  elapsed = 0;
  plan();
}

void TrapezoidalProfile::plan() {
  const double distance = goalPosition - startPosition;
  const double absDistance = std::abs(distance);

  if (absDistance == 0 || maxVelocity <= 0 || maxAcceleration <= 0) {
    direction = 0;
    peakVelocity = 0;
    accelTime = 0;
    cruiseTime = 0;
    return;
  }

  direction = distance > 0 ? 1.0 : -1.0;

  // Distance to reach maxVelocity and come back to rest.
  const double stopDistance = (maxVelocity * maxVelocity) / maxAcceleration;
  if (absDistance <= stopDistance) {
    peakVelocity = std::sqrt(maxAcceleration * absDistance);
    accelTime = peakVelocity / maxAcceleration;
    cruiseTime = 0;
  } else {
    peakVelocity = maxVelocity;
    accelTime = maxVelocity / maxAcceleration;
    cruiseTime = (absDistance - stopDistance) / maxVelocity;
  }
}

double TrapezoidalProfile::totalTime() const {
  return 2.0 * accelTime + cruiseTime;
}

bool TrapezoidalProfile::isFinished() const {
  return elapsed >= totalTime();
}

Setpoint TrapezoidalProfile::calculate(double dt) {
  if (dt > 0 && !isFinished()) {
    elapsed += dt;
  }

  if (isFinished()) {
    elapsed = totalTime();
    return Setpoint{goalPosition, 0, 0};
  }

  const double accelDistance = (peakVelocity * peakVelocity) / (2.0 * maxAcceleration);
  const double cruiseDistance = peakVelocity * cruiseTime;

  if (elapsed < accelTime) {
    const double t = elapsed;
    return Setpoint{
        startPosition + direction * 0.5 * maxAcceleration * t * t,
        direction * maxAcceleration * t,
        direction * maxAcceleration,
    };
  }

  if (elapsed < accelTime + cruiseTime) {
    const double tCruise = elapsed - accelTime;
    return Setpoint{
        startPosition + direction * (accelDistance + peakVelocity * tCruise),
        direction * peakVelocity,
        0,
    };
  }

  const double tDecel = elapsed - accelTime - cruiseTime;
  return Setpoint{
      startPosition + direction * (accelDistance + cruiseDistance +
                                    peakVelocity * tDecel -
                                    0.5 * maxAcceleration * tDecel * tDecel),
      direction * (peakVelocity - maxAcceleration * tDecel),
      -direction * maxAcceleration,
  };
}

PIDController::PIDController(double kp, double ki, double kd)
    : kp(kp), ki(ki), kd(kd) {}

double PIDController::calculate(double error, double dt) {
  if (!(dt > 0)) {
    return 0;
  }

  const double derivative =
      firstSample ? 0.0 : (error - previousError) / dt;
  const double nextIntegral = integral + error * dt;
  double output = kp * error + ki * nextIntegral + kd * derivative;

  const bool pushingHigh = output > outputMax && error > 0;
  const bool pushingLow = output < outputMin && error < 0;
  if (limitOutput && (pushingHigh || pushingLow)) {
    output = kp * error + ki * integral + kd * derivative;
  } else {
    integral = nextIntegral;
  }

  if (limitOutput) {
    if (output > outputMax) {
      output = outputMax;
    } else if (output < outputMin) {
      output = outputMin;
    }
  }

  previousError = error;
  firstSample = false;
  return output;
}

void PIDController::reset() {
  integral = 0;
  previousError = 0;
  firstSample = true;
}

void PIDController::setOutputLimits(double min, double max) {
  outputMin = min;
  outputMax = max;
  limitOutput = true;
}

MotorFeedforward::MotorFeedforward(double kS, double kV, double kA)
    : kS(kS), kV(kV), kA(kA) {}

double MotorFeedforward::calculate(double velocity, double acceleration) const {
  return kS * frictionSign(velocity, acceleration) + kV * velocity +
         kA * acceleration;
}

double MotorFeedforward::calculate(const Setpoint &setpoint) const {
  return calculate(setpoint.velocity, setpoint.acceleration);
}
