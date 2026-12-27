#pragma once

#include <limits>

// One-axis motion helpers. Each control tick:
//   Setpoint sp = profile.calculate(dt);
//   command = feedforward.calculate(sp)
//           + pid.calculate(sp.position - measuredPosition, dt);
// Position units are arbitrary. Feedforward and PID outputs use the units
// their gains were tuned in (volts, PWM counts, and so on).

struct Setpoint {
  double position = 0;
  double velocity = 0;
  double acceleration = 0;
};

class TrapezoidalProfile {
 public:
  TrapezoidalProfile(double maxVelocity, double maxAcceleration);

  // Rest-to-rest move. Both ends have zero velocity.
  void start(double startPosition, double goalPosition);

  // Advance the profile by dt seconds and return position, velocity, and
  // acceleration at the new time. Acceleration is the segment value.
  Setpoint calculate(double dt);
  bool isFinished() const;

 private:
  double maxVelocity;
  double maxAcceleration;
  double startPosition = 0;
  double goalPosition = 0;
  double elapsed = 0;
  double accelTime = 0;
  double cruiseTime = 0;
  double peakVelocity = 0;
  double direction = 0;

  void plan();
  double totalTime() const;
};

class PIDController {
 public:
  PIDController(double kp, double ki, double kd);

  // error is setpoint minus measurement. The first sample after reset uses
  // a derivative of 0.
  double calculate(double error, double dt);
  void reset();

  // Default is unlimited. Once set, output is clamped and the integral step
  // is dropped when it would drive further into saturation.
  void setOutputLimits(double min, double max);

  double kp;
  double ki;
  double kd;

 private:
  double integral = 0;
  double previousError = 0;
  bool firstSample = true;
  bool limitOutput = false;
  double outputMin = -std::numeric_limits<double>::infinity();
  double outputMax = std::numeric_limits<double>::infinity();
};

class MotorFeedforward {
 public:
  MotorFeedforward(double kS, double kV, double kA);

  // output = kS * sign + kV * velocity + kA * acceleration.
  // sign follows velocity, then acceleration, and is 0 when both are stopped
  // so static friction is not applied at rest.
  double calculate(double velocity, double acceleration) const;
  double calculate(const Setpoint &setpoint) const;

  double kS;
  double kV;
  double kA;
};
