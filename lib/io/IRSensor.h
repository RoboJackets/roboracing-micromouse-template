#pragma once
#include <cmath>
#include <cstdint>
#include <limits>

struct IRSensor {
  int EMIT;
  int RECV;

  double a;
  double b;

  void begin();
  int readPost() const;

  double metersFrom(int post) const {
    if (post > 20)
      return a / std::pow(post, b);

    return std::numeric_limits<double>::infinity();
  }

  double readDistance() const {
    return metersFrom(readPost());
  }
};