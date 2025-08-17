#pragma once

#include <cmath>
namespace barc {

class PID {
public:
  PID(float kP, float kI, float kD);
  float update(float error);
  void reset();
  bool operator==(const PID &other) const;

private:
  float kP;
  float kI;
  float kD;

  float integral = 0;
  float prevError = 0;
};

extern PID placeholderPID;

struct DynamicPID {
  PID pid;
  float minThreshold = 0;
  float maxThreshold = INFINITY;
};

} // namespace barc