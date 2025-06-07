#pragma once

namespace barc {

class PID {
public:
  PID(float kP, float kI, float kD);
  float update(float error);
  void reset();

private:
  float kP;
  float kI;
  float kD;

  float integral = 0;
  float prevError = 0;
};

} // namespace barc