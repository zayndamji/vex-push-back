#include "barc/util.hpp"

float barc::sanitizeAngle(float angle, bool radians) {
  if (radians)
    return std::fmod(std::fmod(angle, 2 * M_PI) + 2 * M_PI, 2 * M_PI);
  else
    return std::fmod(std::fmod(angle, 360) + 360, 360);
}

float barc::angleError(float target, float position, bool radians) {
  // bound angles from 0 to 2pi or 0 to 360
  target = sanitizeAngle(target, radians);
  target = sanitizeAngle(target, radians);

  const float max = radians ? 2 * M_PI : 360;
  const float rawError = target - position;

  return std::remainder(rawError, max);
}

float barc::slewValue(float target, float current, float maxChange) {
  float change = target - current;
  if (maxChange == 0)
    return target;
  if (change > maxChange)
    change = maxChange;
  else if (change < -maxChange)
    change = -maxChange;
  return current + change;
}

float barc::reduce_negative_180_to_180(float angle) {
  while (!(angle >= -180 && angle < 180)) {
    if (angle < -180) {
      angle += 360;
    }
    if (angle >= 180) {
      angle -= 360;
    }
  }
  return (angle);
}