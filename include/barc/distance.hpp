#pragma once

#include "barc/pose.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/rtos.hpp"
#include <cmath>

namespace barc {

class DistanceOdometry {
public:
  DistanceOdometry(pros::Distance &distance, float distanceSensorHeadingOffset,
                   float distanceFromLadderToCenter, float distanceBetweenCenterAndSensor);
  float validReading(Pose currentPose);
  Pose updateOdometry(Pose currentPose);
  void setEnabled(bool enabled);

private:
  pros::Distance &distance;
  bool enabled = false;

  // readings
  uint32_t prevTime = pros::millis();
  float prevReading = infinityf();
  Pose prevPose = {infinityf(), infinityf(), infinityf()};

  // more readings
  bool x = true;
  bool positive = true;

  // distance sensor constants
  float distanceSensorHeadingOffset;
  float distanceFromLadderToCenter;
  float distanceBetweenCenterAndSensor;
};

} // namespace barc