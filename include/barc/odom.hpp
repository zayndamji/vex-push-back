#pragma once

#include "barc/distance.hpp"
#include "barc/imu.hpp"
#include "barc/pose.hpp"
#include "barc/trackingWheel.hpp"
#include "pros/imu.hpp"

namespace barc {

class Odometry {
public:
  Odometry(TrackingWheel &vertical, TrackingWheel &horizontal, Inertial &imu,
           const std::initializer_list<DistanceOdometry *> distanceSensors);
  Pose getPose(bool radians = false, bool standardPos = false);
  void printPose(bool radians = false);
  void setPose(Pose pose, bool radians);
  void updateUsingDistance();
  void update();
  void run();

private:
  TrackingWheel &vertical;
  TrackingWheel &horizontal;
  Inertial &imu;
  std::vector<DistanceOdometry *> distanceSensors;

  float prevVertical = 0;
  float prevHorizontal = 0;
  float prevImu = 0;

  Pose odomPose = {0, 0, 0};

  pros::Task *trackingTask = nullptr;
};

} // namespace barc