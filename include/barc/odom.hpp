#pragma once

#include "barc/distanceOdometry.hpp"
#include "barc/imu.hpp"
#include "barc/pose.hpp"
#include "barc/trackingWheel.hpp"
#include "pros/imu.hpp"

namespace barc {

enum OdometryType { VERTICAL_HORIZONTAL, DRIVETRAIN };

class Odometry {
public:
  Odometry(TrackingWheel *tracker1, TrackingWheel *tracker2, Inertial &imu,
           const std::initializer_list<DistanceOdometry *> distanceSensors, OdometryType type);
  Pose getPose(bool radians = false, bool standardPos = false);
  void printPose(bool radians = false);
  void setPose(Pose pose, bool radians);
  void updateUsingDistance();
  void updateVerticalHorizontal();
  void updateDrivetrain();
  void run();

private:
  TrackingWheel *vertical = nullptr;
  TrackingWheel *horizontal = nullptr;

  float prevVertical = 0;
  float prevHorizontal = 0;

  TrackingWheel *leftMotors = nullptr;
  TrackingWheel *rightMotors = nullptr;

  float prevLeft = 0;
  float prevRight = 0;

  Inertial &imu;
  std::vector<DistanceOdometry *> distanceSensors;

  float prevImu = 0;

  Pose odomPose = {0, 0, 0};

  pros::Task *trackingTask = nullptr;

  OdometryType type;
};

} // namespace barc