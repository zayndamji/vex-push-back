#include "barc/odom.hpp"
#include "barc/distance.hpp"
#include "barc/imu.hpp"
#include "barc/util.hpp"
#include "log.hpp"
#include "pros/rtos.h"
#include "pros/rtos.hpp"

using namespace barc;

Odometry::Odometry(TrackingWheel &vertical, TrackingWheel &horizontal, Inertial &imu,
                   const std::initializer_list<DistanceOdometry *> distanceSensors)
    : vertical(vertical), horizontal(horizontal), imu(imu), distanceSensors(distanceSensors) {
  imu.set_data_rate(5);
}

Pose Odometry::getPose(bool radians, bool standardPos) {
  Pose pose = odomPose;

  if (standardPos)
    pose.theta = M_PI_2 - pose.theta;
  if (!radians)
    pose.theta = radToDeg(pose.theta);

  return pose;
}

void Odometry::printPose(bool radians) {
  Pose p = getPose(radians);
  logMessage(DEBUG, "Odometry Pose: (%.4f, %.4f, %.4f)\n", p.x, p.y, p.theta);
}

void Odometry::setPose(Pose pose, bool radians) {
  if (radians)
    odomPose = pose;
  else
    odomPose = Pose(pose.x, pose.y, degToRad(pose.theta));
}

void Odometry::updateUsingDistance() {
  for (int i = 0; i < distanceSensors.size(); i++) {
    Pose p = distanceSensors.at(i)->updateOdometry(getPose());
    if (p.x != infinityf()) {
      logMessage(DEBUG, "Setting pose to {%f, %f} (distance %d) (old pose %.2f, %.2f, %.2f)\n", p.x, p.y, i,
                 getPose().x, getPose().y, getPose().theta);
      setPose({p.x, p.y, getPose().theta}, false);
    }
  }
}

// int j = 0;
void Odometry::update() {
  // get the current sensor values
  float verticalRaw = vertical.getDistanceTraveled();
  float horizontalRaw = horizontal.getDistanceTraveled();
  float imuRaw = degToRad(reduce_negative_180_to_180(imu.get_scaled_rotation()));

  if (imuRaw == infinity()) {
    // printf("IMU not calibrated.\n");
    return;
  }

  // calculate the change in sensor values
  float deltaVertical = verticalRaw - prevVertical;
  float deltaHorizontal = horizontalRaw - prevHorizontal;
  float deltaImu = imuRaw - prevImu;

  // update the previous sensor values
  prevVertical = verticalRaw;
  prevHorizontal = horizontalRaw;
  prevImu = imuRaw;

  // calculate the heading of the robot
  float heading = odomPose.theta + deltaImu;
  float avgHeading = odomPose.theta + deltaImu / 2;

  // get offsets
  float verticalOffset = vertical.getOffset();
  float horizontalOffset = horizontal.getOffset();

  // calculate local x and y
  float localX = 0;
  float localY = 0;

  if (deltaImu == 0) { // prevent divide by 0
    localX = deltaHorizontal;
    localY = deltaVertical;
  } else {
    localX = 2 * sin(deltaImu / 2) * (deltaHorizontal / deltaImu + horizontalOffset);
    localY = 2 * sin(deltaImu / 2) * (deltaVertical / deltaImu + verticalOffset);
  }

  // save previous pose
  Pose prevPose = odomPose;

  // calculate global x and y
  odomPose.x += localY * sin(avgHeading);
  odomPose.y += localY * cos(avgHeading);
  odomPose.x += localX * -cos(avgHeading);
  odomPose.y += localX * sin(avgHeading);
  odomPose.theta = heading;

  // updateUsingDistance();
  // distance.updateOdometry(getPose());

  // if (j == 100) {
  //   printf("(%f, %f, %f)\n", odomPose.x, odomPose.y, odomPose.theta);
  //   j = 0;
  // } else {
  //   j++;
  // }

  // printf("%.2f, %.2f, %.2f | %.2f, %.2f, %.2f | %.2f, %.2f, %.2f | "
  //        "%.2f, %.2f | %.2f, %.2f | %.2f, %.2f, %.2f\n",
  //        verticalRaw, horizontalRaw, imuRaw, deltaVertical, deltaHorizontal,
  //        deltaImu, prevVertical, prevHorizontal, prevImu, heading,
  //        avgHeading, localX, localY, odomPose.x, odomPose.y, odomPose.theta);
}

void Odometry::run() {
  if (trackingTask == nullptr) {
    trackingTask = new pros::Task{[&] {
      prevVertical = vertical.getDistanceTraveled();
      prevHorizontal = horizontal.getDistanceTraveled();
      prevImu = degToRad(reduce_negative_180_to_180(imu.get_scaled_rotation()));

      pros::delay(10);

      uint32_t last = pros::c::millis();
      while (true) {
        update();
        pros::c::task_delay_until(&last, 10);
      }
    }};
  }
}