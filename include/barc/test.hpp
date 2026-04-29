#pragma once

#include "barc/chassis.hpp"
#include "barc/piston.hpp"
#include "pros/distance.hpp"

namespace barc {
namespace test {

void trackDistanceOverDefinedTime(Chassis &chassis, Odometry &odometry, int voltage, int ms);
void trackDistanceDriverControl(Chassis &chassis, Odometry &odometry, pros::Controller &controller);
void driveSquare(Chassis &chassis, Odometry &odometry, double squareWidth);
void driveForward(Chassis &chassis, Odometry &odometry, double lengthOfMovement, int numOfTimes,
                  bool angularCorrection);
void turnToHeading(Chassis &chassis, Odometry &odometry);
void pistonTest(Piston &piston, pros::Controller &controller, int numberOfActuations, int breakInterval, int delayTime);
void curve(Chassis &chassis, Odometry &odometry);
void curveAroundField(Chassis &chassis);
void distanceReset(Odometry &odometry, pros::Distance &distance);
void exitRange(Chassis &chassis);
void longMovement(Chassis &chassis, Odometry &odometry);
void driveDistance(Chassis &chassis, Odometry &odometry);
void swingToHeading(Chassis &chassis);

} // namespace test
} // namespace barc