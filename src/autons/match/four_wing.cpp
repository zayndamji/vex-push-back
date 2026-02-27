#include "autons.h"
#include "config.hpp"
#include "pros/device.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"

using namespace barc;

void auton::four_wing() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 - 7.25f + chassis.getOdometry().getPose().y,
                                   24 - 6.375f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 - 7.25f + chassis.getOdometry().getPose().y,
                                   -24 + 6.375f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  }

  scorer.setArmTargetGoal(LONG_GOAL);
  wingPiston.setValue(true);

  // intake 3-block cluster
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-20.5, 23, {.voltMax = 80, .voltMin = 25, .exitRange = 14}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-20.5, 23, {.voltMax = 25, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);

  // drive to loader
  if (side == LEFT) {
    chassis.turnToPoint(-37, 48, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-37, 48, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.turnToPoint(-37, 47, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-37, 47, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMax = 80, .timeout = 800}).waitUntilDone();
  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
  }

  // drive back to goal
  chassis.move(-60);
  pros::delay(400);

  // score blocks in the goal
  chassis.move(-20);
  scorer.score();
  pros::delay(600);

  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
  }

  // get ready to wing
  if (side == LEFT) {
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-31, 38.75, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
    chassis.moveToPoint(-31, 38.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    pros::delay(100);
    chassis.turnToHeading(270, {.timeout = 600}).waitUntilDone();
    wingPiston.setValue(true);
  } else {
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-31, 37.75, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
    chassis.moveToPoint(-31, 37.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    pros::delay(100);
    chassis.turnToHeading(270, {.timeout = 600}).waitUntilDone();
    wingPiston.setValue(true);
  }

  // wing blocks
  chassis.move(-80);
  int i = 0;
  while (fabs(chassis.getOdometry().getPose().x) > 16) {
    pros::delay(10);
    i++;
  }
  logMessage(DEBUG, "Within 16 inches after %d ms.\n", (i * 10 + 100));
  if (side == LEFT) {
    chassis.move(0, -20);
  } else {
    chassis.move(-20, 0);
  }
  // chassis.move(0);
  // pros::delay(300);

  // // lock robot
  // chassis.move(127, -30);
  // pros::delay(500);
  // chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
  // chassis.move(0);

  // wait until almost end of auton
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  scorer.setIntakeDirection(OFF);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  chassis.move(0);
}