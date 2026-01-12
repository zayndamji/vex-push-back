#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"
#include "pros/device.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"

using namespace barc;

void auton::four_wing() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 8.00f + twoWheelOdometry.getPose().y,
                                   48 - 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 8.00f + twoWheelOdometry.getPose().y,
                                   -48 + 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  arm.setGoalScorePosition(LONG_GOAL);
  toggle_wing_piston();

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-20.5, 23.5, {.voltMax = 70, .voltMin = 25, .exitRange = 10}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-20.5, 23.5, {.voltMax = 25, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);
  toggle_loader_piston();

  // drive to loader
  if (side == LEFT) {
    chassis.turnToPoint(-38, 47.25, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-38, 47.25, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.turnToPoint(-38, 48, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-38, 48, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // drive back to goal
  chassis.move(-60);
  pros::delay(400);

  // score blocks in the goal
  chassis.move(-20);
  arm.score();
  pros::delay(600);

  // get ready to wing
  if (side == LEFT) {
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-30, 39, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-30, 39, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    pros::delay(100);
    chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_wing_piston();
  } else {
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-30, 57.25, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-30, 57.25, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    pros::delay(100);
    chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_wing_piston();
  }

  // wing blocks
  chassis.move(-80);
  int i = 0;
  while (fabs(chassis.getOdometry().getPose().x) > 16) {
    pros::delay(10);
    i++;
  }
  logMessage(DEBUG, "Within 16 inches after %d ms.\n", (i * 10 + 100));
  chassis.move(0, -20);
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

  intake.move(OFF);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  chassis.move(0);
}