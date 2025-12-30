#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"
#include "pros/device.hpp"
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

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-22.5, 24.5, {.voltMax = 55, .voltMin = 20, .exitRange = 10}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-22.5, 24.5, {.voltMax = 20, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);
  toggle_loader_piston();

  // drive to loader
  chassis.turnToPoint(-38, 47.25, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-38, 47.25, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // drive back to goal
  chassis.move(-60);
  pros::delay(300);

  // score blocks in the goal
  chassis.move(-20);
  arm.score();
  pros::delay(600);

  // get ready to wing
  chassis.move(40);
  pros::delay(200);
  chassis.moveToPoint(-36, 38.25, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(0);
  pros::delay(100);

  // wing blocks
  chassis.move(-60);
  int i = 0;
  while (fabs(chassis.getOdometry().getPose().x) > 16) {
    pros::delay(10);
    i++;
  }
  logMessage(DEBUG, "Within 16 inches after %d ms.\n", (i * 10 + 100));
  chassis.move(0, -20);

  // wait until almost end of auton
  while ((overallStopwatch.get() / 1000.0) < 14.9) {
    pros::delay(10);
  }

  chassis.move(30);
  pros::delay(100);

  intake.move(OFF);
  chassis.move(0);
}