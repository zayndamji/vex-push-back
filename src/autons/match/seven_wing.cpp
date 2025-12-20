#include "autons.h"
#include "barc/intake.hpp"
#include "barc/stopwatch.h"
#include "config.hpp"

using namespace barc;

void auton::seven_wing() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.25f + twoWheelOdometry.getPose().y,
                                   48 - 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.25f + twoWheelOdometry.getPose().y,
                                   -48 + 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-24, 23, {.voltMax = 80, .voltMin = 10, .exitRange = 16}).waitUntilDone();
  chassis.moveToPoint(-24, 23, {.voltMax = 20, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // drive to loader
  chassis.turnToPoint(-46, 47.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-46, 47.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  pros::delay(100);

  // intake 3 blocks from loader
  intake.setDirection(INTAKE);
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(300);

  // drive back to goal
  if (side == LEFT) {
    chassis.moveToPoint(-36, chassis.getOdometry().getPose().y, {.forwards = false, .voltMin = 40, .exitRange = 1})
        .waitUntilDone();
  } else {
    chassis.moveToPoint(-36, -chassis.getOdometry().getPose().y, {.forwards = false, .voltMin = 40, .exitRange = 1})
        .waitUntilDone();
  }
  chassis.move(-60);
  pros::delay(300);

  // score 7 blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  // intake.setDirection(SCORE);
  pros::delay(2000);

  // get ready to wing
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis
      .turnToPoint(chassis.getOdometry().getPose().x, side == LEFT ? 59 : 37.25,
                   {.forwards = false, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  chassis
      .moveToPoint(chassis.getOdometry().getPose().x, side == LEFT ? 59 : 37.25,
                   {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // wing blocks
  chassis.move(-60);
  int i = 0;
  while (fabs(chassis.getOdometry().getPose().x) > 16) {
    pros::delay(10);
    i++;
  }
  logMessage(DEBUG, "Within 16 inches after %d ms.\n", (i * 10 + 100));
  chassis.move(-20, 0);

  // wait until almost end of auton
  while ((overallStopwatch.get() / 1000.0) < 14.9) {
    pros::delay(10);
  }

  chassis.move(30);
  pros::delay(100);

  intake.move(OFF);
  chassis.move(0);
}