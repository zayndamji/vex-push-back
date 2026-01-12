#include "autons.h"
#include "barc/intake.hpp"
#include "barc/stopwatch.h"
#include "config.hpp"

using namespace barc;

void auton::seven_wing() {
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
  chassis.moveToPoint(-20.5, 23.5, {.voltMax = 70, .voltMin = 25, .exitRange = 10}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-20.5, 23.5, {.voltMax = 25, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);
  toggle_loader_piston();

  // drive to loader
  chassis.moveToPoint(-50, 46.25, {.voltMax = 100, .voltMin = 10, .exitRange = 1});
  chassis.waitUntilDistance(19);
  toggle_loader_piston();
  chassis.waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake from loader
  intake.setDirection(INTAKE);
  chassis.move(65);
  pros::delay(625);
  chassis.move(15);
  if (side == LEFT) {
    pros::delay(0);
  } else {
    pros::delay(200);
  }

  // drive back to goal
  if (side == LEFT) {
    chassis.moveToPoint(-36, 48, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-36, 49.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  toggle_loader_piston();
  pros::delay(200);
  chassis.turnToHeading(270, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(500);
  chassis.move(-15);
  pros::delay(250);
  arm.score();
  pros::delay(600);

  // get ready to wing
  if (side == LEFT) {
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_wing_piston();
    chassis.turnToPoint(-30, 39, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-30, 39, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    pros::delay(100);
    chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_wing_piston();
  } else {
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_wing_piston();
    chassis.turnToPoint(-30, 57.25, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-30, 57.25, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    pros::delay(100);
    chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_wing_piston();
  }

  // outtake extra blocks
  // intake.setDirection(OUTTAKE);
  // arm.score();

  // wing blocks
  chassis.move(-80);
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