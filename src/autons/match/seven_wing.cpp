#include "autons.h"
#include "barc/stopwatch.h"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::seven_wing() {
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
    chassis.moveToPoint(-50, 44.75, {.voltMax = 80, .voltMin = 10, .exitRange = 1});
  } else {
    chassis.moveToPoint(-50, 46, {.voltMax = 80, .voltMin = 10, .exitRange = 1});
  }
  chassis.waitUntilDistance(19);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  chassis.move(0);
  chassis.turnToHeading(270, {.timeout = 600}).waitUntilDone();
  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
  }

  // intake from loader
  scorer.setIntakeDirection(INTAKE);
  chassis.move(60);
  pros::delay(625);
  chassis.move(15);
  if (side == LEFT) {
    pros::delay(200);
  } else {
    pros::delay(200);
  }
  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
    // distanceResetFront(chassis.getOdometry(), frontDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
    // distanceResetFront(chassis.getOdometry(), frontDistance);
  }

  // drive back to goal
  if (side == LEFT) {
    chassis.moveToPoint(-34, 48, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-34, 47.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  loaderPiston.setValue(false);
  if (side == RIGHT) {
    // distanceResetLeft(chassis.getOdometry(), leftDistance);
  } else {
    // distanceResetRight(chassis.getOdometry(), rightDistance);
  }
  if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
    chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();
  // chassis.turnToHeading(270, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(600);
  chassis.move(-15);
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
    chassis.turnToPoint(-31, 39.25, {.forwards = false, .exitRange = 1.5, .timeout = 600}).waitUntilDone();
    chassis.moveToPoint(-31, 39.25, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    pros::delay(100);
    chassis.turnToHeading(265, {.timeout = 600}).waitUntilDone();
    wingPiston.setValue(true);
  } else {
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-31, 38.5, {.forwards = false}).waitUntilDone();
    chassis.moveToPoint(-31, 38.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    chassis.turnToHeading(270, {.timeout = 600}).waitUntilDone();
    wingPiston.setValue(true);
  }

  // outtake extra blocks
  // intake.setDirection(OUTTAKE);
  // scorer.score();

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

  // wait until almost end of auton
  while ((overallStopwatch.get() / 1000.0) < 14.9) {
    pros::delay(10);
  }

  chassis.move(30);
  pros::delay(100);

  scorer.setIntakeDirection(OFF);
  chassis.move(0);
}