#include "autons.h"
#include "barc/stopwatch.h"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::six_wing() {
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
  chassis.moveToPoint(-37, 17.625, {.voltMin = 80, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 80, .voltMin = 10, .exitRange = 1});
  chassis.waitUntilDistance(3);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  loaderPiston.setValue(false);

  // drive to loader
  if (side == RIGHT)  {
    chassis.turnToPoint(-39, 48.5, {.exitRange = 3}).waitUntilDone();
    chassis.moveToPoint(-50, 47, {.voltMax = 100, .voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  } else {
    chassis.turnToPoint(-39, 48.5, {.exitRange = 3}).waitUntilDone();
    chassis.moveToPoint(-50, 48, {.voltMax = 100, .voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  }
  loaderPiston.setValue(true);
  chassis.turnToHeading(270, {.timeout = 800}).waitUntilDone();

  // intake from loader
  scorer.setIntakeDirection(INTAKE);
  chassis.move(60);
  pros::delay(625);
  chassis.move(15);
  if (side == LEFT) {
    pros::delay(275);
  } else {
    pros::delay(275);
  }

  // drive back to goal
  if (side == LEFT) {
    chassis.moveToPoint(-34, 48, {.forwards = false, .voltMax = 80, .voltMin = 40, .exitRange = 4}).waitUntilDone();
  } else {
    chassis.moveToPoint(-34, 48.25, {.forwards = false, .voltMax = 80, .voltMin = 40, .exitRange = 4}).waitUntilDone();
  }
  loaderPiston.setValue(false);
  if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
    chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-40);
  pros::delay(600);
  chassis.move(-15);
  scorer.score(80);
  pros::delay(600);

  // get ready to wing
  if (side == LEFT) {
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-30.5, 38.25, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
    wingPiston.setValue(false);
    chassis.moveToPoint(-30.5, 38.25, {.forwards = false, .voltMin = 10, .exitRange = 1})
        .waitUntilDone();
    chassis.turnToPoint(-20, 37.75, {.forwards = false, .voltMin = 15, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-20, 37.75, {.forwards = false, .voltMin = 70, .exitRange = 4}).waitUntilDone();
  } else {
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-30.5, 38.25, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
    wingPiston.setValue(false);
    chassis.moveToPoint(-30.5, 38.25, {.forwards = false, .voltMin = 10, .exitRange = 1})
        .waitUntilDone();
    chassis.turnToPoint(-20, 37.75, {.forwards = false, .voltMin = 15, .exitRange = 3}).waitUntilDone();
    chassis.moveToPoint(-20, 37.75, {.forwards = false, .voltMin = 70, .exitRange = 4}).waitUntilDone();
  }

  // wing blocks
  chassis.move(-70);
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
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  scorer.setIntakeDirection(OFF);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  chassis.move(0);
}