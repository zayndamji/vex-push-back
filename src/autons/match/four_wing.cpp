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

  // wing up
  wingPiston.setValue(true);
  scorer.setArmTargetGoal(LONG_GOAL);

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 44.25, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(40);
  pros::delay(700);
  chassis.move(15);
  pros::delay(300);

  // drive back to goal
  chassis.moveToPoint(-34, 47.75, {.forwards = false, .voltMin = 60, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  loaderPiston.setValue(false);

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  scorer.score(85);
  pros::delay(600);

  // get ready to wing
  if (side == LEFT) {
    chassis.moveDistance(9, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-30.5, 37.75, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
    wingPiston.setValue(false);
    chassis.moveToPoint(-30.5, 37.75, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-20, 37.25, {.forwards = false, .voltMin = 15, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-20, 37.25, {.forwards = false, .voltMin = 70, .exitRange = 4}).waitUntilDone();
  } else {
    chassis.moveDistance(9, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-30.5, 37.75, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
    wingPiston.setValue(false);
    chassis.moveToPoint(-30.5, 37.75, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-20, 37.75, {.forwards = false, .voltMin = 15, .exitRange = 1}).waitUntilDone();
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