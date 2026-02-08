#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"
#include "pros/device.hpp"
#include "pros/motors.h"
#include "pros/rtos.hpp"

using namespace barc;

void auton::four_wing_loader() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.00f + chassis.getOdometry().getPose().y,
                                   48 - 6.25f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.00f + chassis.getOdometry().getPose().y,
                                   -48 + 6.25f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  }

  // wing up
  toggle_wing_piston();
  arm.setGoalScorePosition(LONG_GOAL);

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 45, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_loader_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(270).waitUntilDone();
  if (side == RIGHT) {
    distanceResetLeft(chassis.getOdometry(), leftDistance);
  } else {
    distanceResetRight(chassis.getOdometry(), rightDistance);
  }

  // intake blocks from loader
  chassis.move(60);
  pros::delay(700);
  chassis.move(15);
  pros::delay(100);

  // drive back to goal
  chassis.moveToPoint(-34, 47.5, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  toggle_loader_piston();

  // score blocks in the goal
  chassis.move(0);
  pros::delay(200);
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  arm.score(127);
  pros::delay(600);
  intake.setDirection(OUTTAKE);
  arm.setHalfScore(true);
  arm.score();

  // get ready to wing
  if (side == LEFT) {
    distanceResetRight(chassis.getOdometry(), rightDistance);
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-31, 38.25, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
    chassis.moveToPoint(-31, 38.25, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    pros::delay(100);
    chassis.turnToHeading(270, {.timeout = 600}).waitUntilDone();
    toggle_wing_piston();
  } else {
    distanceResetLeft(chassis.getOdometry(), leftDistance);
    chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-31, 38.75, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
    chassis.moveToPoint(-31, 38.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.move(0);
    pros::delay(100);
    chassis.turnToHeading(270, {.timeout = 600}).waitUntilDone();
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

  intake.move(OFF);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  chassis.move(0);
}