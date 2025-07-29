#include "autons.h"
#include "config.hpp"

using namespace barc;

void auton::four_plus_three() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                   48 - 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                   -48 + 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 45.25, {.voltMax = 60, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_intake_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(70);
  pros::delay(450);
  chassis.move(0);
  pros::delay(450);

  // move and turn to goal
  chassis.moveToPoint(-39, 47.5, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.turnToHeading(180, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // score blocks in goal
  chassis.move(30);
  pros::delay(400);
  intake.move(SCORE_LONG);
  chassis.move(15);
  pros::delay(2500);

  // intake 3 blocks
  chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(INTAKE);
  chassis.turnToPoint(-24, 24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  if (side == LEFT) {
    // go to center upper goal
    chassis.turnToPoint(-14.3, 15.7, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_aligner_piston();
    toggle_intake_piston();
    chassis.moveToPoint(-13.3, 14.7, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

    // score blocks
    intake.setTopVoltage(100);
    intake.move(SCORE_CENTER);
    chassis.turnToHeading(135, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    // chassis.move(10);
    pros::delay(1000);

    while ((overallStopwatch.get() / 1000.0) < 15) {
      pros::delay(10);
    }

    chassis.move(0);
    intake.move(OFF);
  } else {
    // go to center lower goal
    chassis.turnToPoint(-15, 13, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-15, 13, {.voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();

    // outtake into goal
    intake.setFrontVoltage(80);
    intake.move(OUTTAKE);
    chassis.turnToHeading(138, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

    chassis.move(15);
    pros::delay(200);
    chassis.move(0);

    while ((overallStopwatch.get() / 1000.0) < 15) {
      pros::delay(10);
    }

    chassis.move(0);
    intake.move(OFF);
  }
}