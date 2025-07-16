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
  pros::delay(500);
  chassis.move(0);
  pros::delay(500);

  // move and turn to goal
  chassis.moveToPoint(-37.5, 48, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.turnToHeading(180, {.voltMax = 60, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(89, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  chassis.move(15);
  pros::delay(2500);

  // intake 3 blocks
  chassis.moveDistance(-7, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(INTAKE);
  chassis.turnToPoint(-31.5, 36, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-31.5, 36, {.voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-28.5, 27, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  if (side == LEFT) {
    // go to center upper goal
    chassis.turnToPoint(-15, 15, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_aligner_piston();
    toggle_intake_piston();
    chassis.moveToPoint(-15, 15, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

    // score blocks
    intake.setTopVoltage(55);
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
    chassis.turnToPoint(-14, 14, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-14, 14, {.voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();

    // outtake into goal
    intake.setFrontVoltage(127);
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