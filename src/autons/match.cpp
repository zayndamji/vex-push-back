#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::solo_awp() {
  chassis.getOdometry().setPose({-48 + 7.125f + chassis.getOdometry().getPose().y,
                                 48 - 6.125f - chassis.getOdometry().getPose().x,
                                 90 + chassis.getOdometry().getPose().theta},
                                false);

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 44.75, {.voltMax = 80, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_intake_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(269, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(55);
  pros::delay(775);
  chassis.move(0);
  pros::delay(100);

  // move and turn to goal
  chassis.moveToPoint(-37.5, 47.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(180, {.voltMax = 80, .voltMin = 30, .exitRange = 5}).waitUntilDone();
  chassis.turnToHeading(89, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  // chassis.move(10);
  pros::delay(1700);

  // intake 3 blocks
  chassis.moveDistance(-7, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(INTAKE);
  chassis.turnToPoint(-32, 36, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-32, 36, {.voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-29, 27, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // go to center upper goal
  chassis.turnToPoint(-15, 14.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.moveToPoint(-15, 14.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks
  intake.setTopVoltage(45);
  intake.move(SCORE_CENTER);
  chassis.turnToHeading(137, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  // chassis.move(10);
  pros::delay(1000);

  // intake 3 blocks
  chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(OUTTAKE);
  toggle_intake_piston();
  chassis.turnToPoint(-27, -9, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(INTAKE);
  chassis.moveToPoint(-27, -9, {.voltMin = 40, .exitRange = 2}).waitUntilDone();
  chassis.moveToPoint(-25, -24, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // go to center lower goal
  chassis.turnToPoint(-17, -16, {.voltMax = 100, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-17, -16, {.voltMax = 100, .voltMin = 10, .exitRange = 1, .timeout = 1000});
  pros::delay(400);
  intake.setFrontVoltage(95);
  intake.move(OUTTAKE);
  chassis.waitUntilDone();

  // outtake into goal
  // intake.setFrontVoltage(100);
  // intake.move(OUTTAKE);
  chassis.turnToHeading(45, {.voltMax = 100, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // chassis.move(15);
  // pros::delay(200);
  // chassis.move(0);

  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  chassis.move(0);
  intake.move(OFF);
}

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
  chassis.move(60);
  pros::delay(400);
  chassis.move(0);
  pros::delay(500);

  // move and turn to goal
  chassis.moveToPoint(-37.5, 47.5, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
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

void auton::nine_long() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                   48 - 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                   -48 + 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  // intake 3 blocks
  intake.move(INTAKE);
  chassis.moveToPoint(-38, 16, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-25, 24, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move towards 2 center blocks
  chassis.moveToPoint(-13.75, 28, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.swingToHeading(0, {.voltMin = 20, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(6.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(15, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();

  // go to loader
  chassis.moveToPoint(-20, 24, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-48, 46.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  toggle_intake_piston();
  chassis.moveToPoint(-48, 46.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(268, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(400);
  chassis.move(0);
  pros::delay(500);

  // move and turn to goal
  if (side == LEFT) {
    chassis.moveToPoint(-37.5, 48, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-37.5, 47.5, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  toggle_intake_piston();
  chassis.turnToHeading(180, {.voltMax = 60, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(89, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  //   for (int i = 0; i < 2; i++) {
  //     chassis.move(50, -50);
  //     pros::delay(100);
  //     chassis.move(-50, 50);
  //     pros::delay(100);
  //   }
  chassis.move(10);
  pros::delay(1500);

  // stop robot (continue scoring blocks)
  chassis.move(0);

  // anti-jam
  intake.move(ANTI_JAM_LONG);
  pros::delay(300);
  intake.move(SCORE_LONG);

  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  intake.move(OFF);
}
