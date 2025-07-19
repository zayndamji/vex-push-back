#include "autons.h"
#include "config.hpp"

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
  chassis.turnToHeading(269, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(55);
  pros::delay(775);
  chassis.move(0);
  pros::delay(100);

  // move and turn to goal
  chassis.moveToPoint(-41, 47.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.turnToHeading(180, {.voltMax = 80, .voltMin = 30, .exitRange = 5}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in goal
  chassis.move(30);
  // pros::delay(300);
  intake.move(SCORE_LONG);
  // chassis.move(10);
  pros::delay(1700);

  // intake 3 blocks
  chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(INTAKE);
  chassis.turnToPoint(-24, 22, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 22, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // go to center upper goal
  chassis.turnToPoint(-15, 13, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_aligner_piston();
  toggle_intake_piston();
  chassis.moveToPoint(-15, 13, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks
  intake.setTopVoltage(25);
  intake.move(SCORE_CENTER);
  chassis.turnToHeading(137, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  // chassis.move(10);
  pros::delay(1000);

  // intake 3 blocks
  chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToPoint(-25, -25, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.move(INTAKE);
  chassis.moveToPoint(-25, -25, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // go to center lower goal
  chassis.turnToPoint(-14.7, -13.7, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-14.7, -13.7, {.voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  intake.setFrontVoltage(80);
  intake.move(OUTTAKE);
  chassis.turnToPoint(0, 3, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.waitUntilDone();

  // outtake into goal
  // intake.setFrontVoltage(100);
  // intake.move(OUTTAKE);
  //chassis.turnToHeading(45, {.voltMax = 100, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // chassis.move(15);
  // pros::delay(200);
  // chassis.move(0);

  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  chassis.move(0);
  intake.move(OFF);
}