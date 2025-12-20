#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::four_five() {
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

  if (side == LEFT) {
    // score 4 blocks in middle goal
    chassis.turnToPoint(-14, 13, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-14, 13, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
    // intake.setDirection(SCORE_MIDDLE);
    toggle_scoring_piston();
    chassis.move(-10);
    pros::delay(300);

    // score in goal
    chassis.move(0);
    pros::delay(1400);

    // intake 2 middle blocks
    toggle_wing_piston1();
    toggle_wing_piston2();
    chassis.moveToPoint(-11, 42, {.voltMax = 80, .voltMin = 40, .exitRange = 16}).waitUntilDone();
    toggle_scoring_piston();
    chassis.moveToPoint(-7.5, 42, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    pros::delay(200);
  } else {
    // score 4 blocks in middle goal
    chassis.turnToPoint(-14.5, 14.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-14.5, 14.5, {.voltMin = 60, .exitRange = 1});
    // intake.move(SCORE);
    pros::delay(100);
    intake.move(INTAKE);
    chassis.waitUntilDone();

    // score into goal
    // intake.setFrontVoltage(90);
    intake.setDirection(OUTTAKE);
    chassis.move(10);
    pros::delay(300);
    chassis.move(0);
    pros::delay(1400);

    // intake 2 middle blocks
    chassis.moveDistance(-4, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    toggle_wing_piston1();
    toggle_wing_piston2();
    chassis.turnToPoint(-10, 42, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
    // intake.setFrontVoltage(127);
    intake.setDirection(INTAKE);
    chassis.moveToPoint(-10, 42, {.voltMax = 80, .voltMin = 40, .exitRange = 16}).waitUntilDone();
    chassis.moveToPoint(-8, 42, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    pros::delay(200);
  }

  // align to goal
  chassis.moveToPoint(-24, 34, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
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
  pros::delay(250);

  // drive back to goal
  if (side == LEFT) {
    chassis.moveToPoint(-36, chassis.getOdometry().getPose().y, {.forwards = false, .voltMin = 40, .exitRange = 1})
        .waitUntilDone();
  } else {
    chassis.moveToPoint(-36, -chassis.getOdometry().getPose().y + 1, {.forwards = false, .voltMin = 40, .exitRange = 1})
        .waitUntilDone();
  }
  chassis.move(-60);
  pros::delay(300);

  // score 7 blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  // intake.setDirection(SCORE);
  pros::delay(1600);

  // hit blocks into goal
  chassis.move(60);
  pros::delay(300);
  chassis.move(0);
  pros::delay(100);
  chassis.move(-80);
  pros::delay(300);
  chassis.move(-20);

  // turn off robot at auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  intake.move(OFF);
  chassis.move(0);
}