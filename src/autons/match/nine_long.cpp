#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::nine_long() {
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

  // intake 2 center blocks
  chassis.moveToPoint(-9, 41, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  chassis.moveDistance(3, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
  pros::delay(200);

  // align to goal
  chassis.moveToPoint(-24, 34, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  if (side == LEFT) {
    chassis.moveToPoint(-38, 48, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-38, 49, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score 6 blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-40);
  pros::delay(200);
  chassis.move(-25);
  // intake.setDirection(SCORE);
  pros::delay(1900);

  // drive to loader
  if (side == LEFT) {
    chassis.moveToPoint(-46, 47, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-46, 48, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  toggle_loader_piston();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // intake 3 blocks from loader
  intake.setDirection(INTAKE);
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(150);

  // drive back to goal
  if (side == LEFT) {
    chassis
        .moveToPoint(-36, chassis.getOdometry().getPose().y,
                     {.forwards = false, .voltMax = 80, .voltMin = 40, .exitRange = 1})
        .waitUntilDone();
  } else {
    chassis
        .moveToPoint(-36, -chassis.getOdometry().getPose().y,
                     {.forwards = false, .voltMax = 80, .voltMin = 40, .exitRange = 1})
        .waitUntilDone();
  }
  chassis.move(-60);
  pros::delay(300);

  // score 3 blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  // intake.setDirection(SCORE);
  pros::delay(1500);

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