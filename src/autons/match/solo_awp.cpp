#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::solo_awp() {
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
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 46, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_loader_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(50);
  pros::delay(500);
  chassis.move(0);
  pros::delay(300);

  // drive back to goal
  chassis.moveToPoint(-36, 48, {.forwards = false, .voltMax = 80, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  chassis.move(-60);
  pros::delay(200);
  intake.setDirection(SCORE);
  pros::delay(100);

  // score 4 blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  pros::delay(1000);

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-24, 24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 50, .voltMin = 10, .exitRange = 12}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 25, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);

  // turn and move to goal
  chassis.turnToPoint(-13.5, 15, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-13.5, 15, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(200);
  toggle_scoring_piston();
  pros::delay(200);

  // score in goal
  chassis.move(0);
  pros::delay(800);

  // drive to and intake 3-block cluster
  chassis.moveDistance(6, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_scoring_piston();
  chassis.moveToPoint(-24, -28, {.voltMin = 10, .exitRange = 16}).waitUntilDone();
  chassis.moveToPoint(-24, -28, {.voltMax = 20, .exitRange = 1}).waitUntilDone();

  // drive to loader
  chassis.moveToPoint(-50, -45, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  chassis.turnToHeading(271, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake 3 blocks from loader
  intake.setDirection(INTAKE);
  chassis.move(55);
  pros::delay(550);
  chassis.move(0);
  pros::delay(250);

  // drive back to goal
  chassis.moveToPoint(-36, -45.75, {.forwards = false, .voltMax = 80, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  chassis.move(-60);
  pros::delay(300);

  // score 3 blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  intake.setDirection(SCORE);

  // // hit blocks into goal
  // chassis.move(60);
  // pros::delay(300);
  // chassis.move(0);
  // pros::delay(100);
  // chassis.move(-80);
  // pros::delay(300);
  // chassis.move(-20);

  // turn off robot at auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  intake.move(OFF);
  chassis.move(0);
}