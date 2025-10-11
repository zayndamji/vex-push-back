#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::solo_awp() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y, 0 - twoWheelOdometry.getPose().x,
                                   90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y, 0 - twoWheelOdometry.getPose().x,
                                   90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 43.25, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_loader_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(175);

  // drive back to goal
  chassis.moveToPoint(-36, 45.5, {.forwards = false, .voltMax = 80, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(200);
  intake.setDirection(SCORE);
  pros::delay(100);

  // score 4 blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  pros::delay(1000);

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveDistance(10, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-24.5, 24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24.5, 24, {.voltMax = 50, .voltMin = 10, .exitRange = 12}).waitUntilDone();
  chassis.moveToPoint(-24.5, 24, {.voltMax = 25, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);

  // turn and move to goal
  chassis.turnToPoint(-8.5, 9.75, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-8.5, 9.75, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_scoring_piston();

  // score in goal
  chassis.move(0);
  pros::delay(700);

  // drive to and intake 3-block cluster
  chassis.moveDistance(12, {.voltMin = 20, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-21.5, -23, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_scoring_piston();
  chassis.moveToPoint(-21.5, -23, {.voltMax = 60, .voltMin = 20, .exitRange = 16}).waitUntilDone();
  chassis.moveToPoint(-21.5, -23, {.voltMax = 20, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // align to goal
  chassis.moveToPoint(-40, -49, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score 6 blocks in the goal
  chassis.move(-80);
  pros::delay(400);
  chassis.move(-40);
  pros::delay(200);
  chassis.move(-25);
  intake.setDirection(SCORE);
  pros::delay(1000);

  // turn off robot at auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  intake.move(OFF);
  chassis.move(0);
}