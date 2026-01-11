#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::solo_awp() {
  if (side == RIGHT)
    side = LEFT;

  chassis.getOdometry().setPose({-48 + 8.00f + chassis.getOdometry().getPose().y,
                                 -48 + 6.25f - chassis.getOdometry().getPose().x,
                                 90 + chassis.getOdometry().getPose().theta},
                                false);

  // wing up
  toggle_wing_piston();
  arm.setGoalScorePosition(LONG_GOAL);

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, -45.5, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_loader_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(65);
  pros::delay(700);
  chassis.move(15);
  pros::delay(100);

  // drive back to goal
  chassis.moveToPoint(-34, -49, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  toggle_loader_piston();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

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

  // intake 3-block cluster
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  arm.setHalfScore(false);
  arm.setTargetPosition(DOWN);
  chassis.turnToPoint(-24.25, -23, {.voltMin = 10, .exitRange = 3}).waitUntilDone();
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-24.25, -23, {.voltMax = 90, .voltMin = 30, .exitRange = 12}).waitUntilDone();
  intake.setDirection(INTAKE);
  toggle_loader_piston();
  chassis.moveToPoint(-24.25, -23, {.voltMax = 30, .voltMin = 10, .exitRange = 3}).waitUntilDone();
  toggle_loader_piston();

  // intake 3-block cluster
  chassis.moveToPoint(-24, 26, {.voltMax = 90, .voltMin = 30, .exitRange = 17}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-24, 26, {.voltMax = 30, .voltMin = 10, .exitRange = 2, .timeout = 1400}).waitUntilDone();
  pros::delay(100);
  toggle_loader_piston();

  // score middle goal
  chassis.turnToPoint(-12, 11.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-12, 11.75, {.forwards = false, .voltMin = 60, .exitRange = 1, .timeout = 1000});
  chassis.waitUntilDistance(7);
  arm.setGoalScorePosition(MIDDLE_GOAL);
  chassis.waitUntilDone();
  arm.setHalfScore(true);
  arm.score();
  pros::delay(700);

  // drive to loader
  chassis.moveToPoint(-50, 45, {.voltMax = 100, .voltMin = 10, .exitRange = 1});
  chassis.waitUntilDistance(5);
  arm.setHalfScore(false);
  arm.setTargetPosition(DOWN);
  arm.setGoalScorePosition(LONG_GOAL);
  intake.setDirection(INTAKE);
  chassis.waitUntilDone();
  intake.setDirection(INTAKE);
  chassis.turnToHeading(270, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  pros::delay(200);

  // intake from loader
  intake.setDirection(INTAKE);
  chassis.move(65);
  pros::delay(700);
  chassis.move(15);
  pros::delay(200);

  // drive back to goal
  chassis.moveToPoint(-34, 47, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  toggle_loader_piston();
  chassis.turnToHeading(270, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  arm.score(127);

  while ((overallStopwatch.get() / 1000.0) < 14.9) {
    pros::delay(10);
  }

  chassis.move(40);
  pros::delay(100);

  arm.setTargetPosition(DOWN);
  intake.move(OFF);
  chassis.move(0);
}