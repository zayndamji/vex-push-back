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
  chassis.moveToPoint(chassis.getOdometry().getPose().x, -46, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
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
  chassis.moveToPoint(-36, -49, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in the goal
  chassis.move(0);
  pros::delay(200);
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  arm.score();
  pros::delay(600);
  intake.setDirection(OUTTAKE);
  arm.setHalfScore(true);
  arm.score();

  // intake 3-block cluster
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-24, -23, {.voltMin = 10, .exitRange = 3}).waitUntilDone();
  arm.setHalfScore(false);
  arm.setTargetPosition(DOWN);
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-24, -23, {.voltMax = 80, .voltMin = 30, .exitRange = 12}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-24, -23, {.voltMax = 30, .voltMin = 10, .exitRange = 3}).waitUntilDone();
  toggle_loader_piston();

  // intake 3-block cluster
  chassis.moveToPoint(-22.25, 24, {.voltMax = 80, .voltMin = 25, .exitRange = 15}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-22.25, 24, {.voltMax = 25, .voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  toggle_loader_piston();

  // score middle goal
  chassis.turnToPoint(-11.5, 12, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-11.5, 12, {.forwards = false, .voltMin = 60, .exitRange = 1});
  chassis.waitUntilDistance(5.5);
  arm.setGoalScorePosition(MIDDLE_GOAL);
  chassis.waitUntilDone();
  arm.setHalfScore(true);
  arm.score();
  pros::delay(700);

  // drive to loader
  chassis.moveToPoint(-51, 45.25, {.voltMax = 100, .voltMin = 10, .exitRange = 1});
  chassis.waitUntilDistance(5);
  arm.setHalfScore(false);
  arm.setTargetPosition(DOWN);
  arm.setGoalScorePosition(LONG_GOAL);
  intake.setDirection(INTAKE);
  chassis.waitUntilDistance(25);
  toggle_loader_piston();
  chassis.waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake from loader
  intake.setDirection(INTAKE);
  chassis.move(65);
  pros::delay(700);
  chassis.move(15);
  pros::delay(200);

  // drive back to goal
  chassis.moveToPoint(-36, 49, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  arm.score();
  pros::delay(600);
  intake.setDirection(OUTTAKE);
  arm.setHalfScore(true);
  arm.score();

  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  intake.move(OFF);
  chassis.move(0);
}