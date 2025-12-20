#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::solo_awp() {
  if (side == RIGHT)
    side = LEFT;

  chassis.getOdometry().setPose({-48 + 7.25f + twoWheelOdometry.getPose().y, -48 + 6.25f - twoWheelOdometry.getPose().x,
                                 90 + twoWheelOdometry.getPose().theta},
                                false);

  // wing up
  toggle_wing_piston1();
  toggle_wing_piston2();

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, -43.5, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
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
  chassis.moveToPoint(-36, chassis.getOdometry().getPose().y, {.forwards = false, .voltMin = 60, .exitRange = 1})
      .waitUntilDone();
  chassis.move(-60);
  pros::delay(200);
  // intake.setDirection(SCORE);
  pros::delay(100);

  // score blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  pros::delay(900);

  // intake 3-block cluster
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-23, -23, {.voltMin = 10, .exitRange = 3}).waitUntilDone();
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-23, -23, {.voltMax = 80, .voltMin = 30, .exitRange = 12}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-23, -23, {.voltMax = 30, .voltMin = 10, .exitRange = 3}).waitUntilDone();
  toggle_loader_piston();

  // intake 3-block cluster
  chassis.moveToPoint(-22, 22.5, {.voltMax = 80, .voltMin = 30, .exitRange = 14}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-22, 22.5, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();

  // turn and move to goal
  chassis.turnToPoint(-12, 9.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-12, 11, {.forwards = false, .voltMin = 60, .exitRange = 1});
  pros::delay(400);
  // intake.setDirection(SCORE_MIDDLE);
  chassis.waitUntilDone();
  toggle_scoring_piston();
  chassis.move(-20);
  pros::delay(300);

  // score in goal
  chassis.move(0);
  pros::delay(700);

  // drive to loader
  chassis.moveToPoint(-46, 46, {.voltMax = 80, .voltMin = 10, .exitRange = 1});
  intake.setDirection(OUTTAKE);
  toggle_scoring_piston();
  pros::delay(100);
  intake.setDirection(OFF);
  chassis.waitUntilDistance(25);
  intake.setDirection(INTAKE);
  toggle_loader_piston();
  chassis.waitUntilDone();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake from loader
  intake.setDirection(INTAKE);
  chassis.move(70);
  pros::delay(500);
  chassis.move(0);
  pros::delay(250);

  // score blocks in goal
  chassis.moveToPoint(-38, chassis.getOdometry().getPose().y, {.forwards = false, .voltMin = 60, .exitRange = 2})
      .waitUntilDone();
  chassis.move(-60);
  pros::delay(300);
  // intake.setDirection(SCORE);
  chassis.move(-40);
  pros::delay(300);
  chassis.move(-20);

  // turn off robot at auton end
  while ((overallStopwatch.get() / 1000.0) < 14.9) {
    pros::delay(10);
  }

  chassis.move(127);
  pros::delay(100);

  intake.move(OFF);
  chassis.move(0);
}