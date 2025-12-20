#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::old_solo_awp() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.25f + twoWheelOdometry.getPose().y,
                                   48 - 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.25f + twoWheelOdometry.getPose().y,
                                   -48 + 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  // wing up
  toggle_wing_piston1();
  toggle_wing_piston2();

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 43.5, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_loader_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(100);

  // drive back to goal
  chassis.moveToPoint(-36, 47, {.forwards = false, .voltMax = 80, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  chassis.move(-60);
  pros::delay(200);
  // intake.setDirection(SCORE);
  pros::delay(100);

  // score 4 blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  pros::delay(1100);

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-24, 23, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 23, {.voltMax = 60, .voltMin = 10, .exitRange = 12}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-24, 23, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();

  // turn and move to goal
  chassis.turnToPoint(-14, 13, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-14, 13, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  // intake.setDirection(SCORE_MIDDLE);
  toggle_scoring_piston();
  chassis.move(-10);
  pros::delay(300);

  // score in goal
  chassis.move(0);
  pros::delay(700);

  // drive to and intake 3-block cluster
  chassis.moveDistance(12, {.voltMin = 20, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-23.5, -22, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_scoring_piston();
  chassis.moveToPoint(-23.5, -22, {.voltMax = 80, .voltMin = 20, .exitRange = 16}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-23.5, -22, {.voltMax = 30, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // align to goal
  chassis.turnToPoint(-46, 47.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-46, 47.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  pros::delay(100);

  // intake 3 blocks from loader
  intake.setDirection(INTAKE);
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(250);

  // drive back to goal
  chassis.moveToPoint(-36, chassis.getOdometry().getPose().y, {.forwards = false, .voltMin = 40, .exitRange = 1})
      .waitUntilDone();
  chassis.move(-60);
  pros::delay(300);

  // score blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  // intake.setDirection(SCORE);
  pros::delay(1600);

  // turn off robot at auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  intake.move(OFF);
  chassis.move(0);
}