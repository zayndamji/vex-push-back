#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::elims() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y, 0 - twoWheelOdometry.getPose().x,
                                   90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y, 0 - twoWheelOdometry.getPose().x,
                                   90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-24, 22, {.voltMax = 80, .voltMin = 10, .exitRange = 16}).waitUntilDone();
  chassis.moveToPoint(-24, 22, {.voltMax = 20, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake 2 center blocks
  chassis.moveToPoint(-10, 41, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  chassis.moveDistance(3, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
  pros::delay(200);

  // align to goal
  chassis.moveToPoint(-24, 34, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  if (side == LEFT) {
    chassis.moveToPoint(-38, 46, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-38, 45, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score 6 blocks in the goal
  chassis.move(-80);
  pros::delay(400);
  chassis.move(-40);
  pros::delay(200);
  chassis.move(-25);
  intake.setDirection(SCORE);
  pros::delay(1700);

  // drive to loader
  if (side == LEFT) {
    chassis.moveToPoint(-46, 47, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-46, 47, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  toggle_loader_piston();
  chassis.turnToHeading(270, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // intake 3 blocks from loader
  intake.setDirection(INTAKE);
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(350);

  // drive back to goal
  chassis.moveToPoint(-36, 47.5, {.forwards = false, .voltMax = 80, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.move(-60);
  pros::delay(300);

  // score 3 blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  intake.setDirection(SCORE);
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