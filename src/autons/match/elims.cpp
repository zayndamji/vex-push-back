#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::elims() {
  chassis.getOdometry().printPose();

  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.125f + chassis.getOdometry().getPose().y,
                                   48 - 6.125f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.125f + chassis.getOdometry().getPose().y,
                                   -48 + 6.125f - chassis.getOdometry().getPose().x,
                                   90 + chassis.getOdometry().getPose().theta},
                                  false);
  }

  chassis.getOdometry().printPose();

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-24, 24, {.voltMax = 80, .voltMin = 10, .exitRange = 16}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 20, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake 2 center blocks
  chassis.moveToPoint(-8, 43, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  chassis.moveDistance(4, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();
  pros::delay(300);

  // align to goal
  chassis.moveToPoint(-24, 36, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  // toggle_loader_piston();
  chassis.moveToPoint(-38, 47, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 2}).waitUntilDone();

  // score 6 blocks in the goal
  chassis.move(-80);
  pros::delay(400);
  chassis.move(-40);
  pros::delay(200);
  chassis.move(-20);
  intake.setDirection(SCORE);
  pros::delay(1500);

  // drive to loader
  chassis.moveToPoint(-44, 47, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake 3 blocks from loader
  intake.setDirection(INTAKE);
  chassis.move(50);
  pros::delay(600);
  chassis.move(0);
  pros::delay(250);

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