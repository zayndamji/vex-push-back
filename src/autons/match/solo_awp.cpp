#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::solo_awp() {
  // scoring positions
  Pose longGoal1 = {-21, 48, 90};
  float distanceFromAlignerToCenter = 8;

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
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 46.5, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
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
  chassis.moveToPoint(-36, 49, {.forwards = false, .voltMax = 80, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(200);
  intake.setDirection(SCORE);
  pros::delay(100);

  // score 4 blocks in the goal
  toggle_loader_piston();
  chassis.move(-20);
  pros::delay(1000);

  // reset position
  chassis.move(0);
  pros::delay(100);
  float curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoal1.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoal1.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2), curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  // intake 3-block cluster
  intake.setDirection(INTAKE);
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-24, 24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 50, .voltMin = 10, .exitRange = 12}).waitUntilDone();
  chassis.moveToPoint(-24, 24, {.voltMax = 25, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);

  // turn and move to goal
  chassis.turnToPoint(-14, 13, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-14, 13, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  chassis.move(-10);
  pros::delay(300);
  toggle_scoring_piston();

  // score in goal
  chassis.move(0);
  pros::delay(700);

  // drive to and intake 3-block cluster
  toggle_scoring_piston();
  chassis.moveDistance(10, {.voltMin = 20, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, -24, {.voltMin = 10, .exitRange = 16}).waitUntilDone();
  chassis.moveToPoint(-24, -24, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // drive to loader
  chassis.turnToPoint(-50, -43, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-50, -43, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake 3 blocks from loader
  intake.setDirection(INTAKE);
  chassis.move(55);
  pros::delay(550);
  chassis.move(0);
  pros::delay(250);

  // drive back to goal
  chassis.moveToPoint(-36, -46, {.forwards = false, .voltMax = 80, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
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