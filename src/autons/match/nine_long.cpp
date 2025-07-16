#include "autons.h"
#include "config.hpp"

using namespace barc;

void auton::nine_long() {
  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                   48 - 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                   -48 + 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  Pose currPose = chassis.getOdometry().getPose();
  logMessage(DEBUG, "Starting movement to %f, %f, %f\n", currPose.x, currPose.y, currPose.theta);

  // intake 3 blocks
  intake.move(INTAKE);
  chassis.moveToPoint(-38, 16, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-25, 24, {.voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_aligner_piston();

  // move towards 2 center blocks
  chassis.moveToPoint(-13.75, 28, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.swingToHeading(0, {.voltMin = 20, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(6.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(15, {.voltMin = 10, .exitRange = 1, .timeout = 500}).waitUntilDone();

  // go to loader
  chassis.moveToPoint(-20, 24, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-48, 46, {.voltMax = 60, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.moveToPoint(-48, 46, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_intake_piston();
  chassis.turnToHeading(268, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(400);
  chassis.move(0);
  pros::delay(500);

  // move and turn to goal
  if (side == LEFT) {
    chassis.moveToPoint(-37.5, 48, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveToPoint(-37.5, 47.5, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  }
  toggle_intake_piston();
  toggle_aligner_piston();
  chassis.turnToHeading(180, {.voltMax = 60, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(89, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // score blocks in goal
  chassis.move(30);
  pros::delay(300);
  intake.move(SCORE_LONG);
  //   for (int i = 0; i < 2; i++) {
  //     chassis.move(50, -50);
  //     pros::delay(100);
  //     chassis.move(-50, 50);
  //     pros::delay(100);
  //   }
  chassis.move(10);
  pros::delay(1500);

  // stop robot (continue scoring blocks)
  chassis.move(0);

  // anti-jam
  intake.move(ANTI_JAM_LONG);
  pros::delay(300);
  intake.move(SCORE_LONG);

  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  intake.move(OFF);
}