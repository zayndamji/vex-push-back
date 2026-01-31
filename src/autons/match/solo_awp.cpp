#include "autons.h"
#include "barc/intake.hpp"
#include "config.hpp"

using namespace barc;

void auton::solo_awp() {
  // constants
  // Pose longGoalBottomLeft = {-21, -48};
  // float distanceFromAlignerToCenter = 7.25;

  if (side == RIGHT)
    side = LEFT;

  chassis.getOdometry().setPose({-48 + 7.00f + chassis.getOdometry().getPose().y,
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
  chassis.turnToHeading(270).waitUntilDone();

  // intake blocks from loader
  chassis.move(60);
  pros::delay(700);
  chassis.move(15);
  pros::delay(100);

  // drive back to goal
  chassis.moveToPoint(-34, -48, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  toggle_loader_piston();
  // chassis.turnToHeading(270).waitUntilDone();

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

  // reset position
  // chassis.move(0);
  // pros::delay(100);
  // chassis.getOdometry().printPose(false);
  // float curHeading = chassis.getOdometry().getPose(true).theta;
  // curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  // chassis.getOdometry().setPose({longGoalBottomLeft.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
  //                                longGoalBottomLeft.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2),
  //                                curHeading},
  //                               true);
  // chassis.getOdometry().printPose(false);

  // intake 3-block cluster
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  arm.setHalfScore(false);
  arm.setTargetPosition(DOWN);
  // chassis.turnToHeading(0).waitUntilDone();
  // return;
  chassis.turnToPoint(-25.25, -23).waitUntilDone();
  intake.setDirection(INTAKE);
  chassis.moveToPoint(-25.25, -23, {.voltMax = 100, .voltMin = 40, .exitRange = 12}).waitUntilDone();
  intake.setDirection(INTAKE);
  toggle_loader_piston();
  chassis.moveToPoint(-25.25, -23, {.voltMax = 40, .voltMin = 10, .exitRange = 3}).waitUntilDone();
  toggle_loader_piston();

  // chassis.turnToHeading(270).waitUntilDone();
  // chassis.turnToHeading(0).waitUntilDone();
  // return;

  // intake 3-block cluster
  chassis.moveToPoint(-25.5, 26, {.voltMax = 100, .voltMin = 40, .exitRange = 20}).waitUntilDone();
  toggle_loader_piston();
  chassis.moveToPoint(-25.5, 26, {.voltMax = 40, .voltMin = 10, .exitRange = 2, .timeout = 1300}).waitUntilDone();
  pros::delay(100);
  toggle_loader_piston();

  // chassis.turnToHeading(270).waitUntilDone();
  // chassis.turnToHeading(0).waitUntilDone();
  // return;

  // score middle goal
  chassis.turnToPoint(-15, 14, {.forwards = false, .exitRange = 1, .timeout = 700}).waitUntilDone();
  arm.setGoalScorePosition(MIDDLE_GOAL);
  chassis.moveToPoint(-15, 14, {.forwards = false, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  chassis.move(-20);
  arm.setHalfScore(true);
  arm.score();
  pros::delay(600);

  // drive to loader
  arm.setHalfScore(false);
  arm.setTargetPosition(DOWN);
  arm.setGoalScorePosition(LONG_GOAL);
  chassis.moveToPoint(-43, 36, {.voltMax = 90, .voltMin = 50, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-51, 45.75, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.setDirection(INTAKE);
  chassis.turnToHeading(266).waitUntilDone();
  toggle_loader_piston();
  pros::delay(200);

  // intake from loader
  intake.setDirection(INTAKE);
  chassis.move(65);
  pros::delay(700);
  chassis.move(15);
  pros::delay(200);

  // drive back to goal
  chassis
      .moveToPoint(-36, chassis.getOdometry().getPose().y,
                   {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000})
      .waitUntilDone();
  toggle_loader_piston();
  // chassis.turnToHeading(270).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  arm.score(127);

  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  // chassis.move(40);
  // pros::delay(100);

  arm.setTargetPosition(DOWN);
  intake.move(OFF);
  chassis.move(0);
}