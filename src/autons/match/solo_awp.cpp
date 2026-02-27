#include "autons.h"
#include "config.hpp"

using namespace barc;

void auton::solo_awp() {
  // constants
  // Pose longGoalBottomLeft = {-21, -48};
  // float distanceFromAlignerToCenter = 7.25;

  if (side == RIGHT)
    side = LEFT;

  chassis.getOdometry().setPose({-48 + 7.25f + chassis.getOdometry().getPose().y,
                                 -48 + 6.375f - chassis.getOdometry().getPose().x,
                                 90 + chassis.getOdometry().getPose().theta},
                                false);

  // wing up
  wingPiston.setValue(true);
  scorer.setArmTargetGoal(LONG_GOAL);

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, -45, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  scorer.moveArmWithVoltage();
  chassis.turnToHeading(270).waitUntilDone();
  // distanceResetLeft(chassis.getOdometry(), leftDistance);

  // intake blocks from loader
  chassis.move(60);
  pros::delay(700);
  chassis.move(15);
  pros::delay(100);
  // distanceResetLeft(chassis.getOdometry(), leftDistance);
  // distanceResetFront(chassis.getOdometry(), frontDistance);

  // drive back to goal
  chassis.moveToPoint(-34, -47.5, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  loaderPiston.setValue(false);
  // chassis.turnToHeading(270).waitUntilDone();

  // score blocks in the goal
  chassis.move(0);
  pros::delay(200);
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  scorer.score(100);
  pros::delay(600);
  scorer.setIntakeDirection(OUTTAKE);
  scorer.setArmHalfScoreEnabled(true);
  scorer.score();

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

  // distanceResetLeft(chassis.getOdometry(), leftDistance);

  // intake 3-block cluster
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  scorer.setArmHalfScoreEnabled(false);
  scorer.setArmTargetPosition(DOWN);
  // chassis.turnToHeading(0).waitUntilDone();
  // return;
  chassis.turnToPoint(-25.25, -23).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-25.25, -23, {.voltMax = 90, .voltMin = 30, .exitRange = 12}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  loaderPiston.setValue(true);
  chassis.moveToPoint(-25.25, -23, {.voltMax = 30, .voltMin = 10, .exitRange = 3}).waitUntilDone();
  loaderPiston.setValue(false);

  // chassis.turnToHeading(270).waitUntilDone();
  // chassis.turnToHeading(0).waitUntilDone();
  // return;

  // return;

  // intake 3-block cluster
  chassis.moveToPoint(-24, 26, {.voltMax = 90, .voltMin = 35, .exitRange = 20}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-24, 26, {.voltMax = 35, .voltMin = 10, .exitRange = 2, .timeout = 1300}).waitUntilDone();
  pros::delay(100);
  loaderPiston.setValue(false);

  // chassis.turnToHeading(270).waitUntilDone();
  // chassis.turnToHeading(0).waitUntilDone();
  // return;

  // score middle goal
  chassis.turnToPoint(-14, 14, {.forwards = false, .timeout = 700}).waitUntilDone();
  scorer.setArmTargetGoal(MIDDLE_GOAL);
  chassis.moveToPoint(-14, 14, {.forwards = false, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  chassis.move(-20);
  pros::delay(200);
  scorer.setArmHalfScoreEnabled(true);
  scorer.score();
  pros::delay(500);

  // drive to loader
  scorer.setArmHalfScoreEnabled(false);
  scorer.setArmTargetPosition(DOWN);
  scorer.setArmTargetGoal(LONG_GOAL);
  chassis.moveToPoint(-39, 36, {.voltMax = 80, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-49.5, 48, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToHeading(270).waitUntilDone();
  // distanceResetRight(chassis.getOdometry(), rightDistance);
  loaderPiston.setValue(true);
  pros::delay(200);

  // intake from loader
  scorer.setIntakeDirection(INTAKE);
  chassis.move(65);
  pros::delay(700);
  chassis.move(15);
  pros::delay(200);
  // distanceResetRight(chassis.getOdometry(), rightDistance);
  // distanceResetFront(chassis.getOdometry(), frontDistance);

  // drive back to goal
  chassis.moveToPoint(-36, 48, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  loaderPiston.setValue(false);
  // chassis.turnToHeading(270).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  scorer.score(100);

  while ((overallStopwatch.get() / 1000.0) < 14.9) {
    pros::delay(10);
  }

  // distanceResetRight(chassis.getOdometry(), rightDistance);
  chassis.move(40);
  pros::delay(100);

  scorer.setArmTargetPosition(DOWN);
  scorer.setIntakeDirection(OFF);
  scorer.moveArmWithVoltage();
  chassis.move(0);
}