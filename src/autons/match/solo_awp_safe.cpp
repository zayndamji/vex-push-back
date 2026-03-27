#include "autons.h"
#include "config.hpp"

using namespace barc;

void auton::solo_awp_safe() {
  // constants
  // Pose longGoalBottomLeft = {-21, -48};
  // float distanceFromAlignerToCenter = 7.25;

  if (side == RIGHT)
    side = LEFT;

  chassis.getOdometry().setPose({-48 - 7.25f + chassis.getOdometry().getPose().y,
                                 -24 + 6.375f - chassis.getOdometry().getPose().x,
                                 90 + chassis.getOdometry().getPose().theta},
                                false);

  // wing up
  wingPiston.setValue(true);
  scorer.setArmTargetGoal(LONG_GOAL);

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, -44.25, {.voltMax = 80, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(40);
  pros::delay(700);
  chassis.move(15);
  pros::delay(350);

  // drive back to goal
  chassis.moveToPoint(-34, -47.75, {.forwards = false, .voltMin = 60, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  loaderPiston.setValue(false);
  // if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
  //   chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  scorer.score(85);
  pros::delay(600);

  // intake 3-block cluster
  chassis.turnToPoint(-23.5, -23, {.exitRange = 3}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-23.5, -23, {.voltMax = 70, .voltMin = 35, .exitRange = 12}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-23.5, -23, {.voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);
  loaderPiston.setValue(false);

  // score into low goal
  chassis.turnToPoint(-13, -14.5, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-13, -14.5, {.voltMin = 20, .exitRange = 3}).waitUntilDone();
  chassis.move(20);
  pros::delay(200);
  scorer.setScorerVoltage(70);
  scorer.setIntakeDirection(OUTTAKE);
  pros::delay(400);
  chassis.move(10);
  pros::delay(400);

  // drive to 3-block cluster
  chassis.moveDistance(-8, {.forwards = false, .voltMin = 15, .exitRange = 2}).waitUntilDone();
  chassis.turnToPoint(-22.25, 25, {.exitRange = 2}).waitUntilDone();
  scorer.setScorerVoltage(127);
  scorer.setIntakeDirection(INTAKE);

  // intake 3-block cluster
  chassis.moveToPoint(-22.25, 25, {.voltMax = 100, .voltMin = 40, .exitRange = 20}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-22.25, 25, {.voltMax = 40, .voltMin = 10, .exitRange = 2, .timeout = 1300}).waitUntilDone();
  pros::delay(100);
  loaderPiston.setValue(false);
  chassis.moveDistance(-6, {.forwards = false, .voltMin = 15, .exitRange = 2}).waitUntilDone();

  // drive to blocks under goal
  chassis.turnToPoint(-7.75, 40, {.voltMin = 15, .exitRange = 2}).waitUntilDone();
  chassis.moveToPoint(-7.75, 40, {.voltMax = 80, .voltMin = 20, .exitRange = 7}).waitUntilDone();
  chassis.moveToPoint(-7.75, 40, {.voltMax = 20, .voltMin = 10, .exitRange = 1});
  chassis.waitUntilDistance(1);
  loaderPiston.setValue(true);
  chassis.waitUntilDone();
  pros::delay(200);
  // chassis.turnToHeading(65, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // drive back and drive forward to get block
  chassis.moveDistance(-10, {.forwards = false, .voltMin = 15, .exitRange = 2});
  chassis.waitUntilDistance(6);
  loaderPiston.setValue(false);
  chassis.waitUntilDone();
  chassis.moveDistance(7, {.voltMin = 15, .exitRange = 2}).waitUntilDone();

  // come back to middle goal and score
  chassis.moveToPoint(-20, 22, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
  chassis.turnToPoint(-13.5, 13.5, {.forwards = false, .voltMin = 15, .exitRange = 2, .timeout = 700}).waitUntilDone();
  chassis.moveToPoint(-13.5, 13.5, {.forwards = false, .voltMin = 15, .exitRange = 2, .timeout = 1000}).waitUntilDone();
  chassis.move(-20);
  pros::delay(300);
  chassis.move(-40);
  scorer.setHoodOverrideEnabled(true);
  hoodPiston.setValue(true);
  scorer.score(45);
  pros::delay(100);
  chassis.move(-15);

  // auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  chassis.move(0);
  scorer.setIntakeDirection(OFF);
}