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
  chassis.moveToPoint(chassis.getOdometry().getPose().x, -44.25, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToHeading(270).waitUntilDone();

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
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 2}).waitUntilDone();
  chassis.turnToPoint(-22.75, -23, {.exitRange = 3}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-22.75, -23, {.voltMax = 70, .voltMin = 35, .exitRange = 13.5}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-23.25, -23, {.voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);
  loaderPiston.setValue(false);

  // score into low goal
  chassis.moveToPoint(-12.5, -14, {.voltMin = 25, .exitRange = 3}).waitUntilDone();
  scorer.setScorerVoltage(70);
  scorer.setIntakeDirection(OUTTAKE);
  chassis.move(30);
  pros::delay(600);
  chassis.move(10);
  pros::delay(200);

  // drive to 3-block cluster
  chassis.moveDistance(-8, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-22.25, 26, {.exitRange = 2}).waitUntilDone();
  scorer.setScorerVoltage(127);
  scorer.setIntakeDirection(INTAKE);

  // intake 3-block cluster
  chassis.moveToPoint(-22.25, 26, {.voltMax = 90, .voltMin = 40, .exitRange = 20}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-22.25, 26, {.voltMax = 40, .voltMin = 10, .exitRange = 2, .timeout = 1300}).waitUntilDone();
  pros::delay(100);
  loaderPiston.setValue(false);

  // intake blocks under goal
  chassis.turnToPoint(-8, 26, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-8, 28, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(10, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(8, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);

  // come back to middle goal
  chassis.moveToPoint(-20, 20, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // score into high goal
  scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
  chassis.turnToPoint(-12, 13, {.forwards = false, .voltMin = 10, .exitRange = 5, .timeout = 700}).waitUntilDone();
  chassis.moveToPoint(-12, 13, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  chassis.move(-10);
  pros::delay(500);
  chassis.move(-40);
  scorer.score(70);
  pros::delay(100);
  scorer.score(45);
  pros::delay(100);
  chassis.move(-15);
  pros::delay(800);

  // auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  chassis.move(0);
  scorer.setIntakeDirection(OFF);
}