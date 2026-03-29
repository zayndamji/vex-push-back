#include "autons.h"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::solo_awp() {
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

  // intake block from partner
  scorer.setIntakeDirection(INTAKE);
  chassis.moveDistance(7, {.voltMax = 60, .voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  pros::delay(100);

  // move to loader
  chassis
      .moveToPoint(chassis.getOdometry().getPose().x - 4, -43.75, {.forwards = false, .voltMin = 50, .exitRange = 15})
      .waitUntilDone();
  chassis
      .moveToPoint(chassis.getOdometry().getPose().x - 5, -43.75,
                   {.forwards = false, .voltMax = 50, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  loaderPiston.setValue(true);
  pros::delay(100);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(40);
  pros::delay(900);
  chassis.move(15);
  pros::delay(350);

  // drive back to goal
  chassis.moveToPoint(-34, -47.5, {.forwards = false, .voltMin = 60, .exitRange = 1, .timeout = 1000}).waitUntilDone();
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
  chassis.turnToPoint(-23.25, -23, {.exitRange = 3}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-23.25, -23, {.voltMax = 70, .voltMin = 35, .exitRange = 11.5}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-23.25, -23, {.voltMax = 35, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);

  // intake 3-block cluster
  chassis.moveToPoint(-21.5, 26, {.voltMax = 90, .voltMin = 40, .exitRange = 20}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-21.5, 26, {.voltMax = 40, .voltMin = 10, .exitRange = 3, .timeout = 1300}).waitUntilDone();
  // pros::delay(100);
  loaderPiston.setValue(false);

  // drive to goal
  chassis.moveToPoint(-36, 47.75, {.voltMax = 60, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  chassis.stop();
  pros::delay(100);
  chassis.turnToHeading(270, {.exitRange = 1, .timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-80);
  pros::delay(600);
  chassis.move(-15);
  scorer.score(90);
  pros::delay(600);

  // drive to loader
  loaderPiston.setValue(true);
  chassis.moveToPoint(-52, 48, {.voltMax = 90, .voltMin = 30, .exitRange = 4}).waitUntilDone();

  // intake from loader
  scorer.setIntakeDirection(INTAKE);
  chassis.move(30);
  pros::delay(800);
  chassis.move(15);
  pros::delay(225);

  // drive to upper center goal
  chassis.move(-25);
  pros::delay(300);
  scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
  scorer.setIntakeDirection(OFF);
  loaderPiston.setValue(false);
  chassis.moveToPoint(-14.25, 12.75, {.forwards = false, .voltMax = 90, .voltMin = 40, .exitRange = 3}).waitUntilDone();

  chassis.move(-35);
  pros::delay(300);
  chassis.move(-15);
  pros::delay(100);
  scorer.setHoodOverrideEnabled(true);
  hoodPiston.setValue(true);
  scorer.score(45);

  // auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  chassis.move(0);
  scorer.setIntakeDirection(OFF);
}