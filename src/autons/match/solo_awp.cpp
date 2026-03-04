#include "autons.h"
#include "config.hpp"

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

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, -43.75, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToHeading(270).waitUntilDone();

  // intake blocks from loader
  chassis.move(70);
  pros::delay(700);
  chassis.move(15);
  pros::delay(400);

  // drive back to goal
  chassis.moveToPoint(-34, -47.5, {.forwards = false, .voltMin = 60, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  loaderPiston.setValue(false);
  // if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
  //   chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(300);
  chassis.move(-15);
  scorer.score(78);
  pros::delay(600);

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
  chassis.turnToPoint(-23.5, -23).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-23.5, -23, {.voltMax = 90, .voltMin = 30, .exitRange = 12}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-23.5, -23, {.voltMax = 30, .voltMin = 10, .exitRange = 3}).waitUntilDone();
  loaderPiston.setValue(false);

  // intake 3-block cluster
  chassis.moveToPoint(-22.75, 26, {.voltMax = 90, .voltMin = 35, .exitRange = 20}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-22.75, 26, {.voltMax = 35, .voltMin = 10, .exitRange = 2, .timeout = 1300}).waitUntilDone();
  pros::delay(100);
  loaderPiston.setValue(false);

  // drive to goal
  chassis.moveToPoint(-38, 48, {.voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  loaderPiston.setValue(false);
  if ((reduce_negative_180_to_180(chassis.getOdometry().getPose(false).theta) - (-90)) > 1)
    chassis.turnToHeading(270, {.timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(400);
  chassis.move(-15);
  scorer.score(78);
  pros::delay(600);

  // drive to loader
  loaderPiston.setValue(true);
  chassis.moveToPoint(-48, 48, {.voltMin = 40, .exitRange = 3}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);

  // intake from loader
  chassis.move(40);
  pros::delay(600);
  chassis.move(15);
  pros::delay(350);
  
  // drive to upper center goal
  chassis.move(-30);
  pros::delay(300);
  scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
  chassis.moveToPoint(-15.5, 14, {.forwards = false, .voltMax = 80, .voltMin = 30, .exitRange = 1}).waitUntilDone();
  
  chassis.move(-30);
  pros::delay(500);
  scorer.score(45);
  pros::delay(500);

  // drive forward at auton end
  while ((overallStopwatch.get() / 1000.0) < 14.9) {
    pros::delay(10);
  }

  chassis.move(40);
  pros::delay(100);
}