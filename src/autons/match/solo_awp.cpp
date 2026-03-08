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
  chassis.move(45);
  pros::delay(700);
  chassis.move(15);
  pros::delay(375);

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
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 2}).waitUntilDone();
  chassis.turnToPoint(-23.75, -23, {.exitRange = 3}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-23.75, -23, {.voltMax = 70, .voltMin = 35, .exitRange = 13.5}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-23.75, -23, {.voltMax = 35, .voltMin = 10, .exitRange = 3}).waitUntilDone();
  loaderPiston.setValue(false);

  // intake 3-block cluster
  chassis.moveToPoint(-22.75, 26, {.voltMax = 90, .voltMin = 40, .exitRange = 20}).waitUntilDone();
  loaderPiston.setValue(true);
  chassis.moveToPoint(-22.75, 26, {.voltMax = 40, .voltMin = 10, .exitRange = 2, .timeout = 1300}).waitUntilDone();
  pros::delay(100);
  loaderPiston.setValue(false);

  // drive to goal
  chassis.turnToPoint(-36, 48, {.exitRange = 2}).waitUntilDone();
  chassis.moveToPoint(-36, 48, {.voltMax = 70, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  chassis.stop();
  pros::delay(100);
  chassis.turnToHeading(272, {.exitRange = 1, .timeout = 500}).waitUntilDone();

  // score blocks in the goal
  chassis.move(-60);
  pros::delay(600);
  chassis.move(-15);
  scorer.score(90);
  pros::delay(600);

  // drive to loader
  loaderPiston.setValue(true);
  PID curvePIDLoader{2.0, 0, 10};
  chassis.moveToPoint(-48, 48.25, {.voltMin = 40, .exitRange = 4, .curvePID = &curvePIDLoader}).waitUntilDone();

  // intake from loader
  scorer.setIntakeDirection(INTAKE);
  chassis.move(50);
  pros::delay(700);
  chassis.move(15);
  pros::delay(225);
  
  // drive to upper center goal
  chassis.move(-25);
  pros::delay(300);
  scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
  scorer.setIntakeDirection(OFF);
  loaderPiston.setValue(false);
  chassis.moveToPoint(-15, 12.75, {.forwards = false, .voltMax = 80, .voltMin = 40, .exitRange = 3}).waitUntilDone();
  
  chassis.move(-35);
  pros::delay(300);
  chassis.move(-15);
  pros::delay(100);
  scorer.score(100);
  pros::delay(200);
  scorer.score(55);
  pros::delay(300);

  // auton end
  while ((overallStopwatch.get() / 1000.0) < 15) {
    pros::delay(10);
  }

  chassis.move(0);
  scorer.setIntakeDirection(OFF);
}