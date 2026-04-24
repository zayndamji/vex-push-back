#include "autons.h"
#include "barc/scorer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::skills() {
  // skills can only happen on RED LEFT
  side = LEFT;
  color = RED;

  // scoring positions
  Pose longGoalTopLeft = {-21, 48};
  Pose longGoalTopRight = {21, 48};
  Pose longGoalBottomLeft = {-21, -48};
  Pose longGoalBottomRight = {21, -48};
  float distanceFromAlignerToCenter = 7.25;
  float mmDistanceBeforeTurnToGoal = 495.0;
  float mmDistanceBeforeTurnToLoader = 600.0;
  float mmDistanceBeforePark = 220.0;

  chassis.getOdometry().setPose({-48 - 7.25f + chassis.getOdometry().getPose().y,
                                 24 - 6.375f - chassis.getOdometry().getPose().x,
                                 90 + chassis.getOdometry().getPose().theta},
                                false);

  wingPiston.setValue(true);

  //
  // PART A: LOADER 1
  //

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 45, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  chassis.turnToHeading(270).waitUntilDone();
  loaderPiston.setValue(true);
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  pros::delay(250);

  // intake blocks from loader
  chassis.move(50);
  pros::delay(700);
  for (int i = 0; i < 2; i++) {
    chassis.move(-30);
    pros::delay(75);
    chassis.move(40);
    pros::delay(200);
  }
  chassis.move(15);
  pros::delay(1250);

  // get ready to go to other side
  chassis.moveDistance(-12, {.forwards = false, .voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);
  pros::delay(600);
  chassis.turnToPoint(-42, 58.5, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
  chassis.moveToPoint(-42, 58.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  // scorer.setIntakeDirection(OFF);
  chassis.turnToHeading(270, {.voltMax = 80}).waitUntilDone();

  // go to other side of long goal
  chassis
      .moveToPoint(36.5, chassis.getOdometry().getPose().y,
                   {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(0).waitUntilDone();

  // move to goal Y using distance sensor
  float diff = frontDistance.get_distance() - mmDistanceBeforeTurnToGoal;
  while (diff < -5) {
    if (fabs(diff) < 40) {
      chassis.move(-10);
    } else {
      chassis.move(-25);
    }
    pros::delay(10);
    diff = frontDistance.get_distance() - mmDistanceBeforeTurnToGoal;
  }
  chassis.move(0);

  // turn towards goal and score
  pros::delay(100);
  chassis.turnToHeading(90).waitUntilDone();
  chassis.move(-60);
  pros::delay(450);
  scorer.setIntakeDirection(INTAKE);
  chassis.move(-15);
  pros::delay(100);
  chassis.move(0);
  scorer.score(127);
  pros::delay(300);
  scorer.score(100);
  pros::delay(1500);

  // reset position
  chassis.move(0);
  pros::delay(200);
  chassis.getOdometry().printPose(false);
  float curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoalTopRight.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoalTopRight.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2),
                                 curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  //
  // PART B: LOADER 2
  //

  // move to loader
  chassis.moveToPoint(45, 47, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToHeading(90).waitUntilDone();
  loaderPiston.setValue(true);
  pros::delay(250);

  // intake blocks from loader
  chassis.move(50);
  pros::delay(700);
  for (int i = 0; i < 2; i++) {
    chassis.move(-30);
    pros::delay(75);
    chassis.move(40);
    pros::delay(200);
  }
  chassis.move(15);
  pros::delay(1250);

  // drive back to goal
  chassis.moveToPoint(36, 47.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);
  pros::delay(200);
  chassis.turnToHeading(90).waitUntilDone();

  // turn towards goal and score
  chassis.move(-50);
  pros::delay(450);
  scorer.setIntakeDirection(INTAKE);
  chassis.move(-15);
  pros::delay(100);
  scorer.score(127);
  pros::delay(150);
  scorer.score(90);
  pros::delay(2200);

  // reset position
  chassis.move(0);
  pros::delay(200);
  chassis.getOdometry().printPose(false);
  curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoalTopRight.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoalTopRight.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2),
                                 curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  //
  // PART C: LOADER 3
  //

  // drive to third loader
  scorer.setIntakeDirection(OUTTAKE);
  chassis.moveDistance(10, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(44.5, -32, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(44.5, -32, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move to loader Y using distance sensor
  scorer.setIntakeDirection(INTAKE);
  pros::delay(100);
  chassis.turnToHeading(181, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  diff = frontDistance.get_distance() - mmDistanceBeforeTurnToLoader;
  while (diff > 5) {
    if (fabs(diff) < 40) {
      chassis.move(10);
    } else {
      chassis.move(25);
    }
    pros::delay(10);
    diff = frontDistance.get_distance() - mmDistanceBeforeTurnToLoader;
  }
  chassis.move(0);

  // turn to loader and intake
  pros::delay(100);
  chassis.turnToHeading(90).waitUntilDone();
  loaderPiston.setValue(true);
  pros::delay(250);

  // intake blocks from loader
  chassis.move(50);
  pros::delay(700);
  for (int i = 0; i < 2; i++) {
    chassis.move(-30);
    pros::delay(75);
    chassis.move(40);
    pros::delay(200);
  }
  chassis.move(15);
  pros::delay(1250);

  // get ready to go to other side
  chassis.moveDistance(-12, {.forwards = false, .voltMax = 50}).waitUntilDone();
  loaderPiston.setValue(false);
  chassis.turnToPoint(42, -58.5, {.forwards = false, .exitRange = 2, .timeout = 1000}).waitUntilDone();
  chassis.moveToPoint(42, -58.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  // scorer.setIntakeDirection(OFF);
  chassis.turnToHeading(90, {.voltMax = 80}).waitUntilDone();

  // go to other side of long goal
  chassis
      .moveToPoint(-41, chassis.getOdometry().getPose().y - 1,
                   {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(180).waitUntilDone();

  // move to goal Y using distance sensor
  mmDistanceBeforeTurnToGoal -= 60;
  diff = frontDistance.get_distance() - mmDistanceBeforeTurnToGoal;
  while (diff < -5) {
    if (fabs(diff) < 30) {
      chassis.move(-10);
    } else {
      chassis.move(-35);
    }
    pros::delay(10);
    diff = frontDistance.get_distance() - mmDistanceBeforeTurnToGoal;
  }
  chassis.move(0);

  // turn towards goal and score
  pros::delay(100);
  chassis.turnToHeading(270).waitUntilDone();
  chassis.move(-60);
  pros::delay(600);
  scorer.setIntakeDirection(INTAKE);
  chassis.move(-15);
  pros::delay(100);
  chassis.move(0);
  scorer.score(127);
  pros::delay(300);
  scorer.score(100);
  pros::delay(1500);

  // reset position
  chassis.move(0);
  pros::delay(100);
  chassis.getOdometry().printPose(false);
  curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoalBottomLeft.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoalBottomLeft.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2),
                                 curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  //
  // PART D: LOADER 4
  //

  // move to loader
  scorer.setIntakeDirection(INTAKE);
  chassis.moveToPoint(-47, -46.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270).waitUntilDone();
  loaderPiston.setValue(true);
  pros::delay(250);

  // intake blocks from loader
  chassis.move(50);
  pros::delay(700);
  for (int i = 0; i < 2; i++) {
    chassis.move(-30);
    pros::delay(75);
    chassis.move(40);
    pros::delay(200);
  }
  chassis.move(15);
  pros::delay(1250);

  // drive back to goal
  chassis.moveToPoint(-36, -47.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);
  pros::delay(600);
  chassis.turnToHeading(270, {.exitRange = 1}).waitUntilDone();

  // turn towards goal and score
  chassis.move(-60);
  pros::delay(450);
  scorer.setIntakeDirection(INTAKE);
  chassis.move(-15);
  pros::delay(100);
  chassis.move(0);
  scorer.score(127);
  pros::delay(150);
  scorer.score(90);
  pros::delay(1500);

  // reset position
  chassis.move(0);
  pros::delay(100);
  chassis.getOdometry().printPose(false);
  curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoalBottomLeft.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoalBottomLeft.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2),
                                 curHeading},
                                true);
  chassis.getOdometry().printPose(false);
  /*
  //
  // PART E: MIDDLE GOAL
  //

  // move and intake first middle cluster
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToPoint(-24, -22, {.voltMin = 30, .exitRange = 3}).waitUntilDone();
  chassis.moveToPoint(-24, -22, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // second middle cluster
  chassis.turnToPoint(-23, 24, {.voltMin = 30, .exitRange = 3}).waitUntilDone();
  chassis.moveToPoint(-23, 24, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move to center goal
  chassis.turnToPoint(-10, 12, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
  scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
  chassis.moveToPoint(-10, 12, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  chassis.move(-20);
  pros::delay(100);

  // turn and score
  chassis.move(0);
  scorer.score(127);
  pros::delay(200);
  scorer.score(75);
  pros::delay(400);
  scorer.score(60);
  pros::delay(600);
  */

  //
  // PART F: PARK
  //
  chassis.move(60);
  pros::delay(250);
  chassis.move(0);
  scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
  chassis.turnToPoint(-63.75, -12, {.voltMax = 80, .voltMin = 2.5, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.moveToPoint(-63.75, -12, {.voltMax = 80, .voltMin = 2.5, .exitRange = 1}).waitUntilDone();
  chassis
      .swingToHeading(0, {.voltMax = 50,
                          .voltMin = 5,
                          .lockedSide = DriveSide::RIGHT,
                          .direction = AngularDirection::CW_CLOCKWISE,
                          .timeout = 750})
      .waitUntilDone();
  pros::delay(100);

  // climb over park
  chassis.move(-40);
  pros::delay(100);
  chassis.move(0);
  scorer.setIntakeDirection(OUTTAKE);
  pros::delay(100);
  chassis.move(75);
  pros::delay(1000);
  chassis.move(0);

  /*
  // go to park zone
  chassis.moveToPoint(-54, 21, {.voltMax = 60, .voltMin = 2.5, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis
      .swingToHeading(180, {.voltMax = 50,
                            .voltMin = 5,
                            .lockedSide = DriveSide::LEFT,
                            .direction = AngularDirection::CCW_COUNTERCLOCKWISE,
                            .timeout = 1250})
      .waitUntilDone();
  scorer.setIntakeDirection(OUTTAKE);
  pros::delay(100);

  // park
  chassis.move(75);
  pros::delay(1000);
  chassis.move(0);

  // move back slightly
  chassis.move(0);
  pros::delay(100);
  chassis.move(-10);
  pros::delay(100);

  // off
  loaderPiston.setValue(false);
  chassis.move(0);
  scorer.setIntakeDirection(OFF);*/
}