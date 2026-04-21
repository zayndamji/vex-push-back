#include "autons.h"
#include "barc/scorer.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::skills() {
  scorer.setAutoIntake(false);
  scorer.setAutoOuttake(true);

  // skills can only happen on RED LEFT
  side = LEFT;
  color = RED;

  // scoring positions
  Pose longGoalTopLeft = {-21, 48};
  Pose longGoalTopRight = {21, 48};
  Pose longGoalBottomLeft = {-21, -48};
  Pose longGoalBottomRight = {21, -48};
  float distanceFromAlignerToCenter = 7.25;
  float mmDistanceBeforeTurnToGoal = 435.0;
  float mmDistanceBeforeTurnToLoader = 520.0;
  float mmDistanceBeforePark = 210.0;

  chassis.getOdometry().setPose({-48 + 7.00f + twoWheelOdometry.getPose().y, 48 - 6.25f - twoWheelOdometry.getPose().x,
                                 90 + twoWheelOdometry.getPose().theta},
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
  pros::delay(200);

  // intake blocks from loader
  chassis.move(60);
  pros::delay(700);
  chassis.move(15);
  pros::delay(1000);
  chassis.move(-20);
  pros::delay(200);
  chassis.move(25);
  pros::delay(500);

  // get ready to go to other side
  chassis.moveDistance(-12, {.forwards = false, .voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(80);
  pros::delay(600);
  scorer.setIntakeDirection(OFF);
  chassis.turnToPoint(-42, 59, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
  chassis.moveToPoint(-42, 59, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 80}).waitUntilDone();
  // intake.setVoltage(60);

  // go to other side of long goal
  chassis
      .moveToPoint(36.5, chassis.getOdometry().getPose().y + 3,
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
  chassis.move(-50);
  pros::delay(500);
  scorer.setIntakeVoltage(127);
  scorer.setIntakeDirection(INTAKE);
  scorer.score(75);
  chassis.move(-15);
  pros::delay(1200);
  scorer.setArmTargetPosition(DOWN);
  pros::delay(500);
  scorer.score(110);
  pros::delay(600);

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
  scorer.setArmTargetPosition(DOWN);
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.moveToPoint(45, 47.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90).waitUntilDone();
  loaderPiston.setValue(true);
  pros::delay(200);

  // intake blocks from loader
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(1000);
  chassis.move(-20);
  pros::delay(200);
  chassis.move(25);
  pros::delay(500);

  // drive back to goal
  chassis.moveToPoint(36, 47.75, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  loaderPiston.setValue(false);
  pros::delay(200);
  chassis.turnToHeading(90).waitUntilDone();

  // turn towards goal and score
  chassis.move(-50);
  pros::delay(500);
  scorer.score(55);
  chassis.move(-15);
  pros::delay(1200);
  scorer.setArmTargetPosition(DOWN);
  pros::delay(500);
  scorer.score(127);
  pros::delay(500);

  // reset position
  // chassis.move(0);
  // pros::delay(200);
  // chassis.getOdometry().printPose(false);
  // curHeading = chassis.getOdometry().getPose(true).theta;
  // curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  // chassis.getOdometry().setPose({longGoalTopRight.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
  //                                longGoalTopRight.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2),
  //                                curHeading},
  //                               true);
  // chassis.getOdometry().printPose(false);

  //
  // PART C: LOADER 3
  //

  // drive to third loader
  scorer.setArmTargetPosition(DOWN);
  scorer.setIntakeDirection(OUTTAKE);
  scorer.setIntakeVoltage(127);
  chassis.moveDistance(12, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  // scorer.setIntakeDirection(INTAKE);
  chassis.turnToPoint(42.5, -12, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(42.5, -12, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.moveToPoint(49.5, -32, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move to loader Y using distance sensor
  scorer.setIntakeDirection(INTAKE);
  pros::delay(100);
  chassis.turnToHeading(180, {.voltMax = 60}).waitUntilDone();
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
  pros::delay(200);

  // intake blocks from loader
  chassis.move(65);
  pros::delay(700);
  chassis.move(15);
  pros::delay(1000);
  chassis.move(-20);
  pros::delay(200);
  chassis.move(25);
  pros::delay(500);

  // get ready to go to other side
  chassis.moveDistance(-12, {.forwards = false, .voltMax = 50}).waitUntilDone();
  loaderPiston.setValue(false);
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(60);
  pros::delay(600);
  scorer.setIntakeDirection(OFF);
  chassis.turnToPoint(42, -58.75, {.forwards = false, .exitRange = 2, .timeout = 1000}).waitUntilDone();
  chassis.moveToPoint(42, -58.75, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(85, {.voltMax = 80}).waitUntilDone();

  // go to other side of long goal
  chassis
      .moveToPoint(-35.5, chassis.getOdometry().getPose().y + 1,
                   {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(180).waitUntilDone();

  // move to goal Y using distance sensor
  mmDistanceBeforeTurnToGoal -= 40;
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
  chassis.move(-50);
  pros::delay(700);
  scorer.setIntakeVoltage(127);
  scorer.setIntakeDirection(INTAKE);
  scorer.score(70);
  chassis.move(-15);
  pros::delay(1100);
  scorer.setArmTargetPosition(DOWN);
  pros::delay(500);
  scorer.score(110);
  pros::delay(600);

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
  scorer.setArmTargetPosition(DOWN);
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(127);
  chassis.moveToPoint(-47, -47.75, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270).waitUntilDone();
  loaderPiston.setValue(true);
  pros::delay(200);

  // intake blocks from loader
  chassis.move(65);
  pros::delay(700);
  chassis.move(15);
  pros::delay(1000);
  chassis.move(-20);
  pros::delay(200);
  chassis.move(25);
  pros::delay(500);

  // drive back to goal
  chassis.moveToPoint(-36, -47.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  scorer.setIntakeDirection(INTAKE);
  scorer.setIntakeVoltage(60);
  loaderPiston.setValue(false);
  pros::delay(600);
  // scorer.setIntakeDirection(OFF);
  chassis.turnToHeading(270, {.exitRange = 1}).waitUntilDone();

  // turn towards goal and score
  chassis.move(-50);
  pros::delay(500);
  scorer.score(55);
  chassis.move(-15);
  pros::delay(1200);
  scorer.setArmTargetPosition(DOWN);
  pros::delay(500);
  scorer.score(127);
  pros::delay(500);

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
  // PART E: MIDDLE GOAL
  //

  // move and intake first middle cluster
  scorer.setArmTargetPosition(DOWN);
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  scorer.setIntakeVoltage(127);
  scorer.setIntakeDirection(INTAKE);
  chassis.turnToPoint(-24, -22).waitUntilDone();
  chassis.moveToPoint(-24, -22, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // second middle cluster
  chassis.turnToPoint(-24.5, 24, {.exitRange = 3}).waitUntilDone();
  chassis.moveToPoint(-24.5, 24, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move to center goal
  chassis.turnToPoint(-12, 12, {.forwards = false, .exitRange = 1.5}).waitUntilDone();
  scorer.setArmTargetGoal(barc::MIDDLE_GOAL);
  chassis.moveToPoint(-12, 12, {.forwards = false, .voltMin = 10, .exitRange = 1, .timeout = 1000}).waitUntilDone();
  chassis.move(-20);
  pros::delay(100);

  // turn and score
  chassis.move(0);
  scorer.setIntakeDirection(INTAKE);
  scorer.score(50);
  pros::delay(1000);

  //
  // PART F: PARK
  //

  // go to park zone
  chassis.moveToPoint(-58, 20, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270).waitUntilDone();

  // move to park Y using distance sensor
  diff = frontDistance.get_distance() - mmDistanceBeforePark;
  while (diff > 5) {
    if (fabs(diff) < 30) {
      chassis.move(10);
    } else {
      chassis.move(35);
    }
    pros::delay(10);
    diff = frontDistance.get_distance() - mmDistanceBeforePark;
  }
  chassis.move(0);

  chassis.turnToHeading(190, {.voltMax = 60}).waitUntilDone();

  // park
  scorer.setIntakeDirection(OUTTAKE);
  scorer.setIntakeVoltage(127);
  chassis.move(80);
  pros::delay(1250);

  // move back slightly
  chassis.move(0);
  pros::delay(100);
  chassis.move(-10);
  pros::delay(100);

  // off
  chassis.move(0);
  scorer.setIntakeDirection(OFF);
}