#include "autons.h"
#include "barc/arm.hpp"
#include "barc/intake.hpp"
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
  float distanceFromAlignerToCenter = 7.75;
  float mmDistanceBeforeTurnToGoal = 420.0;
  float mmDistanceBeforeTurnToLoader = 575.0;

  chassis.getOdometry().setPose({-48 + 8.00f + twoWheelOdometry.getPose().y, 48 - 6.25f - twoWheelOdometry.getPose().x,
                                 90 + twoWheelOdometry.getPose().theta},
                                false);

  //
  // PART A: LOADER 1
  //

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 43.75, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  intake.move(INTAKE);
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
  chassis.moveDistance(-12, {.forwards = false, .voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  intake.setVoltage(80);
  pros::delay(600);
  // intake.move(OFF);
  chassis.turnToPoint(-42, 58.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-42, 58.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.setVoltage(60);

  // go to other side of long goal
  chassis
      .moveToPoint(36.5, chassis.getOdometry().getPose().y + 1,
                   {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(0, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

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
  chassis.turnToHeading(90, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(500);
  intake.setVoltage(127);
  intake.move(INTAKE);
  arm.score(60);
  chassis.move(-15);
  pros::delay(700);
  arm.setTargetPosition(DOWN);
  pros::delay(500);
  arm.score(110);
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
  arm.setTargetPosition(DOWN);
  intake.move(INTAKE);
  chassis.moveToPoint(47, 48.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(89, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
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
  chassis.moveToPoint(36, 48, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  pros::delay(200);
  chassis.turnToHeading(90, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // turn towards goal and score
  chassis.move(-50);
  pros::delay(500);
  arm.score(60);
  chassis.move(-15);
  pros::delay(1000);
  arm.setTargetPosition(DOWN);
  pros::delay(500);
  arm.score(110);
  pros::delay(500);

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
  arm.setTargetPosition(DOWN);
  chassis.moveDistance(12, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.setDirection(INTAKE);
  chassis.turnToPoint(46, -12, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(46, -12, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);
  chassis.moveToPoint(54, -32, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move to loader Y using distance sensor
  pros::delay(100);
  chassis.turnToHeading(178, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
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
  chassis.turnToHeading(90, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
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
  chassis.moveDistance(-12, {.forwards = false, .voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  intake.setVoltage(60);
  pros::delay(600);
  // intake.move(OFF);
  chassis.turnToPoint(42, -60.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(42, -60.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // go to other side of long goal
  chassis
      .moveToPoint(-38, chassis.getOdometry().getPose().y,
                   {.forwards = false, .voltMax = 100, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  pros::delay(100);
  chassis.turnToHeading(180, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move to goal Y using distance sensor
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
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(600);
  intake.setVoltage(127);
  intake.move(INTAKE);
  arm.score(60);
  chassis.move(-15);
  pros::delay(700);
  arm.setTargetPosition(DOWN);
  pros::delay(500);
  arm.score(110);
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
  arm.setTargetPosition(DOWN);
  intake.move(INTAKE);
  chassis.moveToPoint(-47, -48.5, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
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
  chassis.moveToPoint(-36, -48, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.setVoltage(60);
  toggle_loader_piston();
  pros::delay(600);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // turn towards goal and score
  chassis.move(-50);
  pros::delay(500);
  arm.score(60);
  chassis.move(-15);
  pros::delay(1000);
  arm.setTargetPosition(DOWN);
  pros::delay(500);
  arm.score(110);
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
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.setVoltage(127);
  intake.setDirection(INTAKE);
  chassis.turnToPoint(-22, -22, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-22, -22, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // second middle cluster
  chassis.turnToPoint(-21, 24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-21, 24, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move to center goal
  chassis.turnToPoint(-12, 12, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-12, 12, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // turn and score
  chassis.turnToHeading(315, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  arm.setGoalScorePosition(barc::MIDDLE_GOAL);
  intake.setDirection(INTAKE);
  arm.score(50);
  pros::delay(1000);

  //
  // PART F: PARK
  //

  // go to park zone
  chassis.moveToPoint(-58, 38, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-62, 20, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-62, 20, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(190, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // park
  intake.setDirection(OUTTAKE);
  chassis.move(80);
  pros::delay(1100);

  // move back slightly
  chassis.move(0);
  pros::delay(100);
  chassis.move(-25);
  pros::delay(350);

  // off
  chassis.move(0);
  intake.setDirection(OFF);
}