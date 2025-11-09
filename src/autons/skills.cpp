#include "autons.h"
#include "barc/intake.hpp"
#include "barc/log.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::skills() {
  // scoring positions
  Pose longGoal1 = {21, 47.5, 270};
  Pose longGoal2 = {-21, -47.5, 90};
  float distanceFromAlignerToCenter = 8;

  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.25f + twoWheelOdometry.getPose().y,
                                   48 - 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.25f + twoWheelOdometry.getPose().y,
                                   -48 + 6.25f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  //
  // PART A: LOADER 1
  //

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 43.25, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_loader_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(1100);

  // drive back to other side of long goal
  chassis.moveToPoint(-24, 36, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
  pros::delay(400);
  toggle_loader_piston();
  chassis.waitUntilDone();

  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(28, chassis.getOdometry().getPose().y, {.forwards = false, .voltMin = 20, .exitRange = 6})
      .waitUntilDone();
  chassis.moveToPoint(39, 47, {.forwards = false, .voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // turn towards goal and score
  pros::delay(300);
  chassis.turnToHeading(90, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(700);
  intake.setDirection(SCORE);
  chassis.move(-20);
  pros::delay(2000);

  // reset position
  chassis.move(0);
  pros::delay(100);
  logMessage(barc::DEBUG, "\n\n\nResetting pose after first score.\n");
  chassis.getOdometry().printPose(false);
  float curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoal1.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoal1.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2), curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  //
  // PART B: LOADER 2
  //

  // move to loader
  intake.move(INTAKE);
  toggle_loader_piston();
  chassis.moveToPoint(46, 46.5, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(1100);

  // drive back to other side of long goal
  chassis.moveToPoint(39, 48, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
  pros::delay(400);
  toggle_loader_piston();
  chassis.waitUntilDone();

  // turn towards goal and score
  chassis.turnToHeading(90, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(700);
  intake.setDirection(SCORE);
  chassis.move(-20);
  pros::delay(2000);

  // reset position
  chassis.move(0);
  pros::delay(100);
  logMessage(barc::DEBUG, "\n\n\nResetting pose after second score.\n");
  chassis.getOdometry().printPose(false);
  curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoal1.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoal1.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2), curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  // push blocks slightly
  chassis.move(50);
  pros::delay(200);
  chassis.move(0);
  pros::delay(100);
  chassis.move(-25);
  pros::delay(350);

  //
  // PART C: LOADER 3
  //

  // drive to third loader
  chassis.moveDistance(12, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.setDirection(INTAKE);
  chassis.turnToPoint(46, -46, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(46, -46, {.voltMax = 80, .voltMin = 25, .exitRange = 18}).waitUntilDone();
  chassis.moveToPoint(46, -46, {.voltMax = 25, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  toggle_loader_piston();
  pros::delay(200);

  // intake blocks from loader
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(1100);

  // drive back to other side of long goal
  chassis.moveToPoint(24, -33.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
  pros::delay(400);
  toggle_loader_piston();
  chassis.waitUntilDone();

  chassis.turnToHeading(90, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-30, chassis.getOdometry().getPose().y, {.forwards = false, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  chassis.moveToPoint(-39, -46.5, {.forwards = false, .voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // turn towards goal and score
  pros::delay(200);
  chassis.turnToHeading(270, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(700);
  intake.setDirection(SCORE);
  chassis.move(-15);
  pros::delay(2000);

  // reset position
  chassis.move(0);
  pros::delay(100);
  logMessage(barc::DEBUG, "\n\n\nResetting pose after third score.\n");
  chassis.getOdometry().printPose(false);
  curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoal2.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoal2.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2), curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  //
  // PART D: LOADER 4
  //

  // move to loader
  intake.move(INTAKE);
  toggle_loader_piston();
  chassis.moveToPoint(-46, -46, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(55);
  pros::delay(700);
  chassis.move(15);
  pros::delay(1400);

  // drive back to long goal
  chassis.moveToPoint(-39, -48, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
  pros::delay(400);
  toggle_loader_piston();
  chassis.waitUntilDone();

  // turn towards goal and score
  chassis.turnToHeading(270, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(700);
  intake.setDirection(SCORE);
  chassis.move(-25);
  pros::delay(2200);

  // reset position
  chassis.move(0);
  pros::delay(100);
  logMessage(barc::DEBUG, "\n\n\nResetting pose after fourth score.\n");
  chassis.getOdometry().printPose(false);
  curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoal2.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoal2.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2), curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  // push blocks slightly
  chassis.move(50);
  pros::delay(200);
  chassis.move(0);
  pros::delay(100);
  chassis.move(-25);
  pros::delay(350);

  //
  // PART E: MIDDLE GOAL
  //

  // move and intake first middle cluster
  chassis.moveDistance(8, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.setDirection(INTAKE);
  chassis.turnToPoint(-22, -22, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-22, -22, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // second middle cluster
  chassis.turnToPoint(-20, 24, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-20, 24, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // move to center goal
  chassis.turnToPoint(-9, 8, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-9, 8, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  // turn and score
  chassis.turnToHeading(315, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(-20);
  pros::delay(300);
  toggle_scoring_piston();
  intake.setDirection(barc::SCORE_MIDDLE);
  pros::delay(4000);

  //
  // PART F: PARK
  //

  // go to park zone
  chassis.moveToPoint(-55, 20, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(200, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // park
  intake.setDirection(OUTTAKE);
  chassis.move(80);
  pros::delay(1250);

  // move back slightly
  chassis.move(0);
  pros::delay(100);
  chassis.move(-25);
  pros::delay(600);

  // off
  chassis.move(0);
  intake.setDirection(OFF);
}