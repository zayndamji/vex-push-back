#include "autons.h"
#include "barc/intake.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "pros/rtos.hpp"

using namespace barc;

void auton::skills() {
  // scoring positions
  Pose longGoal1 = {21, 48, 270};
  Pose longGoal2 = {-21, -48, 90};
  float distanceFromAlignerToCenter = 8;

  if (side == LEFT) {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                   48 - 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  } else {
    chassis.getOdometry().setPose({-48 + 7.125f + twoWheelOdometry.getPose().y,
                                   -48 + 6.125f - twoWheelOdometry.getPose().x, 90 + twoWheelOdometry.getPose().theta},
                                  false);
  }

  // move to loader
  chassis.moveToPoint(chassis.getOdometry().getPose().x, 46, {.voltMax = 70, .voltMin = 10, .exitRange = 1})
      .waitUntilDone();
  toggle_loader_piston();
  intake.move(INTAKE);
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(50);
  pros::delay(500);
  chassis.move(0);
  pros::delay(1300);

  // drive back to other side of long goal
  chassis.moveToPoint(-24, 38, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
  pros::delay(400);
  toggle_loader_piston();
  chassis.waitUntilDone();

  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(28, chassis.getOdometry().getPose().y + 1, {.forwards = false, .voltMin = 20, .exitRange = 6})
      .waitUntilDone();
  chassis.moveToPoint(39, 51.5, {.forwards = false, .voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // turn towards goal and score
  pros::delay(300);
  chassis.turnToHeading(90, {.voltMax = 50, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(700);
  intake.setDirection(SCORE);
  chassis.move(-20);
  pros::delay(1600);

  // reset position
  chassis.move(0);
  pros::delay(100);
  float curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoal1.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoal1.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2), curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  // move to loader
  intake.move(INTAKE);
  toggle_loader_piston();
  chassis.moveToPoint(46, 48, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(90, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(50);
  pros::delay(500);
  chassis.move(0);
  pros::delay(1300);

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
  chassis.move(50);
  pros::delay(500);
  chassis.move(0);
  pros::delay(1300);

  // drive back to other side of long goal
  chassis.moveToPoint(24, -36.5, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1});
  pros::delay(400);
  toggle_loader_piston();
  chassis.waitUntilDone();

  chassis.turnToHeading(90, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-28, chassis.getOdometry().getPose().y + 1, {.forwards = false, .voltMin = 20, .exitRange = 6})
      .waitUntilDone();
  chassis.moveToPoint(-39, -48, {.forwards = false, .voltMax = 70, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  // turn towards goal and score
  pros::delay(200);
  chassis.turnToHeading(270, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.move(-50);
  pros::delay(700);
  intake.setDirection(SCORE);
  chassis.move(-25);
  pros::delay(1600);

  // reset position
  chassis.move(0);
  pros::delay(100);
  curHeading = chassis.getOdometry().getPose(true).theta;
  curHeading = barc::sanitizeAngle(chassis.getOdometry().getPose(true).theta, true);
  chassis.getOdometry().setPose({longGoal2.x + distanceFromAlignerToCenter * cosf(curHeading - M_PI_2),
                                 longGoal2.y - distanceFromAlignerToCenter * sinf(curHeading - M_PI_2), curHeading},
                                true);
  chassis.getOdometry().printPose(false);

  // move to loader
  intake.move(INTAKE);
  toggle_loader_piston();
  chassis.moveToPoint(-46, -46, {.voltMax = 80, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(270, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // intake blocks from loader
  chassis.move(50);
  pros::delay(500);
  chassis.move(0);
  pros::delay(1300);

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
  pros::delay(2000);

  // reset position
  chassis.move(0);
  pros::delay(100);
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

  // go to park zone
  chassis.moveToPoint(-61, -20, {.voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(0, {.voltMin = 10, .exitRange = 1}).waitUntilDone();

  // park
  intake.setDirection(OUTTAKE);
  chassis.move(80);
  pros::delay(1100);
  chassis.move(0);

  chassis.move(0);
  intake.setDirection(OFF);
}