#include "barc/arm.hpp"
#include "barc/intake.hpp"
#include "barc/log.hpp"
#include "barc/util.hpp"
#include "config.hpp"
#include "main.h"
#include "pros/motors.h"

void skills() {
  intake.setUsingVelocity(true);

  // -41, 0, 90 (initial setup)
  // -61.5, 0, 90 (displayed as 0, -20.5, 0 on brain, final position)
  color = RED;
  twoWheelOdometry.setPose({-61.5, 0, 90}, false);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

  // score preload on red alliance stake
  intake.setDirection(FORWARDS);
  pros::delay(400);

  // move towards mobile goal 4
  chassis.moveToPoint(-48, 0, {.exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(0, {.exitRange = 1}).waitUntilDone();

  // clamp onto mobile goal 4
  chassis.moveDistance(-11, {.forwards = false, .voltMin = 50, .exitRange = 2}).waitUntilDone();
  chassis.moveDistance(-9, {.forwards = false, .voltMax = 50, .exitRange = 1}).waitUntilDistance(6);
  toggle_clamp(true);
  chassis.waitUntilDone();

  // intake and score ring 14
  chassis.turnToPoint(-27, -24, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-27, -24, {.exitRange = 3}).waitUntilDone();

  // go to ring on other side
  chassis.moveToPoint(-1, -40, {.voltMin = 127, .exitRange = 8}).waitUntilDone();
  chassis.moveToPoint(20, -45, {.exitRange = 2}).waitUntilDone();
  intake.setUsingVelocity(false);
  arm.setState(LOADING);
  intake.setMaxRPM(450);

  // move back to neutral stake
  chassis.turnToPoint(2, -44, {.forwards = false, .exitRange = 2}).waitUntilDone();
  chassis.moveToPoint(2, -44, {.forwards = false, .exitRange = 1}).waitUntilDone();
  intake.setDirection(STOPPED);
  intake.setMaxRPM(550);
  arm.setState(ABOVE_LOADING);
  intake.setUsingVelocity(true);

  // score on neutral stake
  chassis.turnToHeading(180, {.voltMax = 70}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  while (front_distance.get_distance() > 195) {
    int diff = abs(front_distance.get_distance() - 195);

    if (diff > 40) {
      chassis.move(60);
    } else {
      chassis.move(10);
    }

    logMessage(DEBUG, "front distance: %d\n", front_distance.get_distance());

    pros::delay(10);
  }
  intake.setMaxRPM(550);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);

  arm.setState(SCORING_NEUTRAL);
  for (int i = 0; i < 2; i++) {
    chassis.move(-40, 40);
    pros::delay(150);
    chassis.move(40, -40);
    pros::delay(150);
  }

  // move back
  chassis.moveToPoint(0, -49, {.forwards = false, .exitRange = 2, .angularCorrection = false})
      .waitUntilDone();
  arm.setState(IDLE_DOWN);
  chassis.turnToPoint(-46, -48.5, {.exitRange = 1}).waitUntilDone();
  intake.setMaxRPM(550);
  intake.setDirection(FORWARDS);

  chassis.moveToPoint(-46, -48.5, {.exitRange = 1}).waitUntilDone();
  pros::delay(200);
  chassis.moveToPoint(-56, -48.5, {.voltMax = 40, .exitRange = 2}).waitUntilDone();
  chassis.turnToHeading(135, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(15, {.exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(65, {.exitRange = 4}).waitUntilDone();
  chassis.move(-50);
  pros::delay(400);
  toggle_clamp();
  pros::delay(200);
  intake.setDirection(REVERSE);
  chassis.move(0);
  pros::delay(200);

  // clamp onto mobile goal 3
  chassis.moveToPoint(-48, -27, {.exitRange = 1}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis.turnToHeading(180, {.exitRange = 1}).waitUntilDone();
  //   leftDistanceOdometry.setEnabled(true);
  chassis.moveDistance(-26, {.forwards = false, .voltMin = 35, .exitRange = 6}).waitUntilDone();
  chassis.moveToPoint(-48, 24, {.forwards = false, .voltMax = 35, .exitRange = 1})
      .waitUntilDistance(21);
  toggle_clamp();
  chassis.waitUntilDone();
  //   leftDistanceOdometry.setEnabled(false);

  // intake and score ring 14
  chassis.turnToPoint(-30, 22, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-30, 22, {.exitRange = 3}).waitUntilDone();

  // go to ring on other side
  chassis.moveToPoint(-1, 37.5, {.voltMin = 127, .exitRange = 8}).waitUntilDone();
  chassis.moveToPoint(20, 44.5, {.exitRange = 2}).waitUntilDone();
  arm.setState(LOADING);
  intake.setMaxRPM(450);
  intake.setUsingVelocity(false);

  // move back to neutral stake
  chassis.turnToPoint(2, 40, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(2, 40, {.forwards = false, .exitRange = 2}).waitUntilDone();
  intake.setDirection(STOPPED);
  intake.setMaxRPM(550);
  arm.setState(ABOVE_LOADING);
  intake.setUsingVelocity(true);

  // score on neutral stake
  chassis.turnToHeading(0, {.voltMax = 70}).waitUntilDone();
  intake.setDirection(FORWARDS);
  while (front_distance.get_distance() > 200) {
    int diff = abs(front_distance.get_distance() - 200);

    if (diff > 40) {
      chassis.move(60);
    } else {
      chassis.move(10);
    }

    logMessage(DEBUG, "front distance: %d\n", front_distance.get_distance());

    pros::delay(10);
  }

  intake.setMaxRPM(550);
  arm.setState(SCORING_NEUTRAL);
  for (int i = 0; i < 2; i++) {
    chassis.move(-40, 40);
    pros::delay(150);
    chassis.move(40, -40);
    pros::delay(150);
  }

  // move back
  chassis.moveToPoint(0, 43.5, {.forwards = false, .exitRange = 2, .angularCorrection = false})
      .waitUntilDone();
  arm.setState(IDLE_DOWN);
  chassis.turnToPoint(-46, 43, {.exitRange = 1}).waitUntilDone();
  intake.setMaxRPM(550);
  intake.setDirection(FORWARDS);

  chassis.moveToPoint(-46, 43, {.exitRange = 2}).waitUntilDone();
  pros::delay(200);
  chassis.moveToPoint(-56, 43, {.voltMax = 40, .exitRange = 2}).waitUntilDone();
  chassis.turnToHeading(45, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(15, {.exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(115, {.exitRange = 4}).waitUntilDone();
  chassis.move(-50);
  pros::delay(400);
  toggle_clamp();
  pros::delay(200);
  intake.setDirection(REVERSE);
  chassis.move(0);
  pros::delay(200);

  // go to other side
  chassis.moveToPoint(-1, 38, {.voltMax = 80, .exitRange = 2}).waitUntilDone();
  intake.setDirection(FORWARDS);
  intake.setMaxRPM(450);
  intake.setUsingVelocity(false);
  arm.setState(LOADING);
  chassis.turnToPoint(24, 22, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(24, 22, {.voltMax = 80, .exitRange = 1}).waitUntilDone();

  chassis.turnToPoint(49, -3, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(49, -3, {.forwards = false, .voltMax = 50, .exitRange = 1})
      .waitUntilDistance(10);
  intake.setDirection(STOPPED);
  chassis.waitUntilDone();
  toggle_clamp();
  pros::delay(200);

  chassis.turnToHeading(90, {.voltMax = 80}).waitUntilDone();
  intake.setMaxRPM(550);
  intake.setUsingVelocity(true);
  chassis
      .moveDistance((front_distance.get_distance() - 380) / 25.4,
                    {.voltMax = 60, .voltMin = 10, .exitRange = 1, .angularCorrection = false})
      .waitUntilDone();
  printf("disastasnce: %d\n", front_distance.get_distance());

  while (front_distance.get_distance() > 350) {
    int diff = abs(front_distance.get_distance() - 350);

    if (diff > 60) {
      chassis.move(60);
    } else {
      chassis.move(40);
    }

    printf("disastasnce: %d\n", front_distance.get_distance());

    pros::delay(10);
  }
  printf("disastasnce: %d\n", front_distance.get_distance());

  printf("{%f, %f, %f}\n", twoWheelOdometry.getPose().x, twoWheelOdometry.getPose().y,
         twoWheelOdometry.getPose().theta);
  //   twoWheelOdometry.setPose({66.622f - mmToIn(front_distance.get_distance()),
  //                             twoWheelOdometry.getPose().y, twoWheelOdometry.getPose().theta},
  //                            false);
  printf("{%f, %f, %f}\n", twoWheelOdometry.getPose().x, twoWheelOdometry.getPose().y,
         twoWheelOdometry.getPose().theta);

  chassis.move(0);
  arm.setState(SCORING_ALLIANCE);
  pros::delay(500);
  for (int i = 0; i < 1; i++) {
    chassis.move(-40, 40);
    pros::delay(150);
    chassis.move(40, -40);
    pros::delay(150);
  }

  chassis.moveDistance(-12, {.forwards = false, .exitRange = 2}).waitUntilDone();
  arm.setState(IDLE_DOWN);
  chassis.turnToPoint(48, 42, {.exitRange = 2}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis.moveToPoint(48, 42, {.exitRange = 2}).waitUntilDone();
  chassis.moveDistance(-10, {.forwards = false, .exitRange = 2}).waitUntilDone();

  chassis.turnToPoint(60, 46, {.exitRange = 2}).waitUntilDone();
  chassis.moveToPoint(60, 46, {.exitRange = 2}).waitUntilDone();
  chassis.moveToPoint(34, 28, {.forwards = false, .exitRange = 2}).waitUntilDone();
  pros::delay(100);

  chassis.turnToHeading(225, {.exitRange = 1}).waitUntilDone();
  pros::delay(100);
  intake.setDirection(STOPPED);
  chassis.moveToPoint(2.5, -2.5, {.exitRange = 2});
  chassis.waitUntilDistance(26);
  intake.setDirection(FORWARDS);
  chassis.waitUntilDone();
  pros::delay(800);
  intake.setDirection(STOPPED);

  chassis.turnToPoint(23, -25, {.exitRange = 2}).waitUntilDone();
  chassis.moveToPoint(23, -25, {.voltMin = 127, .exitRange = 5}).waitUntilDone();
  intake.setDirection(FORWARDS);
  pros::delay(200);
  chassis.moveToPoint(45, -45, {.exitRange = 2}).waitUntilDone();
  chassis.moveToPoint(30, -55, {.forwards = false, .exitRange = 2}).waitUntilDone();

  chassis.turnToPoint(45, -62, {.exitRange = 2}).waitUntilDone();
  toggle_doinker();
  chassis.moveToPoint(45, -62, {.exitRange = 2}).waitUntilDone();
  chassis.move(60, -60);
  pros::delay(200);

  // doinker out corner
  chassis.move(70);
  pros::delay(500);
  chassis.turnToHeading(0, {.voltMin = 127, .exitRange = 10, .timeout = 500}).waitUntilDone();

  chassis.turnToHeading(295, {.exitRange = 4}).waitUntilDone();
  toggle_doinker();
  toggle_clamp();
  pros::delay(200);
  chassis.move(-50);
  pros::delay(600);
  intake.setDirection(REVERSE);
  chassis.move(0);
  pros::delay(200);

  chassis.moveDistance(14, {.exitRange = 2}).waitUntilDone();
  intake.setDirection(FORWARDS);
  intake.setColorSortEnabled(false);
  chassis.moveToPoint(58, -5, {.exitRange = 1}).waitUntilDone();

  chassis.turnToPoint(66, 58, {.forwards = false, .exitRange = 2}).waitUntilDone();
  intake.setDirection(STOPPED);
  chassis.moveDistance(-8, {.forwards = false, .voltMin = 30, .exitRange = 2}).waitUntilDone();
  chassis.moveDistance(-19.5, {.forwards = false, .voltMax = 30, .exitRange = 1}).waitUntilDone();
  toggle_clamp();
  intake.setDirection(FORWARDS);
  pros::delay(300);

  chassis.turnToHeading(23, {.exitRange = 1, .timeout = 2000}).waitUntilDone();
  toggle_doinker();
  chassis.move(80);
  pros::delay(800);
  chassis.turnToHeading(270, {.voltMin = 127, .exitRange = 10, .timeout = 500}).waitUntilDone();

  chassis.turnToHeading(220, {.exitRange = 1, .timeout = 600}).waitUntilDone();
  toggle_doinker();
  toggle_clamp();
  intake.setDirection(REVERSE);
  pros::delay(100);
  chassis.move(-50);
  pros::delay(600);
  chassis.move(0);
  pros::delay(200);

  chassis.moveDistance(7, {.voltMax = 40, .voltMin = 40, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(30, 22, {.voltMax = 90, .exitRange = 2}).waitUntilDone();
  pros::delay(100);
  intake.setDirection(REVERSE);
  arm.setState(KNOCKING_OVER);
  chassis.turnToHeading(45, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
  pros::delay(100);

  intake.setDirection(STOPPED);
  chassis.move(-80);
  pros::delay(700);
  arm.setState(barc::IDLE_DOWN);
  chassis.move(0);
  pros::delay(200);
}