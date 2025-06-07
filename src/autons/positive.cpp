#include "barc/arm.hpp"
#include "barc/exitCondition.hpp"
#include "barc/intake.hpp"
#include "config.hpp"
#include "main.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"

void positive_safe_elims_red() {
  // -24 - 24 - 7 X, -24 + 7 Y, 90 deg
  if (color == RED) {
    // -5.5 X, 1.0 Y, 0 deg
    twoWheelOdometry.setPose({-48 - 7 + twoWheelOdometry.getPose().y,
                              -24 + 7 - twoWheelOdometry.getPose().x,
                              90 + twoWheelOdometry.getPose().theta},
                             false);
  } else {
    // 5.5 X, 1.0 Y, 0 deg
    twoWheelOdometry.setPose({48 + 7 - twoWheelOdometry.getPose().y,
                              -24 + 7 + twoWheelOdometry.getPose().x,
                              270 + twoWheelOdometry.getPose().theta},
                             false);
  }

  chassis.moveDistance(39.5, {.exitRange = 2}).waitUntilDone();
  chassis.turnToHeading(36.5, {.exitRange = 2}).waitUntilDone();
  toggle_doinker();
  chassis.moveDistance(3, {.exitRange = 1}).waitUntilDone();

  // chassis.turnToHeading(340, {.voltMin = 30, .exitRange = 2, .timeout = 400}).waitUntilDone();
  // chassis.turnToHeading(40, {.exitRange = 1, .timeout = 400}).waitUntilDone();

  chassis.moveToPoint(-23, -26, {.forwards = false, .voltMax = 60, .voltMin = 30, .exitRange = 1});
  chassis.waitUntilDistance(10);
  toggle_clamp();
  chassis.waitUntilDone();
  // chassis.moveDistance(-6, {.forwards = false, .exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(315, {.voltMin = 80, .exitRange = 3}).waitUntilDone();
  chassis.turnToHeading(212, {.exitRange = 1}).waitUntilDone();
  intake.setDirection(barc::FORWARDS);
  toggle_doinker();
  pros::delay(200);
  chassis.turnToPoint(-49, -50, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-49, -50, {.exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(225, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(10, {.exitRange = 1}).waitUntilDone();

  pros::delay(200);

  intake.setDirection(REVERSE);
  chassis.move(40);
  pros::delay(800);
  intake.setDirection(FORWARDS);
  pros::delay(600);
  chassis.moveDistance(-16, {.forwards = false, .exitRange = 1}).waitUntilDone();

  chassis.moveDistance(12, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-10, {.forwards = false, .exitRange = 1}).waitUntilDone();

  chassis.turnToPoint(-23, -50, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-23, -50, {.exitRange = 1});
  chassis.waitUntilDistance(6);
  // toggle_clamp();
  arm.setState(LOADING);
  chassis.waitUntilDone();

  chassis.turnToPoint(-15, -57, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-15, -57, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
  intake.setDirection(STOPPED);

  if (withAllianceStake && intake.last_detected_color == RED) {
    chassis.turnToHeading(137, {.exitRange = 1}).waitUntilDone();
    chassis.moveDistance(8, {.voltMax = 35, .exitRange = 1, .timeout = 500}).waitUntilDone();
    // chassis.move(35);
    // pros::delay(400);
    arm.setState(TOP_OF_NEUTRAL);
    // pros::delay(300);
    chassis.move(0);
  }

  if (intake.last_detected_color == BLUE) {
    arm.setState(LOADING);
    intake.setDirection(REVERSE);
  }

  pros::delay(1000);
  intake.setDirection(STOPPED);
}

void positive_safe_elims_blue() {
  // -24 - 24 - 7 X, -24 + 7 Y, 90 deg
  // 4.5 X, 1.0 Y, 0 deg
  twoWheelOdometry.setPose({48 + 7 - twoWheelOdometry.getPose().y,
                            -24 + 7 + twoWheelOdometry.getPose().x,
                            270 + twoWheelOdometry.getPose().theta},
                           false);

  chassis.moveDistance(35, {.voltMin = 40, .exitRange = 2, .angularCorrection = false})
      .waitUntilDone();
  chassis.moveDistance(4, {.voltMax = 40, .exitRange = 1, .angularCorrection = false})
      .waitUntilDone();
  chassis.turnToHeading(67, {.voltMin = 25, .exitRange = 2}).waitUntilDone();
  chassis.moveDistance(8, {.exitRange = 1});
  pros::delay(250);
  toggle_doinker();
  chassis.waitUntilDone();

  chassis.turnToHeading(45, {.exitRange = 1, .timeout = 400}).waitUntilDone();
  chassis.moveToPoint(-23, -26, {.forwards = false, .voltMax = 60, .voltMin = 30, .exitRange = 1});
  chassis.waitUntilDistance(13);
  toggle_clamp();
  chassis.waitUntilDone();
  // chassis.moveDistance(-6, {.forwards = false, .exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(315, {.voltMin = 80, .exitRange = 3}).waitUntilDone();
  chassis.turnToHeading(248, {.exitRange = 1}).waitUntilDone();
  intake.setDirection(barc::FORWARDS);
  toggle_doinker();
  pros::delay(200);
  chassis.turnToPoint(-48, -47, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-48, -47, {.exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(225, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(13, {.exitRange = 1}).waitUntilDone();
  pros::delay(200);

  intake.setDirection(REVERSE);
  chassis.move(40);
  pros::delay(800);
  intake.setDirection(FORWARDS);
  pros::delay(600);
  chassis.moveDistance(-16, {.forwards = false, .exitRange = 1}).waitUntilDone();

  chassis.moveDistance(12, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-10, {.forwards = false, .exitRange = 1}).waitUntilDone();

  chassis.turnToPoint(-23, -50, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-23, -50, {.exitRange = 1});
  chassis.waitUntilDistance(6);
  // toggle_clamp();
  arm.setState(LOADING);
  chassis.waitUntilDone();

  chassis.turnToPoint(-15, -57, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-15, -57, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
  intake.setDirection(STOPPED);

  if (withAllianceStake && intake.last_detected_color == BLUE) {
    chassis.turnToHeading(130, {.exitRange = 1}).waitUntilDone();
    chassis.moveDistance(7.5, {.voltMax = 50, .exitRange = 1, .timeout = 500}).waitUntilDone();
    // chassis.move(35);
    // pros::delay(400);
    arm.setState(TOP_OF_NEUTRAL);
    // pros::delay(300);
    chassis.move(0);
  }

  if (intake.last_detected_color == RED) {
    arm.setState(LOADING);
    intake.setDirection(REVERSE);
  }

  pros::delay(1000);
  intake.setDirection(STOPPED);
}

void positive_safe_elims_old() {
  // -24 - 24 - 7 X, -24 + 2 Y, 270 deg
  twoWheelOdometry.setPose({-48 - 7, -24 + 2, 270 + twoWheelOdometry.getPose().theta}, false);
  arm.setState(IDLE_DOWN);

  chassis.moveToPoint(-34, -22, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, -22, {.forwards = false, .voltMax = 60, .exitRange = 1});
  chassis.waitUntilDistance(8);
  toggle_clamp();
  chassis.waitUntilDone();

  chassis.turnToPoint(-4, 0, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(13, {.exitRange = 1}).waitUntilDone();
  toggle_doinker();
  pros::delay(300);

  chassis.moveDistance(-21, {.forwards = false, .exitRange = 1}).waitUntilDone();
  toggle_doinker();
  pros::delay(100);
  chassis.turnToHeading(48, {.exitRange = 1}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis.moveDistance(11, {.exitRange = 1}).waitUntilDone();

  chassis.turnToPoint(-24, -47, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, -47, {.exitRange = 1}).waitUntilDone();

  chassis.turnToPoint(-48, -52, {.exitRange = 1}).waitUntilDone();
  // toggle_yoinker();
  chassis.moveToPoint(-48, -52, {.exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(225, {.exitRange = 1}).waitUntilDone();
  pros::delay(200);
  chassis.moveDistance(9, {.exitRange = 1}).waitUntilDone();
  arm.setState(LOADING);

  intake.setDirection(REVERSE);
  chassis.move(30);
  pros::delay(500);
  intake.setDirection(FORWARDS);
  pros::delay(600);
  chassis.moveDistance(-14, {.forwards = false, .exitRange = 1}).waitUntilDone();
  pros::delay(400);
  intake.setDirection(STOPPED);
  pros::delay(100);
  arm.setState(IDLE_UP);
  pros::delay(100);
  intake.setDirection(FORWARDS);

  chassis.moveDistance(10, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-8, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.turnToPoint(-11, -59, {.exitRange = 1}).waitUntilDone();
  // toggle_yoinker();
  chassis.moveToPoint(-11, -59, {.voltMax = 80, .exitRange = 1}).waitUntilDone();

  if (withAllianceStake) {
    chassis.turnToHeading(135, {.exitRange = 1}).waitUntilDone();
    arm.setState(TOP_OF_NEUTRAL);
    chassis.move(30);
    pros::delay(500);
    chassis.move(0);
  }
}

void positive_rush() {
  // -48 - 7 X, -24 - 7 Y, 90 deg
  // -3.0 X, 3.0 Y, 20.5 deg
  if (color == RED) {
    twoWheelOdometry.setPose({-48 - 7 + twoWheelOdometry.getPose().y,
                              -24 - 7 - twoWheelOdometry.getPose().x,
                              90 + twoWheelOdometry.getPose().theta},
                             false);
  }
  // else {
  //   // 3.8 X, 2.4 Y, 20.5 deg
  //   twoWheelOdometry.setPose({-48 - 7 + 2.4, -24 - 7 - 3.8, 270 +
  //   twoWheelOdometry.getPose().theta},
  //                            false);
  // }

  arm.setState(ABOVE_GOAL);
  toggle_yoinker();

  chassis.moveDistance(37, {.exitRange = 1, .angularCorrection = false}).waitUntilDone();
  arm.setState(LOWEST_POSITION);
  pros::delay(500);
  toggle_yoinker();
  pros::delay(500);

  chassis.moveDistance(-30, {.forwards = false, .exitRange = 1}).waitUntilDone();
  toggle_yoinker();
  arm.setState(IDLE_DOWN);
  pros::delay(1000);
}

void positive_rush_red() {
  // -24 - 24 - 7 X, -48 - 7 Y, 90 deg
  // 30.3 X, 2.3 Y, -20 deg
  twoWheelOdometry.setPose({-48 - 7 + 2.3, -24 - 7 - 30.3, 90 + twoWheelOdometry.getPose().theta},
                           false);

  if (withAllianceStake) {
    arm.setState(IDLE_UP);
  }

  chassis.moveDistance(34, {.exitRange = 1, .angularCorrection = false});
  chassis.waitUntilDistance(11);
  intake.setDirection(FORWARDS);
  chassis.waitUntilDistance(29);
  toggle_doinker();
  chassis.waitUntilDone();

  if (!withAllianceStake) {
    chassis.moveDistance(-12, {.forwards = false, .exitRange = 1});
    // chassis.waitUntilDistance(2);
    // intake.setDirection(STOPPED);
    chassis.waitUntilDone();
  } else {
    chassis.moveDistance(-12, {.forwards = false, .exitRange = 1});
    chassis.waitUntilDistance(3);
    intake.setDirection(STOPPED);
    chassis.waitUntilDone();
  }
  toggle_doinker();
  pros::delay(100);

  chassis.turnToPoint(-12, -53, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-17, {.forwards = false, .voltMax = 60, .exitRange = 1});
  chassis.waitUntilDistance(15);
  toggle_clamp();
  chassis.waitUntilDone();

  intake.setDirection(FORWARDS);
  chassis.moveToPoint(-27, -41, {.exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(115, {.voltMax = 80, .exitRange = 3}).waitUntilDone();
  toggle_clamp();
  chassis.moveToPoint(-54, -34, {.forwards = false, .exitRange = 1, .driveClamping = false})
      .waitUntilDone();
  chassis.moveToPoint(-40, -40, {.exitRange = 1, .driveClamping = false}).waitUntilDone();

  chassis.turnToPoint(-24, -24, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-16, {.forwards = false, .voltMax = 50, .exitRange = 1});
  chassis.waitUntilDistance(14);
  toggle_clamp();
  chassis.waitUntilDone();

  chassis.turnToPoint(-48, -48, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-48, -48, {.exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(225, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(11, {.exitRange = 1}).waitUntilDone();
  pros::delay(100);

  intake.setDirection(REVERSE);
  chassis.move(40);
  pros::delay(800);
  intake.setDirection(FORWARDS);
  pros::delay(600);
  chassis.moveDistance(-14, {.forwards = false, .exitRange = 1}).waitUntilDone();

  // chassis.moveDistance(10, {.exitRange = 1}).waitUntilDone();
  // chassis.moveDistance(-10, {.forwards = false, .exitRange = 1}).waitUntilDone();

  intake.setDirection(STOPPED);
  chassis.turnToPoint(-11, -56, {.exitRange = 1}).waitUntilDone();
  intake.setDirection(FORWARDS);

  if (withAllianceStake) {
    arm.setState(IDLE_UP);
  }
  chassis.moveToPoint(-11, -56, {.voltMax = 80, .exitRange = 1}).waitUntilDone();

  if (withAllianceStake) {
    chassis.turnToHeading(135, {.exitRange = 1}).waitUntilDone();
    chassis.moveDistance(4.5, {.voltMax = 50, .exitRange = 1, .timeout = 500}).waitUntilDone();
    arm.setState(TOP_OF_NEUTRAL);
    // arm.setState(TOP_OF_NEUTRAL);
    // chassis.move(30);
    // pros::delay(200);
    // arm.setState(TOP_OF_NEUTRAL);
    // pros::delay(300);
    // chassis.move(0);
  }

  intake.setDirection(STOPPED);
  pros::delay(1000);
}

void positive_rush_blue() {
  // -48 - 7 X, -24 - 7 Y, 90 deg
  // -3.8 X, 2.4 Y, -21.5 deg
  twoWheelOdometry.setPose({48 + 7 - 2.4, -24 - 7 - 3.8, 270 + twoWheelOdometry.getPose().theta},
                           false);

  if (withAllianceStake) {
    arm.setState(barc::IDLE_UP);
  }

  chassis.moveDistance(35, {.exitRange = 1, .angularCorrection = false});
  chassis.waitUntilDistance(11);
  intake.setDirection(FORWARDS);
  chassis.waitUntilDistance(29);
  toggle_doinker();
  chassis.waitUntilDone();

  if (!withAllianceStake) {
    chassis.moveDistance(-12, {.forwards = false, .exitRange = 1});
    chassis.waitUntilDistance(2);
    intake.setDirection(STOPPED);
    chassis.waitUntilDone();
  } else {
    // intake.setDirection(STOPPED);
    chassis.moveDistance(-12, {.forwards = false, .exitRange = 1});
    chassis.waitUntilDistance(1);
    intake.setDirection(STOPPED);
    chassis.waitUntilDone();
  }
  toggle_doinker();
  pros::delay(100);

  chassis.turnToPoint(-12, -46, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-16, {.forwards = false, .voltMax = 40, .exitRange = 1});
  chassis.waitUntilDistance(14);
  toggle_clamp();
  chassis.waitUntilDone();

  intake.setDirection(FORWARDS);
  chassis.moveToPoint(-40, -34, {.exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(100, {.voltMax = 80, .exitRange = 3}).waitUntilDone();
  toggle_clamp();
  chassis.moveToPoint(-54, -34, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-40, -40, {.exitRange = 1}).waitUntilDone();

  chassis.turnToPoint(-24, -24, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-18, {.forwards = false, .voltMax = 50, .exitRange = 1});
  chassis.waitUntilDistance(16);
  toggle_clamp();
  chassis.waitUntilDone();

  chassis.turnToPoint(-49, -48, {.exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-49, -48, {.exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(225, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(13, {.exitRange = 1, .timeout = 500}).waitUntilDone();

  intake.setDirection(REVERSE);
  chassis.move(40);
  pros::delay(700);
  intake.setDirection(FORWARDS);
  pros::delay(400);

  chassis.moveDistance(-9, {.forwards = false, .exitRange = 3}).waitUntilDone();
  chassis.turnToPoint(-13.5, -62, {.exitRange = 1}).waitUntilDone();
  if (withAllianceStake) {
    arm.setState(IDLE_UP);
  }
  chassis.moveToPoint(-13.5, -62, {.voltMax = 80, .exitRange = 1}).waitUntilDone();

  if (withAllianceStake) {
    chassis.turnToHeading(135, {.exitRange = 1}).waitUntilDone();
    arm.setState(TOP_OF_NEUTRAL);
    chassis.move(30);
    pros::delay(500);
    chassis.move(0);
  }
}

void positive_safe_quals() {
  // -7 X, -7 Y, 270 deg
  // 2.5 X, 5.5 Y, 54.5 deg
  if (color == RED) {
    twoWheelOdometry.setPose({-48 - 7 - twoWheelOdometry.getPose().y,
                              -24 + 7 + twoWheelOdometry.getPose().x,
                              270 + twoWheelOdometry.getPose().theta},
                             false);
  } else {
    // -2.5 X, 5.5 Y, -53.3 deg
    twoWheelOdometry.setPose({48 + 7 + twoWheelOdometry.getPose().y,
                              -24 + 7 - twoWheelOdometry.getPose().x,
                              90 + twoWheelOdometry.getPose().theta},
                             false);
  }

  if (withAllianceStake) {
    arm.setState(SCORING_ALLIANCE);
    chassis.moveDistance(2, {.exitRange = 1});
    pros::delay(500);
    chassis.waitUntilDone();
  }

  chassis.moveToPoint(-37, -22, {.forwards = false, .voltMin = 90, .exitRange = 1}).waitUntilDone();
  arm.setState(IDLE_DOWN);
  chassis.moveToPoint(-23, -23, {.forwards = false, .voltMax = 60, .exitRange = 1});
  chassis.waitUntilDistance(8);
  toggle_clamp();
  chassis.waitUntilDone();

  if (color == RED) {
    if (withAllianceStake) {
      chassis.turnToHeading(32.5, {.exitRange = 1}).waitUntilDone();
      chassis.moveDistance(13.25, {.exitRange = 1, .angularCorrection = false}).waitUntilDone();
    } else {
      chassis.turnToHeading(35, {.exitRange = 1}).waitUntilDone();
      chassis.moveDistance(13.25, {.exitRange = 1, .angularCorrection = false}).waitUntilDone();
    }
  } else {
    chassis.turnToHeading(55, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
    chassis.moveDistance(10.5, {.exitRange = 1, .angularCorrection = false}).waitUntilDone();
    chassis.turnToHeading(83, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
  }
  toggle_doinker();
  pros::delay(300);

  chassis.moveDistance(-21, {.forwards = false, .exitRange = 1}).waitUntilDone();
  toggle_doinker();
  pros::delay(100);

  if (color == RED) {
    chassis.turnToHeading(45, {.exitRange = 1}).waitUntilDone();
    intake.setDirection(FORWARDS);
    chassis.moveDistance(11, {.exitRange = 1}).waitUntilDone();
  } else {
    chassis.turnToHeading(58, {.exitRange = 1}).waitUntilDone();
    intake.setDirection(FORWARDS);
    chassis.moveDistance(14, {.exitRange = 1}).waitUntilDone();
    chassis.moveDistance(-6, {.forwards = false, .exitRange = 1}).waitUntilDone();
  }

  if (color == RED) {
    chassis.turnToPoint(-24, -47, {.exitRange = 1});
    pros::delay(400);
    intake.setDirection(STOPPED);
    chassis.waitUntilDone();
    chassis.moveToPoint(-24, -47, {.exitRange = 1}).waitUntilDone();
    intake.setDirection(FORWARDS);
  } else {
    chassis.turnToPoint(-24, -47, {.exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-24, -47, {.exitRange = 1}).waitUntilDone();
  }

  if (color == RED) {
    chassis.turnToPoint(-49, -51, {.exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-49, -51, {.exitRange = 1}).waitUntilDone();
  } else {
    chassis.turnToPoint(-50.5, -51, {.exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-50.5, -51, {.exitRange = 1}).waitUntilDone();
  }

  chassis.turnToHeading(225, {.exitRange = 1}).waitUntilDone();
  if (color == RED) {
    chassis.moveDistance(8, {.exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveDistance(10, {.exitRange = 1}).waitUntilDone();
  }

  if (color == RED) {
    intake.setDirection(REVERSE);
    chassis.move(40);
    pros::delay(800);
    intake.setDirection(FORWARDS);
    pros::delay(600);
    chassis.moveDistance(-16, {.forwards = false, .exitRange = 1}).waitUntilDone();
    chassis.moveDistance(12, {.exitRange = 1}).waitUntilDone();
  } else {
    intake.setDirection(REVERSE);
    chassis.move(40);
    pros::delay(700);
    intake.setDirection(FORWARDS);
    pros::delay(500);
    chassis.moveDistance(-16, {.forwards = false, .exitRange = 1}).waitUntilDone();
    chassis.moveDistance(12, {.exitRange = 1}).waitUntilDone();
  }

  chassis.moveDistance(-6, {.forwards = false, .exitRange = 1}).waitUntilDone();
  // intake.setDirection(STOPPED);
  chassis.turnToPoint(-22.5, 0, {.exitRange = 3, .turnClamping = false}).waitUntilDone();
  // intake.setDirection(FORWARDS);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  arm.setState(IDLE_DOWN);
  chassis.moveDistance(43, {.exitRange = 4, .driveClamping = false}).waitUntilDone();
  intake.setDirection(STOPPED);
  chassis.move(40);
  pros::delay(500);
  chassis.move(0);
}

void positive_quals_2_goal() {
  // -7 X, -7 Y, 270 deg
  // 2.5 X, 5.5 Y, 55 deg
  if (color == RED) {
    twoWheelOdometry.setPose({-48 - 7 - twoWheelOdometry.getPose().y,
                              -24 + 7 + twoWheelOdometry.getPose().x,
                              270 + twoWheelOdometry.getPose().theta},
                             false);
  } else {
    // -2.5 X, 5.5 Y, -55 deg
    twoWheelOdometry.setPose({48 + 7 + twoWheelOdometry.getPose().y,
                              -24 + 7 - twoWheelOdometry.getPose().x,
                              90 + twoWheelOdometry.getPose().theta},
                             false);
  }

  if (withAllianceStake) {
    arm.setState(SCORING_ALLIANCE);
    chassis.moveDistance(2, {.exitRange = 1});
    pros::delay(500);
    chassis.waitUntilDone();
  }

  chassis.moveToPoint(-37, -23, {.forwards = false, .voltMin = 90, .exitRange = 1}).waitUntilDone();
  arm.setState(ABOVE_LOADING);
  chassis.moveToPoint(-23, -24, {.forwards = false, .voltMax = 60, .exitRange = 1});
  chassis.waitUntilDistance(8);
  toggle_clamp();
  chassis.waitUntilDone();

  // turn and intake ring 9
  chassis.turnToPoint(-24, -47, {.voltMax = 70, .exitRange = 1}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis.moveToPoint(-24, -47, {.exitRange = 1}).waitUntilDone();

  // drop goal M2
  if (color == RED) {
    chassis.turnToHeading(200, {.exitRange = 1}).waitUntilDone();
    chassis.moveDistance(-16, {.forwards = false, .exitRange = 1}).waitUntilDone();
    toggle_clamp();
    chassis.moveDistance(4, {.exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveDistance(-11, {.forwards = false, .exitRange = 1}).waitUntilDone();
    toggle_clamp();
    chassis.moveDistance(14, {.exitRange = 1}).waitUntilDone();
  }

  // clamp onto goal M3 and score ring 9
  chassis.turnToHeading(90, {.exitRange = 1}).waitUntilDone();
  if (color == RED) {
    chassis.moveDistance(5, {.exitRange = 1}).waitUntilDone();
  } else {
    chassis.moveDistance(7.5, {.exitRange = 1}).waitUntilDone();
  }
  toggle_doinker();
  pros::delay(200);
  chassis.moveDistance(-11, {.forwards = false, .exitRange = 1}).waitUntilDone();
  toggle_doinker();
  pros::delay(100);

  if (color == RED) {
    chassis.turnToHeading(285, {.exitRange = 1}).waitUntilDone();
    chassis.moveDistance(-16, {.forwards = false, .voltMax = 50, .exitRange = 1});
    chassis.waitUntilDistance(14);
    toggle_clamp();
    chassis.waitUntilDone();
  } else {
    chassis.turnToHeading(255, {.exitRange = 1}).waitUntilDone();
    chassis.moveDistance(-16, {.forwards = false, .voltMax = 50, .exitRange = 1});
    chassis.waitUntilDistance(14);
    toggle_clamp();
    chassis.waitUntilDone();
  }

  if (color == RED) {
    chassis.turnToPoint(-51, -48, {.exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-51, -48, {.exitRange = 1}).waitUntilDone();
  } else {
    chassis.turnToPoint(-47, -48, {.exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-47, -48, {.exitRange = 1}).waitUntilDone();
  }

  chassis.turnToHeading(225, {.exitRange = 2}).waitUntilDone();
  if (color == RED) {
    chassis.moveDistance(10, {.exitRange = 1, .timeout = 500}).waitUntilDone();
  } else {
    chassis.moveDistance(11, {.exitRange = 1, .timeout = 500}).waitUntilDone();
  }

  intake.setDirection(REVERSE);
  chassis.move(40);
  pros::delay(600);
  intake.setDirection(FORWARDS);
  pros::delay(500);

  chassis.moveDistance(-14, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(10, {.exitRange = 1}).waitUntilDone();

  chassis.moveDistance(-12, {.forwards = false, .exitRange = 1}).waitUntilDone();

  // chassis.moveDistance(10, {.exitRange = 1}).waitUntilDone();
  // chassis.moveDistance(-6, {.forwards = false, .exitRange = 1}).waitUntilDone();

  chassis.turnToPoint(-24, 0, {.exitRange = 3}).waitUntilDone();
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  arm.setState(IDLE_DOWN);
  chassis.moveDistance(45, {.voltMin = 80, .exitRange = 4});
  chassis.waitUntilDistance(10);
  intake.setDirection(STOPPED);
  chassis.waitUntilDone();
  chassis.move(40);
  pros::delay(400);
  chassis.move(0);
}