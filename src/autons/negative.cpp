#include "barc/arm.hpp"
#include "barc/exitCondition.hpp"
#include "barc/intake.hpp"
#include "config.hpp"
#include "main.h"
#include "pros/motors.h"

void negative_rush() {
  // setup auton 6 X, 1.75 Y
  if (color == RED) {
    twoWheelOdometry.setPose({-54, 25, 270}, false);
  } else {
    twoWheelOdometry.setPose({54, 25, 90}, false);
  }
  arm.setState(ABOVE_LOADING);

  // clamp onto mobile goal 2
  chassis.moveToPoint(-36, 25, {.forwards = false, .voltMax = 127, .voltMin = 40, .exitRange = 1.5})
      .waitUntilDone();
  chassis.moveToPoint(-26, 25, {.forwards = false, .voltMax = 40, .voltMin = 10, .exitRange = 1.5})
      .waitUntilDistance(6);
  toggle_clamp();
  chassis.waitUntilDone();

  // intake ring 2, 3
  chassis.turnToPoint(-10, 39, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis.moveToPoint(-10, 39, {.voltMax = 127, .voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  chassis.turnToPoint(-9, 52, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(200);
  chassis.moveToPoint(-9, 52, {.voltMax = 127, .voltMin = 10, .exitRange = 1.5}).waitUntilDone();
  pros::delay(100);

  // intake ring 1
  chassis.moveToPoint(-14, 36, {.forwards = false, .voltMax = 127, .voltMin = 10, .exitRange = 1.5})
      .waitUntilDone();
  chassis.turnToPoint(-24, 48, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 48, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
  pros::delay(600);

  if (withAllianceStake) {
    chassis.turnToPoint(-48, 24, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-48, 24, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.turnToPoint(-48, 6, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-48, 6, {.voltMax = 40, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    pros::delay(800);

    chassis.moveToPoint(-48, -8, {.voltMax = 127, .voltMin = 10, .exitRange = 1});
    pros::delay(300);
    arm.setState(LOADING);
    chassis.waitUntilDone();
    chassis.moveToPoint(-48, -2, {.forwards = false, .voltMax = 60, .voltMin = 10, .exitRange = 1})
        .waitUntilDone();

    chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();
    pros::delay(50);

    // double aimedX = twoWheelOdometry.getPose().x;
    // if (color == 1)
    //   aimedX = -aimedX;
    // aimedX -= (front_distance.get_distance() - 330) / 25.4;
    // chassis
    //     .moveToPoint(aimedX, twoWheelOdometry.getPose().y,
    //                  {.voltMax = 60, .voltMin = 10, .exitRange = 1})
    //     .waitUntilDone();

    // arm.setState(IDLE_UP);

    // while (front_distance.get_distance() > 290) {
    //   int diff = abs(front_distance.get_distance() - 290);

    //   if (diff > 50) {
    //     chassis.move(40);
    //   } else {
    //     chassis.move(20);
    //   }

    //   pros::delay(10);
    // }

    chassis.move(0);

    arm.setState(SCORING_ALLIANCE);
    chassis.turnToHeading(270, {.voltMax = 60, .voltMin = 10, .exitRange = 1}).waitUntilDone();

    // wiggle
    for (int i = 0; i < 5; i++) {
      chassis.move(20);
      pros::delay(100);
      chassis.move(-20);
      pros::delay(100);
    }

    if (matchType == QUALS) {
      // touch pole
      intake.setDirection(FORWARDS);
      chassis.moveToPoint(-50, 0, {.forwards = false, .voltMax = 80, .voltMin = 10, .exitRange = 1})
          .waitUntilDone();
      arm.setState(IDLE_DOWN);
      chassis.turnToPoint(-36, 0, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      chassis.moveToPoint(-36, 0, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      chassis.move(40);
      pros::delay(400);
      chassis.move(0);
    } else {
      // go to other side
      intake.setDirection(FORWARDS);
      arm.setState(IDLE_DOWN);
      pros::delay(400);
      chassis.turnToPoint(-62, -36, {.voltMax = 127, .voltMin = 10, .exitRange = 1})
          .waitUntilDone();
      toggle_doinker();
      chassis.moveToPoint(-62, -36, {.voltMax = 127, .voltMin = 10, .exitRange = 1})
          .waitUntilDone();
    }
  } else {
    if (matchType == QUALS) {
      pros::delay(200);

      // touch pole
      chassis.turnToPoint(-24, 12, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      chassis.moveToPoint(-24, 12, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      chassis.move(40);
      pros::delay(400);
      chassis.move(0);
    } else {
      pros::delay(5500);
      chassis.turnToPoint(-56, 24, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      chassis.moveToPoint(-56, 24, {.voltMax = 127, .voltMin = 10, .exitRange = 1}).waitUntilDone();
      intake.setDirection(STOPPED);
      chassis.turnToPoint(-60, -56, {.voltMax = 127, .voltMin = 10, .exitRange = 1})
          .waitUntilDone();
      chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
      chassis.moveToPoint(-60, -56, {.voltMax = 127, .voltMin = 10, .exitRange = 1})
          .waitUntilDone();
    }
  }
}

void negative_safe() {
  // -7 X, -7 Y, 270 deg
  // -2.7 X, 5.7 Y, -58.5 deg
  if (color == RED) {
    twoWheelOdometry.setPose({-48 - 7 - twoWheelOdometry.getPose().y,
                              24 - 7 + twoWheelOdometry.getPose().x,
                              270 + twoWheelOdometry.getPose().theta},
                             false);
  } else {
    // 2.7 X, 5.7 Y, 58.5 deg
    twoWheelOdometry.setPose({48 + 7 + twoWheelOdometry.getPose().y,
                              24 - 7 - twoWheelOdometry.getPose().x,
                              90 + twoWheelOdometry.getPose().theta},
                             false);
  }

  arm.setState(SCORING_ALLIANCE);
  chassis.moveDistance(2, {.exitRange = 1});
  pros::delay(500);
  chassis.waitUntilDone();

  chassis.moveToPoint(-37, 23, {.forwards = false, .voltMin = 90, .exitRange = 1}).waitUntilDone();
  arm.setState(ABOVE_LOADING);
  chassis.moveToPoint(-22, 24, {.forwards = false, .voltMax = 70, .exitRange = 1});
  chassis.waitUntilDistance(9);
  toggle_clamp();
  chassis.waitUntilDone();

  if (color == RED) {
    chassis.turnToHeading(28, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
    intake.setDirection(FORWARDS);
    chassis.moveToPoint(-11, 43, {.exitRange = 2}).waitUntilDone();
    chassis.turnToPoint(-10, 54, {.exitRange = 4}).waitUntilDone();
    chassis.moveToPoint(-10, 54, {.exitRange = 1}).waitUntilDone();
  } else {
    chassis.turnToHeading(26, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
    intake.setDirection(FORWARDS);
    chassis.moveToPoint(-10, 43, {.exitRange = 2}).waitUntilDone();
    chassis.turnToPoint(-9, 54, {.exitRange = 4}).waitUntilDone();
    chassis.moveToPoint(-9, 54, {.exitRange = 1}).waitUntilDone();
  }

  chassis.moveToPoint(-16, 36, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 48, {.voltMin = 50, .exitRange = 1}).waitUntilDone();
  // toggle_yoinker();
  chassis.moveToPoint(-55.5, 56.5, {.exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(315, {.exitRange = 1}).waitUntilDone();
  pros::delay(200);

  intake.setDirection(REVERSE);
  chassis.move(35);
  pros::delay(800);
  intake.setDirection(FORWARDS);
  pros::delay(600);
  chassis.moveDistance(-16, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveDistance(12, {.exitRange = 1}).waitUntilDone();

  if (withAllianceStake) {
    chassis.turnToPoint(-49, 18, {.exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-49, 18, {.voltMin = 80, .exitRange = 1}).waitUntilDone();
    chassis.moveToPoint(-48, 2, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
    pros::delay(500);

    if (matchType == QUALS) {
      chassis.moveToPoint(-48, -13, {.exitRange = 1}).waitUntilDone();
      chassis.moveToPoint(-24, 28, {.forwards = false, .exitRange = 1}).waitUntilDone();
      chassis.turnToPoint(-24, 0, {.exitRange = 1}).waitUntilDone();
      chassis.moveToPoint(-24, 0, {.voltMax = 40, .exitRange = 1, .timeout = 1000}).waitUntilDone();
    } else {
      chassis.moveToPoint(-48, -10, {.voltMin = 40, .exitRange = 1}).waitUntilDone();
      if (color == RED) {
        toggle_doinker();
        chassis.moveToPoint(-64, -48, {.voltMin = 50, .exitRange = 1}).waitUntilDone();
        chassis.move(50);
        pros::delay(300);
        chassis.turnToHeading(70, {.voltMin = 127, .exitRange = 5}).waitUntilDone();
      }
    }
  } else {
    if (matchType == QUALS) {
      chassis.moveDistance(-10, {.forwards = false, .exitRange = 1}).waitUntilDone();
      chassis.turnToPoint(-24, 26, {.exitRange = 1}).waitUntilDone();
      chassis.moveToPoint(-24, 26, {.voltMin = 80, .exitRange = 1}).waitUntilDone();
      arm.setState(IDLE_DOWN);
      intake.setDirection(STOPPED);
      chassis.turnToPoint(-24, 0, {.exitRange = 1}).waitUntilDone();
      chassis.moveToPoint(-24, 0, {.voltMax = 40, .exitRange = 1, .timeout = 1000}).waitUntilDone();
    }
  }
}

void solo_awp_with_corner() {
  // -7 X, -7 Y, 270 deg
  // -2.7 X, 5.7 Y, -58 deg
  if (color == RED) {
    twoWheelOdometry.setPose({-48 - 7 - twoWheelOdometry.getPose().y,
                              24 - 7 + twoWheelOdometry.getPose().x,
                              270 + twoWheelOdometry.getPose().theta},
                             false);
  } else {
    // 2.7 X, 5.7 Y, 58 deg
    twoWheelOdometry.setPose({48 + 7 + twoWheelOdometry.getPose().y,
                              24 - 7 - twoWheelOdometry.getPose().x,
                              90 + twoWheelOdometry.getPose().theta},
                             false);
  }

  arm.setState(SCORING_ALLIANCE);
  chassis.moveDistance(2, {.exitRange = 1});
  pros::delay(500);
  chassis.waitUntilDone();

  chassis.moveToPoint(-37, 23, {.forwards = false, .voltMin = 90, .exitRange = 1}).waitUntilDone();
  arm.setState(barc::IDLE_DOWN);
  chassis.moveToPoint(-22, 24, {.forwards = false, .voltMax = 70, .exitRange = 1});
  chassis.waitUntilDistance(9);
  toggle_clamp();
  chassis.waitUntilDone();

  chassis.turnToPoint(-24, 45, {.exitRange = 1}).waitUntilDone();
  intake.setDirection(barc::FORWARDS);
  chassis.moveToPoint(-24, 45, {.voltMin = 50, .exitRange = 2}).waitUntilDone();

  chassis.moveToPoint(-54.5, 56.5, {.exitRange = 1}).waitUntilDone();
  chassis.turnToHeading(315, {.exitRange = 1}).waitUntilDone();

  intake.setDirection(REVERSE);
  chassis.move(35);
  pros::delay(600);
  intake.setDirection(FORWARDS);
  pros::delay(600);
  chassis.moveDistance(-14, {.forwards = false, .exitRange = 1}).waitUntilDone();

  chassis.moveDistance(10, {.exitRange = 1}).waitUntilDone();
  chassis.moveDistance(-10, {.forwards = false, .exitRange = 1}).waitUntilDone();

  // drive towards alliance stake & intake stack
  chassis.turnToPoint(-49, 24, {.exitRange = 1}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis
      .moveToPoint(-49, 24,
                   {
                       .exitRange = 2,
                   })
      .waitUntilDone();
  toggle_clamp();
  chassis.turnToPoint(-48, 0, {.exitRange = 2}).waitUntilDone();
  intake.setColorSortEnabled(false);
  chassis.moveDistance(12, {.voltMin = 50, .exitRange = 2}).waitUntilDone();
  chassis.moveDistance(10, {.voltMax = 50, .exitRange = 2}).waitUntilDone();
  chassis.moveDistance(16, {.exitRange = 2}).waitUntilDone();
  intake.setDirection(STOPPED);

  // clamp onto other goal
  chassis.turnToPoint(-24, -24, {.forwards = false, .exitRange = 1});
  intake.setColorSortEnabled(true);
  chassis.waitUntilDone();

  chassis.moveDistance(-14, {.forwards = false, .voltMin = 60, .exitRange = 2}).waitUntilDone();
  chassis.moveDistance(-11.5, {.forwards = false, .voltMax = 60, .exitRange = 1});
  chassis.waitUntilDistance(9);
  toggle_clamp();
  chassis.waitUntilDone();
  intake.setDirection(FORWARDS);

  // intake ring
  chassis.turnToPoint(-25, -48, {.exitRange = 2}).waitUntilDone();
  // arm.setState(IDLE_DOWN);
  chassis.moveDistance(20, {.exitRange = 2}).waitUntilDone();

  // touch ladder
  chassis.turnToPoint(-25, -14, {.exitRange = 1});
  pros::delay(100);
  intake.setDirection(STOPPED);
  chassis.waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  chassis.moveToPoint(-25, -14, {.voltMin = 127, .exitRange = 3}).waitUntilDone();
  chassis.move(50);
  pros::delay(300);
  chassis.move(0);
  intake.setDirection(STOPPED);
}

void solo_awp() {
  // -7 X, -7 Y, 270 deg
  // -2.7 X, 5.7 Y, -58 deg
  if (color == RED) {
    twoWheelOdometry.setPose({-48 - 7 - twoWheelOdometry.getPose().y,
                              24 - 7 + twoWheelOdometry.getPose().x,
                              270 + twoWheelOdometry.getPose().theta},
                             false);
  } else {
    // 2.7 X, 5.7 Y, 58 deg
    twoWheelOdometry.setPose({48 + 7 + twoWheelOdometry.getPose().y,
                              24 - 7 - twoWheelOdometry.getPose().x,
                              90 + twoWheelOdometry.getPose().theta},
                             false);
  }

  arm.setState(SCORING_ALLIANCE);
  chassis.moveDistance(2, {.exitRange = 1});
  pros::delay(500);
  chassis.waitUntilDone();

  chassis.moveToPoint(-37, 23, {.forwards = false, .voltMin = 90, .exitRange = 1}).waitUntilDone();
  arm.setState(ABOVE_LOADING);
  chassis.moveToPoint(-22, 24, {.forwards = false, .voltMax = 70, .exitRange = 1});
  chassis.waitUntilDistance(9);
  toggle_clamp();
  chassis.waitUntilDone();

  chassis.turnToHeading(28, {.voltMax = 80, .exitRange = 1}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis.moveToPoint(-10, 43, {.exitRange = 2}).waitUntilDone();
  chassis.turnToPoint(-9, 54, {.exitRange = 4}).waitUntilDone();
  chassis.moveToPoint(-9, 54, {.exitRange = 1}).waitUntilDone();

  chassis.moveToPoint(-16, 36, {.forwards = false, .exitRange = 1}).waitUntilDone();
  chassis.moveToPoint(-24, 48, {.exitRange = 1}).waitUntilDone();

  // drive towards alliance stake & intake stack
  chassis.turnToPoint(-49, 24, {.exitRange = 1}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis
      .moveToPoint(-49, 24,
                   {
                       .exitRange = 2,
                   })
      .waitUntilDone();
  toggle_clamp();
  chassis.turnToPoint(-48, 0, {.exitRange = 2}).waitUntilDone();
  intake.setColorSortEnabled(false);
  chassis.moveDistance(12, {.voltMin = 30, .exitRange = 2}).waitUntilDone();
  chassis.moveDistance(10, {.voltMax = 30, .exitRange = 2}).waitUntilDone();
  chassis.moveDistance(16, {.exitRange = 2}).waitUntilDone();

  // clamp onto other goal
  if (color == RED) {
    pros::delay(200);
    intake.setDirection(STOPPED);
    intake.setColorSortEnabled(true);
    chassis.turnToPoint(-24, -24, {.forwards = false, .exitRange = 1}).waitUntilDone();
  } else {
    chassis.turnToPoint(-24, -24, {.forwards = false, .exitRange = 1});
    pros::delay(200);
    intake.setDirection(STOPPED);
    intake.setColorSortEnabled(true);
    chassis.waitUntilDone();
  }

  chassis.moveDistance(-14, {.forwards = false, .voltMin = 40, .exitRange = 2}).waitUntilDone();
  chassis.moveDistance(-13, {.forwards = false, .voltMax = 40, .exitRange = 1});
  chassis.waitUntilDistance(10);
  toggle_clamp();
  chassis.waitUntilDone();
  intake.setDirection(FORWARDS);

  // intake ring
  chassis.turnToPoint(-25, -48, {.exitRange = 2}).waitUntilDone();
  arm.setState(IDLE_DOWN);
  chassis.moveDistance(22, {.exitRange = 2}).waitUntilDone();
  intake.setDirection(STOPPED);

  // touch ladder
  chassis.turnToPoint(-25, -14, {.exitRange = 1}).waitUntilDone();
  intake.setDirection(FORWARDS);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
  chassis.moveToPoint(-25, -14, {.voltMin = 127, .exitRange = 3}).waitUntilDone();
  chassis.move(40);
  pros::delay(300);
  chassis.move(0);
  intake.setDirection(STOPPED);
}