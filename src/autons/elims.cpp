#include "autons.h"
#include "config.hpp"

void auton::elims_test_1() {
  chassis.getOdometry().setPose({-55.25, 16.5, 90}, false);

  chassis
      .moveToPose(-26, 18, 80,
                  {
                      .voltMin = 10,
                      .exitRange = 1,
                      .lead = 0.4,
                  })
      .waitUntilDone();

  chassis.moveToPoint(-18, 30, {.voltMin = 40, .exitRange = 1}).waitUntilDone();

  chassis
      .moveToPose(-5, 44, 75,
                  {
                      .voltMax = 40,
                      .exitRange = 1,
                      .lead = 0.4,
                  })
      .waitUntilDone();

  chassis.moveToPoint(-24, 36, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();

  chassis.moveToPoint(-40, 47, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(270, {.voltMax = 60, .exitRange = 1}).waitUntilDone();

  chassis.moveDistance(-12, {.forwards = false, .exitRange = 1, .angularCorrection = false}).waitUntilDone();

  chassis.turnToHeading(270, {.voltMax = 60, .exitRange = 1}).waitUntilDone();
}

void auton::elims_test_2() {
  chassis.getOdometry().setPose({-55.25, 16.5, 90}, false);

  chassis
      .moveToPose(-26, 18, 80,
                  {
                      .voltMin = 10,
                      .exitRange = 1,
                      .lead = 0.4,
                  })
      .waitUntilDone();

  chassis.moveToPoint(-18, 30, {.voltMin = 40, .exitRange = 1}).waitUntilDone();

  chassis
      .moveToPose(-5, 44, 75,
                  {
                      .voltMax = 40,
                      .exitRange = 1,
                      .lead = 0.4,
                  })
      .waitUntilDone();

  chassis.moveToPoint(-24, 36, {.forwards = false, .voltMin = 60, .exitRange = 1}).waitUntilDone();

  chassis.moveToPoint(-50, 46.5, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(270, {.voltMax = 60, .exitRange = 1}).waitUntilDone();

  chassis.moveDistance(4, {.exitRange = 1, .angularCorrection = false}).waitUntilDone();

  chassis.moveToPoint(-38, 50, {.forwards = false, .voltMin = 10, .exitRange = 1}).waitUntilDone();

  chassis.turnToHeading(90, {.voltMax = 60, .exitRange = 1}).waitUntilDone();

  chassis.moveDistance(6, {.exitRange = 1, .angularCorrection = false}).waitUntilDone();
}