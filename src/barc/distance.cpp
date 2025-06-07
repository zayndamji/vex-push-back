#include "barc/distance.hpp"
#include "barc/log.hpp"
#include "barc/pose.hpp"
#include "barc/util.hpp"
#include "pros/rtos.hpp"
#include <cmath>

using namespace barc;

DistanceOdometry::DistanceOdometry(pros::Distance &distance, float distanceSensorHeadingOffset,
                                   float distanceFromLadderToCenter,
                                   float distanceBetweenCenterAndSensor)
    : distance(distance), distanceSensorHeadingOffset(distanceSensorHeadingOffset),
      distanceFromLadderToCenter(distanceFromLadderToCenter),
      distanceBetweenCenterAndSensor(distanceBetweenCenterAndSensor) {
  prevTime = pros::millis();
}

float DistanceOdometry::validReading(Pose currentPose) {
  if (!enabled)
    return infinityf();

  // check that robot isn't under ladder
  if (fabs(currentPose.x) < 24 && fabs(currentPose.y) < 24)
    return infinityf();

  float heading = currentPose.theta;

  float angleDiff = fmod(heading, 90);
  if (angleDiff > 45)
    angleDiff = angleDiff - 90;
  angleDiff = fabs(angleDiff);

  // check that angle isn't larger than 5 deg from straight right angle
  if (angleDiff > 7)
    return infinityf();

  float distanceSensorReading = distance.get_distance();
  float angledDistanceToLadder = mmToIn(distanceSensorReading);
  float distanceToLadder =
      (distanceBetweenCenterAndSensor + angledDistanceToLadder) * cosf(degToRad(angleDiff));

  // check that distance to ladder isn't more than 36 inches
  if (distanceToLadder > 36)
    return infinityf();

  float distanceToCenterOfField = distanceFromLadderToCenter + distanceToLadder;
  float adjustedHeading = fmod(heading + distanceSensorHeadingOffset, 360);

  if ((fabs(adjustedHeading - 0) < 5 || fabs(360 - adjustedHeading) < 5) && currentPose.y < 0) {
    x = false;
    positive = false;
    return distanceToCenterOfField;
  } else if (fabs(adjustedHeading - 90) < 5 && currentPose.x < 0) {
    x = true;
    positive = false;
    return distanceToCenterOfField;
  } else if (fabs(adjustedHeading - 180) < 5 && currentPose.y > 0) {
    x = false;
    positive = true;
    return distanceToCenterOfField;
  } else if (fabs(adjustedHeading - 270) < 5 && currentPose.x > 0) {
    x = true;
    positive = true;
    return distanceToCenterOfField;
  }

  return infinityf();
}

Pose DistanceOdometry::updateOdometry(Pose currentPose) {
  if (pros::millis() - prevTime < 2000) {
    return {infinityf(), infinityf(), infinityf()};
  }

  float p = validReading(currentPose);

  if (p == infinityf()) {
    if (prevReading == infinityf()) {
      return {infinityf(), infinityf(), infinityf()};
    }
  }

  if (p != infinityf()) {
    if (p <= prevReading) {
      prevReading = p;
      prevPose = currentPose;
      logMessage(DEBUG, "Valid distance: %lf at theta %lf.\n", prevReading, prevPose.theta);
      return {infinityf(), infinityf(), infinityf()};
    }
  }

  float reading = prevReading;
  prevReading = infinityf();
  prevTime = pros::millis();

  if (x == false && positive == false) {
    return {currentPose.x, -reading + (currentPose.y - prevPose.y)};
  } else if (x == true && positive == false) {
    return {-reading + (currentPose.x - prevPose.x), currentPose.y};
  } else if (x == false && positive == true) {
    return {currentPose.x, reading + (currentPose.y - prevPose.y)};
  } else if (x == true && positive == true) {
    return {reading + (currentPose.x - prevPose.x), currentPose.y};
  }

  return {infinityf(), infinityf(), infinityf()};
}

void DistanceOdometry::setEnabled(bool enabled) { this->enabled = enabled; }