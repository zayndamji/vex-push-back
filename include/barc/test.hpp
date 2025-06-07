#pragma once

#include "barc/chassis.hpp"

namespace barc {

void trackDistanceOverDefinedTime(Chassis &chassis, Odometry &odometry, int voltage, int ms);
void colorSortTest(Chassis &chassis);
void trackDistanceDriverControl(Chassis &chassis, Odometry &odometry, pros::Controller &controller);

} // namespace barc