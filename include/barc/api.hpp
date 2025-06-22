#pragma once

#include "chassis.hpp"
#include "distance.hpp"
#include "exitCondition.hpp"
#include "imu.hpp"
#include "intake.hpp"
#include "log.hpp"
#include "odom.hpp"
#include "pid.hpp"
#include "pose.hpp"
#include "stopwatch.h"
#include "test.hpp"
#include "timer.hpp"
#include "trackingWheel.hpp"
#include "util.hpp"

namespace barc {
enum AllianceColor { NONE = 0, RED, BLUE };
enum AutonSide { LEFT = 0, RIGHT };
} // namespace barc