#pragma once

#include "api.hpp"
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace barc {

enum GoalScorePosition { LONG_GOAL = 0, MIDDLE_GOAL };
enum ArmPosition { DOWN = 0, ABOVE_DOWN, HALF_LONG, HALF_MIDDLE, LONG, MIDDLE };

class Arm {
public:
  Arm(pros::Motor &motor, pros::Rotation &rotation);

  ArmPosition getTargetPosition();

  void setHalfScore(bool halfScore);
  bool getHalfScore();

  void setGoalScorePosition(GoalScorePosition position);
  GoalScorePosition getGoalScorePosition();

  void setTargetPosition(ArmPosition position);

  void moveArmToPosition();
  void moveArmWithVoltage(std::int32_t voltage);

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();
  void run();

  void setAutoArmEnabled(bool enabled);
  bool getAutoArmEnabled();

  // user control functions
  void score();

private:
  pros::Motor &motor;
  pros::Rotation &rotation;

  bool halfScore = false;
  GoalScorePosition goalScorePosition = LONG_GOAL;
  ArmPosition armPosition = DOWN;

  double getActualRotation();
  ArmPosition getActualPosition();

  volatile bool taskEnabled = false;
  pros::Task *armTask = nullptr;

  volatile bool autoArmEnabled = false;
};

} // namespace barc