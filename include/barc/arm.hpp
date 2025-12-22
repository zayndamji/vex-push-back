#pragma once

#include "api.hpp"
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

namespace barc {

enum GoalScorePosition { LONG_GOAL = 0, MIDDLE_GOAL, HALF_LONG_GOAL, HALF_MIDDLE_GOAL };
enum ArmPosition { DOWN = 0, ABOVE_DOWN, HALF_LONG, HALF_MIDDLE, LONG, MIDDLE };

class Arm {
public:
  Arm(pros::Motor &motor, pros::Rotation &rotation);

  ArmPosition getTargetPosition();

  void setGoalScorePosition(GoalScorePosition position);
  GoalScorePosition getGoalScorePosition();

  void score();

  void moveArmToPosition();
  void moveArmWithVoltage(std::int32_t voltage);

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();
  void run();

  void setEnabled(bool enabled);
  bool getEnabled();

private:
  pros::Motor &motor;
  pros::Rotation &rotation;

  void setVoltage(int voltage);
  int voltage = 127;

  GoalScorePosition goalScorePosition = LONG_GOAL;
  ArmPosition armPosition = DOWN;

  void setTargetPosition(ArmPosition position);

  double getActualRotation();
  ArmPosition getActualPosition();

  volatile bool taskEnabled = false;
  pros::Task *armTask = nullptr;

  volatile bool enabled = false;
};

} // namespace barc