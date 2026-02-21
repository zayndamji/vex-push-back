#pragma once

#include "api.hpp"
#include "barc/intake.hpp"
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

extern std::vector<float> armPositions;

namespace barc {

enum GoalScorePosition { LONG_GOAL = 0, MIDDLE_GOAL };
enum ArmPosition { DOWN = 0, INTAKE_STOP, HALF_LONG, HALF_MIDDLE, LONG, MIDDLE };

class Arm {
public:
  Arm(pros::Motor &motor, pros::Rotation &rotation, Intake &intake);

  ArmPosition getTargetPosition();
  double getActualRotation();

  void setGoalScorePosition(GoalScorePosition position);
  GoalScorePosition getGoalScorePosition();

  void setTargetPosition(ArmPosition position);

  void moveArmToPosition();
  void moveArmWithVoltage();

  void score();
  void score(int armSpeed);

  // configuration

  void setArmHalfScoreEnabled(bool halfScoreEnabled);
  bool getArmHalfScoreEnabled();

  void setArmVoltage(int armVoltage);
  int getArmVoltage();

  void setArmAutomaticControlEnabled(bool enabled);
  bool getArmAutomaticControlEnabled();

  // task

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();

  void runTask();

private:
  // devices
  pros::Motor &motor;
  pros::Rotation &rotation;
  barc::Intake &intake;

  GoalScorePosition goalScorePosition = LONG_GOAL;
  ArmPosition armPosition = DOWN;

  // configuration
  volatile bool halfScoreEnabled = false;
  volatile int armVoltage = 127;
  volatile bool armAutomaticControlEnabled = false;

  // task
  volatile bool taskEnabled = false;
  pros::Task *armTask = nullptr;
};

} // namespace barc