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

  // arm control

  void moveArmToPosition();
  void moveArmWithVoltage();

  void score();
  void score(int armSpeed);

  // configuration

  ArmPosition getArmTargetPosition();
  void setArmTargetPosition(ArmPosition position);
  double getArmActualRotation();

  void setArmVoltage(int armVoltage);
  int getArmVoltage();

  void setArmTargetGoal(GoalScorePosition position);
  GoalScorePosition getArmTargetGoal();

  void setArmHalfScoreEnabled(bool halfScoreEnabled);
  bool getArmHalfScoreEnabled();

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
  volatile int armVoltage = 127;
  volatile bool halfScoreEnabled = false;
  volatile bool armAutomaticControlEnabled = false;

  // task
  volatile bool taskEnabled = false;
  pros::Task *armTask = nullptr;
};

} // namespace barc