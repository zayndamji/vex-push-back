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
  void setArmSpeed(int armSpeed);
  void moveArmWithVoltage();

  void setAutoArmEnabled(bool enabled);
  bool getAutoArmEnabled();

  void setAutoOuttake(bool enabled);
  bool getAutoOuttake();

  void score();
  void score(int armSpeed);

  // getters and setters

  void setArmHalfScoreEnabled(bool halfScoreEnabled);
  bool getArmHalfScoreEnabled();

  // task

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();

  void runTask();

private:
  pros::Motor &motor;
  pros::Rotation &rotation;
  barc::Intake &intake;

  bool halfScoreEnabled = false;
  GoalScorePosition goalScorePosition = LONG_GOAL;
  ArmPosition armPosition = DOWN;
  int armSpeed = 127;

  volatile bool taskEnabled = false;
  pros::Task *armTask = nullptr;

  volatile bool autoArmEnabled = false;
  volatile bool autoOuttake = false;
};

} // namespace barc