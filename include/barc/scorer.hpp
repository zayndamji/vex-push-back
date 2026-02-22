#pragma once

#include "api.hpp"
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

extern std::vector<float> armPositions;

namespace barc {

enum GoalScorePosition { LONG_GOAL = 0, MIDDLE_GOAL };
enum ArmPosition { DOWN = 0, INTAKE_STOP, HALF_LONG, HALF_MIDDLE, LONG, MIDDLE };
enum IntakeDirection { INTAKE = 0, OUTTAKE, OFF };

class Scorer {
public:
  Scorer(pros::Motor &motor, pros::Rotation &rotation, pros::adi::Pneumatics &pto);

  // arm control

  void moveArmToPosition();
  void moveIntake();

  void moveArmWithVoltage();

  void score();
  void score(int armSpeed);

  // configuration

  ArmPosition getArmTargetPosition();
  void setArmTargetPosition(ArmPosition position);
  double getArmActualRotation();

  void setArmTargetGoal(GoalScorePosition position);
  GoalScorePosition getArmTargetGoal();

  void setArmHalfScoreEnabled(bool halfScoreEnabled);
  bool getArmHalfScoreEnabled();

  void setArmAutomaticControlEnabled(bool enabled);
  bool getArmAutomaticControlEnabled();

  void setIntakeDirection(IntakeDirection intakeDirection);
  IntakeDirection getIntakeDirection();

  void setVoltage(int voltage);
  int getVoltage();

  void setPTOEnabled(bool ptoEnabled);
  bool getPTOEnabled();

  // task

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();

  void runTask();

private:
  // devices
  pros::Motor &motor;
  pros::Rotation &rotation;
  pros::adi::Pneumatics &pto;

  GoalScorePosition goalScorePosition = LONG_GOAL;
  ArmPosition armPosition = DOWN;

  // configuration
  volatile bool halfScoreEnabled = false;
  volatile bool armAutomaticControlEnabled = false;
  volatile IntakeDirection intakeDirection = OFF;
  volatile int voltage = 127;
  volatile bool ptoEnabled = false;

  // task
  volatile bool taskEnabled = false;
  pros::Task *armTask = nullptr;
};

} // namespace barc