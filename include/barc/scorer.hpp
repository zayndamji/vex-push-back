#pragma once

#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"

extern std::vector<float> armTargetPositions;

namespace barc {

enum ArmTargetGoal { LONG_GOAL = 0, MIDDLE_GOAL };
enum ArmTargetPosition { DOWN = 0, ABOVE_DOWN, HALF_LONG, HALF_MIDDLE, LONG, MIDDLE, INTAKE_STOP };
enum IntakeDirection { INTAKE = 0, OUTTAKE, OFF };

class Scorer {
public:
  Scorer(pros::MotorGroup &intakeMotors, pros::Motor &armMotor, pros::Rotation &rotation);

  // arm control

  void moveArmToPosition();
  void moveIntake();

  void moveArmWithVoltage(int voltage);
  void moveIntakeWithVoltage(int voltage);

  void score();
  void score(int armSpeed);

  // configuration

  ArmTargetPosition getArmTargetPosition();
  void setArmTargetPosition(ArmTargetPosition armTargetPosition);
  double getArmActualRotation();

  void setArmTargetGoal(ArmTargetGoal armTargetGoal);
  ArmTargetGoal getArmTargetGoal();

  void setArmHalfScoreEnabled(bool armHalfScoreEnabled);
  bool getArmHalfScoreEnabled();

  void setArmAutomaticControlEnabled(bool armAutomaticControlEnabled);
  bool getArmAutomaticControlEnabled();

  void setIntakeDirection(IntakeDirection intakeDirection);
  IntakeDirection getIntakeDirection();

  void setScorerVoltage(int scorerVoltage);
  int getScorerVoltage();

  void setIntakeVoltage(int intakeVoltage);
  int getIntakeVoltage();

  void setAutoIntake(bool autoIntake);
  bool getAutoIntake();

  void setAutoOuttake(bool autoOuttake);
  bool getAutoOuttake();

  // overrides

  void setHoodOverrideEnabled(bool hoodOverrideEnabled);
  bool getHoodOverrideEnabled();

  // task

  void setTaskEnabled(bool taskEnabled);
  bool getTaskEnabled();

  void runTask();

private:
  // devices
  pros::MotorGroup &intakeMotors;
  pros::Motor &armMotor;
  pros::Rotation &rotation;

  // configuration
  ArmTargetPosition armTargetPosition = DOWN;
  ArmTargetGoal armTargetGoal = LONG_GOAL;
  volatile bool armHalfScoreEnabled = false;
  volatile bool armAutomaticControlEnabled = false;
  volatile IntakeDirection intakeDirection = OFF;
  volatile int scorerVoltage = 127;
  volatile int intakeVoltage = 127;
  volatile bool autoIntake = false;
  volatile bool autoOuttake = true;

  // overrides
  volatile bool hoodOverrideEnabled = false;

  // task
  volatile bool taskEnabled = false;
  pros::Task *task = nullptr;
};

} // namespace barc