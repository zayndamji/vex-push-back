#pragma once

#include "barc/intake.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"

namespace barc {

enum ArmState {
  IDLE_DOWN = 0,
  LOADING,
  LOADING_FROM_TOP,
  SCORING_NEUTRAL,
  KNOCKING_OVER,
  SCORING_ALLIANCE,
  IDLE_UP,
  ABOVE_LOADING,
  ABOVE_SCORING_ALLIANCE,
  LOWEST_POSITION,
  TOP_OF_NEUTRAL,
  ABOVE_GOAL,
  SCORING_GOAL
};

class Arm {
public:
  Arm(pros::MotorGroup &motors, pros::Rotation &rotation, barc::Intake &intake);

  void setState(ArmState state);
  ArmState getState();

  ArmState nextState();
  ArmState prevState();

  void moveArm();
  void move(std::int32_t voltage);

  void setEnabled(bool enabled);
  bool isEnabled();

  void setTaskEnabled(bool taskEnabled);
  void run();

private:
  pros::MotorGroup &motors;
  pros::Rotation &rotation;
  barc::Intake &intake;

  ArmState state;

  bool enabled = true;

  bool taskEnabled = false;
  pros::Task *armTask = nullptr;
};

} // namespace barc