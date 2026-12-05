#pragma once

#include "main.h"
#include "drive.hpp"
#include "pros/adi.hpp"
#include "screen.hpp"
#include "lemlib/api.hpp"

#define MVLIB_USE_SIMPLES
#include "mvlib/api.hpp"
#include "mvlib/Optional/lemlib.hpp"

extern pros::MotorGroup leftDrivetrain;
extern pros::MotorGroup rightDrivetrain;

extern pros::Rotation horizontalOdom;
extern pros::Rotation verticalOdom;
extern pros::IMU imu1;
extern pros::IMU imu2;

extern lemlib::Drivetrain drivetrain;
extern lemlib::Chassis chassis;

extern pros::Controller controller;

extern pros::Motor toggle;
enum class ToggleState {
  SPINNING,
  OFF
};

void handleToggle();
ToggleState getToggleState();
void setToggleState(ToggleState state);

extern pros::MotorGroup liftMech;
extern pros::Motor claw;

void liftHandle();
void initializeLiftHeight();
// Zero runs one step gated by A. A positive timeout in milliseconds runs without A.
void liftScoreMacro(uint32_t timeoutMs = 0);

struct ScoreSample {
  float downwardSpeed = 0;
  float current = 0;
};

// A synchronized copy of the most recent valid scoring-controller sample.
ScoreSample getScoreSample();
float getLiftHeightInches();
void initializeDebugWatches();

constexpr uint32_t kClawOpenTimeMs = 150;
void openClaw();
void closeClaw();
void relaxClaw();
void controllerClawHandle();

enum class ClawState {
  OPEN,
  CLOSED,
  RELAXED
};

void setClawState(ClawState state);
ClawState getClawState();
void setClawAction(ClawState action);


enum class LiftHeightSteps {
  MatchLoad, /* Height to pick up from match load */
  Floor = MatchLoad, /* Height to pick up from floor */
  AllianceGoalEmpty, /* Height to drop pins into alliance goal */
  NeutralGoalEmpty,  /* Height to drop pins into neutral goal */
  NeutralGoal1,      /* Height to drop pins into neutral/alliance goal with 1 pin */
  NeutralGoal2,      /* Height to drop pins into neutral/alliance goal with 2 pins */
  NeutralGoal3,      /* Height to drop pins into neutral/alliance goal with 3 pins */
  NeutralGoal4       /* Height to drop pins into neutral/alliance goal with 4 pins */
};

// Encoder degrees after initializeLiftHeight() homes and tares at the TOP.
constexpr float liftStartingHeight = -210;
constexpr float liftMaxHeight = 0;

// Lift is only ever raised using PID, so only one is needed
extern lemlib::PID liftRaisePID;
extern lemlib::PID liftLowerPID;
// Zero performs one immediate step. Repeat calls to continue the move.
// A positive timeout runs until completion or timeout, optionally in a task.
void moveLiftToPos(float height, uint32_t timeout = UINT32_MAX, bool async = false);

// Manual lift tuning. Slow down over the final 400 motor degrees of travel.
constexpr float liftSlowdownDistance = 400;
constexpr float liftRaiseMaxPower = 120;
constexpr float liftRaiseMinPower = 60;
constexpr float liftLowerPower = -80;
// Motor power units per second (0 disables slew for that direction).
// At the normal 10 ms loop, these allow changes of 4 up / 6 down.
constexpr float liftRaiseSlew = 400;
constexpr float liftLowerSlew = 600;


extern void RightSideMatch();
