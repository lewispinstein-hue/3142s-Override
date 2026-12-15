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
void spinToggle(int degrees);

extern pros::MotorGroup liftMech;
extern pros::Motor claw;

void liftHandle();
void initializeLiftHeight();
// Zero runs one step gated by A. A positive timeout in milliseconds runs without A.
void liftScoreMacro(uint32_t timeoutMs, bool fromOpcontrol = false);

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

constexpr float CUP_HEIGHT = 6.5;
constexpr float PIN_HEIGHT = 6.5;
constexpr float ALLIANCE_GOAL_HEIGHT = 0;
constexpr float NEUTRAL_GOAL_HEIGHT = 2.5; // FIND REAL VALUE
constexpr float CENTER_GOAL_HEIGHT = 5.5;
constexpr float SAFETY_HEIGHT_MARGIN = 10;

// Encoder degrees after initializeLiftHeight() homes and tares at the TOP.
constexpr float liftStartingHeight = -210;
constexpr float liftMaxHeight = 0;

// Lift is only ever raised using PID, so only one is needed
extern lemlib::PID liftRaisePID;
extern lemlib::PID liftLowerPID;

struct LiftMoveParams {
  float minSpeed = 0;
  float maxSpeed = 127;
  float minLowerSpeed = 40;
  float earlyExitRange = 0;
  float maxDelta = 0.5;
};

// Zero performs one immediate step. Repeat calls to continue the move.
// A positive timeout runs until completion or timeout, optionally in a task.
void moveLiftToPos(float height, uint32_t timeout,
                   LiftMoveParams params = {}, bool async = false);

// Manual lift tuning. Slow down over the final 50 motor degrees of travel.
constexpr float liftSlowdownDistance = 80;
constexpr float liftRaiseMaxPower = 127;
constexpr float liftRaiseMinPower = 60;
constexpr float liftLowerPower = -80;
// Motor power units per second (0 disables slew for that direction).
// At the normal 10 ms loop, these allow changes of 4 up / 6 down.
constexpr float liftRaiseSlew = 400;
constexpr float liftLowerSlew = 600;


extern void RightMatch();
extern void LeftMatch();
