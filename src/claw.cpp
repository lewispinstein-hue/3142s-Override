#include "./../include/setup.hpp"
#include "pros/rtos.h"
#include <atomic>
#include <cstdlib>

std::atomic<ClawState> currentClawState {ClawState::CLOSED};
ClawState getClawState() {
  return currentClawState.load();
}

void setClawState(ClawState state) {
  currentClawState.store(state);
}

constexpr int kClawOpenVelocity = 200;
constexpr int kClawKeepOpenPower = 2000;

constexpr int kClawCloseVoltage = 12000;

void openClaw() {
  auto& logger = mvlib::Logger::getInstance();

  claw.move_velocity(-kClawOpenVelocity);
  pros::delay(kClawOpenTimeMs);
  claw.move_voltage(-kClawKeepOpenPower);
  claw.set_current_limit(1200);
  setClawState(ClawState::OPEN);
}

void closeClaw() {
  // Normal closing remains strong and continuous to retain objects.
  claw.set_current_limit(1100);
  claw.move_voltage(kClawCloseVoltage);
  setClawState(ClawState::CLOSED);
}

void relaxClaw() {
  claw.move_velocity(0);
  setClawState(ClawState::RELAXED);
}

void setClawAction(ClawState action) {
  switch (action) {
    case ClawState::OPEN:    openClaw();  break;
    case ClawState::CLOSED:  closeClaw(); break;
    case ClawState::RELAXED: relaxClaw(); break;
    default: break;
  }
}

void controllerClawHandle() {
  ClawState currentState = getClawState();

  if (controller.get_digital_new_press(DIGITAL_L2)) {
    if (getClawState() == ClawState::CLOSED) {
      setClawAction(ClawState::OPEN);
      return;
    } else if (getClawState() == ClawState::OPEN) {
      setClawAction(ClawState::RELAXED);
      return;
    }
    setClawAction(ClawState::OPEN);
    
    pros::Task closeClawTask{[=]() {
      pros::delay(100);
      if (!controller.get_digital(DIGITAL_L2)) {
        // Button released right after click, keep open
        return;
      }
      while (controller.get_digital(DIGITAL_L2)) {
        liftMech.move(-50);
        pros::delay(10);
      }
      claw.move_voltage(kClawCloseVoltage);
      setClawState(ClawState::CLOSED);
      pros::delay(100);
      liftMech.move(0);
    }};

  } else if (controller.get_digital_new_press(DIGITAL_L1)) {
    setClawAction(currentState == ClawState::CLOSED ? ClawState::RELAXED : ClawState::CLOSED);
  }
}
