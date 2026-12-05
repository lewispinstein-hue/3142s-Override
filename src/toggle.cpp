#include "./../include/setup.hpp"
#include "pros/rtos.h"
#include <atomic>
#include <cstdlib>

namespace {
std::atomic<ToggleState> currentToggleState {ToggleState::OFF};
} // namespace

void handleToggle() {
  if (controller.get_digital_new_press(DIGITAL_X)) {
    setToggleState(getToggleState() == ToggleState::SPINNING ? ToggleState::OFF : ToggleState::SPINNING);
  }
}

void spinToggle(int degrees) {
  // Convert degrees into motor ticks
  const int normDeg = degrees * (36/12);
  toggle.move_relative(normDeg, 200);
}

ToggleState getToggleState() {
  return currentToggleState.load();
}

void setToggleState(ToggleState state) {
  currentToggleState.store(state);
  toggle.move(state == ToggleState::SPINNING ? 127 : 0);
}
