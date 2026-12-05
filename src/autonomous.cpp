#include "setup.hpp"
void RightMatch() {
auto& logger = mvlib::Logger::getInstance();
chassis.setPose(62, 6.5, 270);
setClawAction(ClawState::CLOSED);
logger.addWaypoint("First Pin Pickup loc", {
  .tarX = 28,
  .tarY = 21,
  .tarT = 300,
  .timeoutMs = 5000_mvMs,
  .linearTol = 1,
  .thetaTol = 8
});
logger.info("Starting 'Right Match' at %d", pros::millis());
setToggleState(ToggleState::SPINNING);
pros::delay(250);
pros::delay(100);
setToggleState(ToggleState::OFF);
chassis.moveToPoint(53, 7.5, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 1});
chassis.turnToHeading(330, 900, {.maxSpeed = 127, .minSpeed = 1});
chassis.waitUntil(4); // distance in "
moveLiftToPos(
ALLIANCE_GOAL_HEIGHT + SAFETY_HEIGHT_MARGIN,
1000, true); // height in "
chassis.moveToPoint(48.5, 18, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.moveToPoint(50, 13, 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 40}, false);
chassis.turnToHeading(270, 2000, {.maxSpeed = 127, .minSpeed = 40}, false);
chassis.waitUntilDone();
moveLiftToPos(0, 2000, true);
chassis.moveToPoint(35, 16, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 50}, false);
setClawAction(ClawState::OPEN);
chassis.moveToPoint(28, 21, 4000, {.forwards = true, .maxSpeed = 20, .minSpeed = 0}, false);
chassis.waitUntilDone();
setClawAction(ClawState::CLOSED);
moveLiftToPos(
ALLIANCE_GOAL_HEIGHT + PIN_HEIGHT * 0.5 + SAFETY_HEIGHT_MARGIN,
1000, true); // height in "
chassis.turnToHeading(90, 1000, {.maxSpeed = 127, .minSpeed = 0}, false);
chassis.moveToPoint(41.5, 23.5, 2000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.waitUntilDone();
pros::delay(100);
return;
}
