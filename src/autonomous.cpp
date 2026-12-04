#include "setup.hpp"
void LeftSideRed() {
auto& logger = mvlib::Logger::getInstance();
chassis.setPose(-6.5, -62, 0);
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
chassis.moveToPoint(-7.5, -53, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 1});
chassis.turnToHeading(300, 900, {.maxSpeed = 127, .minSpeed = 1});
chassis.waitUntil(4); // distance in "
moveLiftToPos(6, 5000, true); // height in "
chassis.moveToPoint(-18, -48.5, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.moveToPoint(-13, -50, 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 40}, false);
chassis.turnToHeading(0, 2000, {.maxSpeed = 127, .minSpeed = 40}, false);
chassis.waitUntilDone();
moveLiftToPos(0, 5000, true);
chassis.moveToPoint(-16, -35, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 50}, false);
setClawAction(ClawState::OPEN);
chassis.moveToPoint(-21, -28, 4000, {.forwards = true, .maxSpeed = 20, .minSpeed = 0}, false);
chassis.waitUntilDone();
setClawAction(ClawState::CLOSED);
moveLiftToPos(18, 5000, true); // height in "
chassis.turnToHeading(180, 1000, {.maxSpeed = 127, .minSpeed = 0}, false);
chassis.moveToPoint(-23.5, -41.5, 2000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.waitUntilDone();
pros::delay(100);
return;
}
