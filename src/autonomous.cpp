#include "setup.hpp"
void RightSideMatch() {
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
pros::delay(100);
setToggleState(ToggleState::SPINNING);
chassis.moveToPoint(53, 7.5, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 1});
chassis.turnToHeading(330, 900, {.maxSpeed = 127, .minSpeed = 1});
chassis.waitUntil(4); // distance in "
moveLiftToPos(10); // height in "
chassis.moveToPoint(48.5, 18, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(600); // param is timeout
chassis.moveToPoint(50, 13, 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 40}, false);
chassis.turnToHeading(270, 2000, {.maxSpeed = 127, .minSpeed = 40}, false);
chassis.waitUntilDone();
moveLiftToPos(-1);
chassis.moveToPoint(35, 16, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 50}, false);
setClawAction(ClawState::OPEN);
chassis.moveToPoint(28, 21, 4000, {.forwards = true, .maxSpeed = 20, .minSpeed = 0}, false);
setClawAction(ClawState::CLOSED);
moveLiftToPos(20); // height in "
chassis.turnToHeading(90, 1000, {.maxSpeed = 127, .minSpeed = 0}, false);
chassis.moveToPoint(41.5, 23.5, 2000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
liftScoreMacro(600); // param is timeout
chassis.waitUntilDone();
pros::delay(100);
return;
}
