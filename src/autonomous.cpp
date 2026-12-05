#include "setup.hpp"
void Skills() {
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
moveLiftToPos(6, 5000, true); // height in "
chassis.moveToPoint(48, 18, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.moveToPoint(49, 11, 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 40}, false);
chassis.turnToHeading(300, 2000, {.maxSpeed = 127, .minSpeed = 40}, false);
chassis.waitUntilDone();
moveLiftToPos(0, 5000, true);
chassis.moveToPoint(33.75, 17.5, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 50}, false);
setClawAction(ClawState::OPEN);
chassis.moveToPoint(28, 21, 4000, {.forwards = true, .maxSpeed = 20, .minSpeed = 0}, false);
chassis.waitUntilDone();
setClawAction(ClawState::CLOSED);
moveLiftToPos(12, 5000, true); // height in "
chassis.moveToPoint(41.5, 23.5, 2000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.moveToPoint(35, 25.5, 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 40}, false);
chassis.turnToHeading(50, 2000, {.maxSpeed = 127, .minSpeed = 40}, false);
chassis.waitUntilDone();
moveLiftToPos(0, 5000, true);
chassis.moveToPoint(41, 37.25, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 30}, false);
setClawAction(ClawState::OPEN);
chassis.moveToPoint(44.5, 43, 4000, {.forwards = true, .maxSpeed = 20, .minSpeed = 0}, false);
chassis.waitUntilDone();
setClawAction(ClawState::CLOSED);
moveLiftToPos(26); // height in "
chassis.moveToPoint(47, 28.5, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.moveToPoint(47, 50.5, 1800, {.forwards = false, .maxSpeed = 127, .minSpeed = 127}, false);
chassis.swingToHeading(105, lemlib::DriveSide::RIGHT, 1000, {.maxSpeed = 127, .minSpeed = 127});
moveLiftToPos(0, 5000, true);
chassis.waitUntilDone();
chassis.moveToPoint(56.5, 58, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 50}, false);
setClawAction(ClawState::OPEN);
chassis.moveToPoint(63, 58, 1500, {.forwards = true, .maxSpeed = 40, .minSpeed = 0}, false);
chassis.waitUntilDone();
setClawAction(ClawState::CLOSED);
chassis.moveToPoint(52.5, 58.5, 1200, {.forwards = false, .maxSpeed = 127, .minSpeed = 40}, false);
chassis.turnToHeading(185, 800, {.maxSpeed = 127, .minSpeed = 40}, false);
chassis.moveToPoint(47.5, 35, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 50}, false);
chassis.turnToHeading(180, 2000, {.maxSpeed = 127, .minSpeed = 50}, false);
chassis.waitUntil(10); // distance in "
moveLiftToPos(38); // height in "
chassis.moveToPoint(46.75, 28.5, 4000, {.forwards = true, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.turnToHeading(180, 2000, {.maxSpeed = 127, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.waitUntilDone();
pros::delay(100);
return;
}
