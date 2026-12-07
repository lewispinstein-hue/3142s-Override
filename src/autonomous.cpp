#include "setup.hpp"
void RightMatch() {
auto& logger = mvlib::Logger::getInstance();
chassis.setPose(62, 0, 270);
liftMech.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
logger.info("Starting 'Right Match' at %d", pros::millis());
spinToggle(358); // <-- HERE
pros::delay(50);
while (toggle.get_actual_velocity() > 2) pros::delay(10);
setToggleState(ToggleState::SPINNING);
pros::delay(10);
setToggleState(ToggleState::OFF);
setClawAction(ClawState::CLOSED);
chassis.moveToPoint(53, 7.5, 1000, {.forwards = true, .maxSpeed = 127, .minSpeed = 10});
chassis.waitUntil(4); // distance in "
moveLiftToPos(
ALLIANCE_GOAL_HEIGHT + SAFETY_HEIGHT_MARGIN + PIN_HEIGHT/2,
900, true); // height in "
chassis.moveToPoint(48, 19.5, 2000, {.forwards = true, .maxSpeed = 90, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.moveToPoint(50, 13, 1000, {.forwards = false, .maxSpeed = 127, .minSpeed = 40}, false);
chassis.turnToHeading(270, 900, {.maxSpeed = 127, .minSpeed = 40}, false);
chassis.waitUntilDone();
moveLiftToPos(0, 2000, true);
liftMech.move(-40);
chassis.moveToPoint(35, 16, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 50}, false);
chassis.turnToHeading(300, 500, {.maxSpeed = 127, .minSpeed = 50}, false);
chassis.moveToPoint(28.25, 20.5, 2500, {.forwards = true, .maxSpeed = 15, .minSpeed = 0}, false);
chassis.waitUntilDone();
setClawAction(ClawState::CLOSED);
liftMech.move(0);
moveLiftToPos(
ALLIANCE_GOAL_HEIGHT + PIN_HEIGHT + SAFETY_HEIGHT_MARGIN,
1100, true); // height in "
chassis.turnToHeading(90, 1000, {.maxSpeed = 90, .minSpeed = 0}, false);
chassis.moveToPoint(42.5, 23.25, 1500, {.forwards = true, .maxSpeed = 80, .minSpeed = 0}, false);
chassis.waitUntilDone();
liftScoreMacro(800); // param is timeout
chassis.moveToPoint(34, 23.5, 4000, {.forwards = false, .maxSpeed = 127, .minSpeed = 0}, false);
chassis.turnToHeading(90, 2000, {.maxSpeed = 127, .minSpeed = 0}, false);
liftMech.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
chassis.waitUntilDone();
pros::delay(100);
return;
}
