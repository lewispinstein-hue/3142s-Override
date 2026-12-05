#include "./../include/setup.hpp"
#include "lemlib/chassis/chassis.hpp"

void captureBoomerang(const char* runId,
                      lemlib::Pose p,
                      int timeoutMs,
                      lemlib::MoveToPoseParams params);

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
  leftDrivetrain.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  rightDrivetrain.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  claw.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  initializeLiftHeight();
  auto& logger = mvlib::Logger::getInstance();

  logger.setRobot({
    .leftDrivetrain = &leftDrivetrain,
    .rightDrivetrain = &rightDrivetrain
  }, false);

  logger.setTimings({
    .terminalPollingRate = 80_mvMs,
  });
  mvlib::setOdom(&chassis);
  logger.setBuildDate(__DATE__);
  logger.setMinLogLevel(LogLevel::DEBUG);
  // logger.setDefaultWatches({true, true, true});
  logger.setLoggingLocation("/DemoRouteFromRobot.log", 
    MissingFolderPolicy::useRoot, 
    ExistingFilePolicy::overwrite);

  chassis.calibrate();
  chassis.setPose(0, 0, 0);
  initializeDebugWatches();
  logger.start();
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {

}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */

control::Slew slew{
  20,
  0,
  15,
  15
};

control::ExpoTurnConfig expoTurnConfig{
  1,
  127,
  145,
  120
};

control::Drivetrain controlDrive{
  &leftDrivetrain,
  &rightDrivetrain,
  &controller
};

control::DriveConfig config{
  .slew = slew,
  .expoTurnConfig = expoTurnConfig,
  .driveMode = control::DriveMode::CURVATURE,
  .drivetrain = controlDrive,
  .expoThrottle = 1.4,
  .deadband = 10,
  .desaturateBias = 0.99
};

// Gippity test
void captureBoomerang(const char* runId,
                      lemlib::Pose p,
                      int timeoutMs,
                      lemlib::MoveToPoseParams params) {
    auto& logger = mvlib::Logger::getInstance();

    auto lPID = logger.watch("Linear PID raw", LogLevel::INFO, WatchMode::onInterval, 40_mvMs,
    [] { return chassis.lateralPID.getOutput(); });

    auto aPID = logger.watch("Angular PID raw", LogLevel::INFO, WatchMode::onInterval, 40_mvMs,
        [] { return chassis.angularPID.getOutput(); });

    auto lmV = logger.watch("Left motor mV", LogLevel::INFO, WatchMode::onInterval, 40_mvMs,
        [] { return leftDrivetrain.get_voltage(0); });

    auto rmV = logger.watch("Right motor mV", LogLevel::INFO, WatchMode::onInterval, 40_mvMs,
        [] { return rightDrivetrain.get_voltage(0); });

    auto bmV = logger.watch("Battery mV", LogLevel::INFO, WatchMode::onInterval, 200_mvMs,
        [] { return pros::battery::get_voltage(); });


    pros::delay(1000); // Capture a stationary baseline.

    const auto start = chassis.getPose();
    const auto started = pros::millis();

    logger.info(
        "TEST_START id=%s start=(%.3f,%.3f,%.2f) "
        "target=(%.3f,%.3f,%.2f) lead=%.3f forwards=%d "
        "max=%.1f min=%.1f drift=%.2f earlyExit=%.2f timeout=%d",
        runId, start.x, start.y, start.theta,
        p.x, p.y, p.theta, params.lead, int(params.forwards),
        params.maxSpeed, params.minSpeed,
        params.horizontalDrift, params.earlyExitRange, timeoutMs
    );

    chassis.moveToPose(p.x, p.y, p.theta, timeoutMs, params, false);

    const auto end = chassis.getPose();
    logger.info(
        "TEST_END id=%s elapsedMs=%lu end=(%.3f,%.3f,%.2f)",
        runId, static_cast<unsigned long>(pros::millis() - started),
        end.x, end.y, end.theta
    );

    pros::delay(1000); // Capture any remaining drift.

    lPID.setActive(false);
    aPID.setActive(false);
    lmV.setActive(false);
    rmV.setActive(false);
    bmV.setActive(false);
}

void opcontrol() {
  uint32_t startTime = pros::millis();
  auto& logger = mvlib::Logger::getInstance();

  // pros::delay(2000);
  // chassis.turnToHeading(359, 10000, {.direction = AngularDirection::CW_CLOCKWISE});
  // pros::delay(1000);
  // chassis.moveToPoint(36, 36, 10000);
  // MotionViewAuton();
  
  while (true) {
    liftHandle();
    controllerClawHandle();
    handleToggle();
    control::updateDrive(config);
    if (controller.get_digital_new_press(DIGITAL_UP)){
moveLiftToPos(
ALLIANCE_GOAL_HEIGHT + PIN_HEIGHT + SAFETY_HEIGHT_MARGIN,
1000, true); // height in "
    }

    pros::delay(10);

  }
}
