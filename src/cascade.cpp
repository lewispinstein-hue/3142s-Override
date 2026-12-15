#include "./../include/setup.hpp"
#include "lemlib/exitcondition.hpp"
#include "pros/motors.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <optional>

namespace {
float liftManualPower = 0;
uint32_t liftLastUpdateMs = 0;
bool liftManualActive = false;

std::atomic<bool> liftPIDActive{false};

struct LiftMoveStep {
  float target;
  lemlib::PID* pid;
  lemlib::ExitCondition* exitCondition;
};

std::optional<LiftMoveStep> liftMoveStep;

float slewLiftPower(float target, float elapsedSeconds) {
  // Stop immediately on release; never let the ramp defeat a lower height cap.
  if (target == 0) return liftManualPower = 0;

  const bool reversing = liftManualPower * target < 0;
  const float direction = reversing ? liftManualPower : target;
  const float rate = direction > 0 ? liftRaiseSlew : liftLowerSlew;
  const float step = rate <= 0 ? 254.0f : rate * elapsedSeconds;
  // On a reversal, ramp to zero before accelerating in the other direction.
  const float nextTarget = reversing ? 0 : target;
  liftManualPower += std::clamp(nextTarget - liftManualPower, -step, step);
  if (!reversing && target > 0) liftManualPower = std::min(liftManualPower, target);
  if (!reversing && target < 0) liftManualPower = std::max(liftManualPower, target);
  return liftManualPower;
}

constexpr float staticLiftHeight = 14 + 2.86;
constexpr float stageLength = 11;
constexpr float stageLengthOffset = 1;
constexpr float clawOffset = 5;
constexpr float gearboxHeight = 5.5;
constexpr float maxLiftAngle = 170.5;
const float maxLiftHeightIn = 
  staticLiftHeight + gearboxHeight + clawOffset +
  fabs(stageLength * std::cos(maxLiftAngle * M_PI / 180)) +
  fabs((stageLength + stageLengthOffset) * std::cos(maxLiftAngle * M_PI / 180));

float getLiftHeight(bool inches = false) {
  float avgHeight = (liftMech.get_position(0) + liftMech.get_position(1)) / 2;
  if (inches) return 1 / (liftStartingHeight / (liftStartingHeight - avgHeight)) * maxLiftHeightIn;
  return avgHeight;
}

std::optional<uint32_t> lastScoreMs;
constexpr uint32_t kScoreCooldownMs = 750; // Debounce between successful scores

pros::MutexVar<ScoreSample> latestScoreSample;

struct ScoreAttempt {
  std::optional<ScoreSample> previousSample;
  bool contactDetected = false;
};

ScoreAttempt scoreAttempt;

// Update the lift once and report whether it is in position to release the score.
bool updateScoreLift() {
  static auto& logger = mvlib::Logger::getInstance();

  if (lastScoreMs) {
    if (pros::millis() - *lastScoreMs < kScoreCooldownMs) {
      liftMech.move(0);
      return false;
    }
    lastScoreMs.reset();
  }

  if (scoreAttempt.contactDetected) {
    liftMech.move_velocity(0);
    return true;
  }

  const float avgVelocity =
      (liftMech.get_actual_velocity(0) + liftMech.get_actual_velocity(1)) / 2;
  const auto current0 = liftMech.get_current_draw(0);
  const auto current1 = liftMech.get_current_draw(1);
  if (!std::isfinite(avgVelocity) || current0 == PROS_ERR || current1 == PROS_ERR ||
      current0 < 0 || current1 < 0) {
    scoreAttempt = {};
    liftMech.move_velocity(0);
    return false;
  }

  const ScoreSample sample {
    std::max(-avgVelocity, 0.0f),
    (static_cast<float>(current0) + static_cast<float>(current1)) / 2
  };
  *latestScoreSample.lock() = sample;

  // The first sample seeds the baseline. Compare only after downward motion
  // has been observed, so startup current and acceleration cannot score.
  if (scoreAttempt.previousSample && scoreAttempt.previousSample->downwardSpeed > 0) {
    const auto& previous = *scoreAttempt.previousSample;
    const bool velocitySpike =
        previous.downwardSpeed - sample.downwardSpeed > previous.downwardSpeed * 0.5;
    bool ampSpike = sample.current - previous.current > previous.current * 0.355;
    if (previous.current <= 500) ampSpike = false;

    const float previousProduct = previous.downwardSpeed * previous.current;
    const float currentProduct = sample.downwardSpeed * sample.current;
    const bool productDrop = previousProduct - currentProduct > previousProduct * 0.5;

    if (velocitySpike && (ampSpike || productDrop)) {
      scoreAttempt.contactDetected = true;
      liftMech.move_velocity(0);
      logger.info("Lift contact. Speed: %.1f -> %.1f, Current: %.1f -> %.1f",
                  previous.downwardSpeed, sample.downwardSpeed, previous.current, sample.current);
      return true;
    }
  }

  scoreAttempt.previousSample = sample;
  liftMech.move(-50);
  return false;
}
} // namespace

ScoreSample getScoreSample() {
  return *latestScoreSample.lock();
}

float getLiftHeightInches() {
  return getLiftHeight(true);
}

void liftScoreMacro(uint32_t timeoutMs, bool fromOpcontrol) {
  if (timeoutMs == 0 && !fromOpcontrol) {
    scoreAttempt = {};
    if (!liftPIDActive.load()) liftMech.move(0);
    return;
  }

  liftMoveStep.reset();
  const auto start = pros::millis();
  if (timeoutMs != 0) {
    // Only a continuous controller owns the lift between driver-loop calls.
    liftPIDActive.store(true);
    scoreAttempt = {};
    liftMech.move_velocity(0);
  }

  do {
    const bool readyToScore = updateScoreLift();
    const auto elapsed = pros::millis() - start;
    // Opening the claw takes time and should fit within the autonomous deadline.
    const bool canOpenClaw = timeoutMs == 0 ||
        (elapsed < timeoutMs && kClawOpenTimeMs <= timeoutMs - elapsed);
    if (readyToScore && canOpenClaw) {
      liftMech.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
      liftMech.brake();
      openClaw();
      lastScoreMs = pros::millis();
      scoreAttempt = {};
      if (timeoutMs != 0) liftPIDActive.store(false);
      mvlib::Logger::getInstance().info("Score macro finished scoring");
      return;
    }

    if (timeoutMs == 0) return;

    if (elapsed >= timeoutMs) break;
    pros::delay(std::min<uint32_t>(25, timeoutMs - elapsed));
  } while (pros::millis() - start < timeoutMs);

  scoreAttempt = {};
  liftPIDActive.store(false);
  liftMech.move_velocity(0);
}

lemlib::ExitCondition liftGenericStall(0.1, 100);
lemlib::ExitCondition liftLowerStall(0.35, 200);
lemlib::ExitCondition liftPIDRaiseStall(0.2, 250);
lemlib::ExitCondition liftPIDLowerStall(0.75, 250);

void moveLiftToPos(float height, uint32_t timeout, LiftMoveParams params, bool async) {
  static auto& logger = mvlib::Logger::getInstance();
  liftPIDActive.store(true);

  if (async && timeout != 0) {
    pros::Task _([=]() {
      moveLiftToPos(height, timeout, params, false);
    });
    pros::delay(10); // delay to give the task time to start
    return;
  }

  lemlib::ExitCondition* currentExitCondition = nullptr;
  lemlib::PID* pid = nullptr;

  const uint32_t startTime = pros::millis();
  height = std::clamp(height, 0.0f, maxLiftHeightIn);

  if (timeout == 0 && liftMoveStep && liftMoveStep->target == height) {
    currentExitCondition = liftMoveStep->exitCondition;
    pid = liftMoveStep->pid;
  } else {
    liftMoveStep.reset();
    const float initialDelta = height - getLiftHeight(true);
    if (initialDelta <= 0) currentExitCondition = &liftLowerStall;
    else if (initialDelta > 0) currentExitCondition = &liftPIDLowerStall;
    else currentExitCondition = &liftPIDRaiseStall;

    pid = initialDelta < 0 ? &liftLowerPID : &liftRaisePID;
    currentExitCondition->reset();
    liftGenericStall.reset();
    pid->reset();
    if (timeout == 0) liftMoveStep = LiftMoveStep{height, pid, currentExitCondition};
  }

  do {
    const float liftHeightIn = getLiftHeight(true);
    const float delta = height - liftHeightIn;
    currentExitCondition->update(delta);
    liftGenericStall.update(delta);

    if (currentExitCondition->getExit() ||
        liftGenericStall.getExit() ||
        (fabs(delta) <= params.maxDelta && fabs(liftMech.get_actual_velocity()) < 5)) break;

    float motorPower;
    if (height <= 0) {
      float speedMultiplier = liftHeightIn / maxLiftHeightIn;
      motorPower = -pow(fabs(speedMultiplier), 0.5) * params.minLowerSpeed;
    } else {
      motorPower = pid->update(delta);
    }

    logger.info("Motor Power Raw %.1f", motorPower);
    motorPower = std::clamp(motorPower, params.minSpeed, params.maxSpeed);
    liftMech.move(motorPower);

    if (timeout == 0) {
      liftPIDActive.store(false);
      return;
    }

    const auto elapsed = pros::millis() - startTime;
    if (elapsed >= timeout) break;
    pros::delay(std::min<uint32_t>(10, timeout - elapsed));
  } while (pros::millis() - startTime < timeout && !currentExitCondition->getExit());

  logger.info("moveLiftToPos finished. Duration: %u, Target height: %.1f, Ending height: %.1f",
              pros::millis() - startTime, height, getLiftHeight(true));
  liftPIDActive.store(false);
  liftMech.move(0); // Clear any residual movement when movement ends expires
}

void liftHandle() {
  const auto now = pros::millis();
  // Reset after inactivity, and cap dt so a delayed loop cannot skip the ramp.
  const bool freshStart = !liftManualActive || now - liftLastUpdateMs > 100;
  const float elapsedSeconds = freshStart ? 0.01f :
      std::min(now - liftLastUpdateMs, uint32_t{50}) / 1000.0f;
  if (freshStart) liftManualPower = 0;
  liftLastUpdateMs = now;

  const bool raising = controller.get_digital(DIGITAL_R1);
  const bool lowering = controller.get_digital(DIGITAL_R2);
  const bool bringToFloor = controller.get_digital(DIGITAL_B);
  if (!bringToFloor || raising) liftMoveStep.reset();

  if (!raising && !lowering && !bringToFloor) {
    liftManualActive = false;
    liftManualPower = 0;
    if (controller.get_digital(DIGITAL_A)) liftScoreMacro(0, true);
    else if (!controller.get_digital(DIGITAL_L2)) liftMech.move(0);
    return;
  }
  liftManualActive = true;
  scoreAttempt = {};

  float targetPower = liftLowerPower;
  liftMech.set_current_limit_all(2500);
  if (raising) {
    // Homing sets the top to zero, so distance remaining is -position.
    const float position = getLiftHeight();
    if (!std::isfinite(position)) {
      liftManualPower = 0;
      liftMech.move(0);
      return;
    }
    const float distanceToTop = liftMaxHeight - position;
    const float speedFactor = std::clamp(distanceToTop / liftSlowdownDistance, 0.0f, 1.0f);
    targetPower = liftRaiseMinPower +
        (liftRaiseMaxPower - liftRaiseMinPower) * speedFactor;
  } else if (bringToFloor) {
    moveLiftToPos(0, 0);
    return;
  }
  liftMech.move(slewLiftPower(targetPower, elapsedSeconds));
}

void initializeLiftHeight() {
  liftMech.move_voltage(12000);
  pros::delay(100); // let lift start moving

  while (liftMech.get_actual_velocity(0) > 5) {
    if (!std::isfinite(liftMech.get_actual_velocity(0))) break;

    // Wait until lift is done moving up
    pros::delay(20);
  }
  pros::delay(100); // Let motors relax before taring
  liftMech.tare_position_all();
  liftMech.move_voltage(0);
}
