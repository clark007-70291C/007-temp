#include "liftpid.hpp"

#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>

namespace liftpid {
namespace {
//put the motors that u want to use the lift pid in here and the rotation sensor 
pros::MotorGroup motors({16, -17}, pros::MotorGearset::blue);
pros::Rotation rotation(-15);

std::atomic<double> targetCentiDegrees{0};
std::atomic<bool> pidEnabled{false};
std::atomic<bool> targetActive{false};
std::atomic<bool> resetVelocity{true};
bool isCoasting = false;

// Provisional calibration: assumes two motor turns raise the lift 45 inches.
constexpr double liftMaxHeightInches = 45.0;
constexpr double motorRotationsToMaxHeight = 0.75;
constexpr double motorGearTeeth = 20.0;
constexpr double liftGearTeeth = 60.0;
constexpr double liftGearRotationsToMaxHeight =
    motorRotationsToMaxHeight * motorGearTeeth / liftGearTeeth;
constexpr double inchesPerLiftGearRevolution =
    liftMaxHeightInches / liftGearRotationsToMaxHeight;
constexpr double coastThresholdInches = 5.0;
constexpr double positionGain = 12.0;
constexpr double velocityDamping = 1.5;
constexpr double velocityFilterFactor = 0.25;
constexpr double targetToleranceDegrees = 1.0;
constexpr double targetSettleVelocityDegreesPerSecond = 5.0;

double inchesToCentiDegrees(double inches) {
    return inches * 36000.0 / inchesPerLiftGearRevolution;
}

double centiDegreesToInches(double centiDegrees) {
    return centiDegrees * inchesPerLiftGearRevolution / 36000.0;
}

void updatePositionControl() {
    static double previousPositionDegrees = 0;
    static double filteredVelocityDegreesPerSecond = 0;
    static std::uint32_t previousTime = 0;

    const std::uint32_t currentTime = pros::millis();
    const double positionDegrees = rotation.get_position() / 100.0;
    const bool reset = resetVelocity.exchange(false);
    const double elapsedSeconds =
        reset ? 0 : (currentTime - previousTime) / 1000.0;
    const double measuredVelocityDegreesPerSecond =
        elapsedSeconds > 0
            ? (positionDegrees - previousPositionDegrees) / elapsedSeconds
            : 0;
    if (reset) {
        filteredVelocityDegreesPerSecond = 0;
    } else {
        filteredVelocityDegreesPerSecond +=
            velocityFilterFactor *
            (measuredVelocityDegreesPerSecond -
             filteredVelocityDegreesPerSecond);
    }
    previousPositionDegrees = positionDegrees;
    previousTime = currentTime;

    const double error =
        targetCentiDegrees.load() / 100.0 - positionDegrees;
    if (std::abs(error) < targetToleranceDegrees &&
        std::abs(filteredVelocityDegreesPerSecond) <
            targetSettleVelocityDegreesPerSecond) {
        motors.move(0);
        pidEnabled.store(false);
        return;
    }

    const double requestedPower =
        std::clamp(positionGain * error -
                       velocityDamping * filteredVelocityDegreesPerSecond,
                   -127.0, 127.0);
    motors.move(static_cast<std::int32_t>(std::lround(requestedPower)));
}

} // namespace


void initialize() {
    motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    static pros::Task controllerTask([] {
        while (true) {
            if (pidEnabled.load()) {
                updatePositionControl();
            }
            pros::delay(10);
        }
    });
}

bool moveTo(double heightInches) {
    if (!std::isfinite(heightInches)) {
        return false;
    }

    motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    isCoasting = false;
    targetCentiDegrees.store(inchesToCentiDegrees(heightInches));
    resetVelocity.store(true);
    targetActive.store(true);
    pidEnabled.store(true);
    return true;
}

bool moveTo(Position preset) {
    switch (preset) {
        case BASE:   return moveTo(0.0);
        case FIRST:  return moveTo(1.8);
        case SECOND: return moveTo(9.0);
        case THIRD:  return moveTo(13.5);
        case FOURTH: return moveTo(6.28);
        case FIFTH:  return moveTo(6.86);
        case SIXTH:  return moveTo(7.33);
    }

    return false;
}

void manualControl(double power) {
    double limitedPower = std::clamp(power, -127.0, 127.0);
    if (limitedPower == 0 && targetActive.load()) {
        return;
    }

    if (limitedPower != 0) {
        targetActive.store(false);
        pidEnabled.store(false);
    }

    const double position = rotation.get_position();
    const double heightInches = centiDegreesToInches(position);
    const bool shouldCoast = std::abs(heightInches) < coastThresholdInches;
    if (shouldCoast != isCoasting) {
        motors.set_brake_mode_all(
            shouldCoast ? pros::E_MOTOR_BRAKE_COAST : pros::E_MOTOR_BRAKE_HOLD);
        isCoasting = shouldCoast;
    }

    motors.move(limitedPower);
}

void manualControl(bool raiseButton, bool lowerButton) {
    const double power = raiseButton == lowerButton ? 0 : (raiseButton ? 127 : -127);
    manualControl(power);
}

void stop() {
    pidEnabled.store(false);
    targetActive.store(false);
    motors.move(0);
}

void tarePosition() {
    pidEnabled.store(false);
    targetActive.store(false);
    rotation.set_position(0);
    targetCentiDegrees.store(0);
    resetVelocity.store(true);
    motors.move(0);
}

double getPositionInches() {
    return centiDegreesToInches(rotation.get_position());
}

double getMotorTemperature(std::uint8_t motorIndex) {
    return motors.get_temperature(motorIndex);
}

} // namespace liftpid
