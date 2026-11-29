#include "colorseek.hpp"

#include "lemlib/logger/logger.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"

#include <atomic>
#include <cmath>
#include <cstdint>

namespace colorseek {
namespace {

constexpr std::int32_t loopDelayMs = 10;
constexpr std::int32_t minimumProximity = 20;

pros::AbstractMotor* searchMotor = nullptr;
pros::Optical* colorSensor = nullptr;
std::atomic<Color> searchStopColor{RED};
std::atomic<std::int32_t> searchMotorVoltage{-127};
std::atomic<bool> searchActive{false};
pros::Mutex searchMotorMutex;

void enableSensorLed() {
    const std::int32_t setResult = colorSensor->set_led_pwm(100);
    const std::int32_t readback = colorSensor->get_led_pwm();
    if (setResult != PROS_SUCCESS || readback != 100) {
        lemlib::infoSink()->warn(
            "Color sensor LED request failed: set result {}, readback {}",
            setResult, readback);
    }
}

bool matchesColor(Color color, double hue) {
    switch (color) {
        case BLUE:
            return hue >= 155 && hue <= 190;
        case RED:
            return hue >= 1 && hue <= 15;
        case YELLOW:
            return hue >= 40 && hue <= 50;
    }

    return false;
}

} // namespace

void initialize(pros::AbstractMotor& motor, pros::Optical& sensor) {
    searchMotor = &motor;
    colorSensor = &sensor;
    enableSensorLed();

    static pros::Task searchTask([] {
        while (true) {
            if (searchActive.load()) {
                const double hue = colorSensor->get_hue();
                const std::int32_t proximity = colorSensor->get_proximity();
                std::int32_t motorVoltage = 0;
                if (std::isfinite(hue) && proximity >= minimumProximity &&
                    !matchesColor(searchStopColor.load(), hue) &&
                    (matchesColor(BLUE, hue) || matchesColor(YELLOW, hue))) {
                    motorVoltage = searchMotorVoltage.load();
                }

                searchMotorMutex.take();
                if (searchActive.load()) {
                    searchMotor->move(motorVoltage);
                }
                searchMotorMutex.give();
            }
            pros::delay(loopDelayMs);
        }
    });
}

bool spinUntil(Color color, std::int32_t motorVoltage,
               std::int32_t timeoutMs) {
    if (searchMotor == nullptr || colorSensor == nullptr) {
        return false;
    }
    if (timeoutMs <= 0) {
        return false;
    }

    enableSensorLed();
    searchMotor->move(motorVoltage);
    for (std::int32_t elapsedMs = 0; elapsedMs < timeoutMs;
         elapsedMs += loopDelayMs) {
        const double hue = colorSensor->get_hue();
        if (std::isfinite(hue) && matchesColor(color, hue)) {
            searchMotor->move(0);
            return true;
        }

        pros::delay(loopDelayMs);
    }

    searchMotor->move(0);
    return false;
}

bool toggleSearch(Color stopColor, std::int32_t motorVoltage) {
    if (searchMotor == nullptr || colorSensor == nullptr) {
        return false;
    }

    searchMotorMutex.take();
    const bool wasActive = searchActive.load();
    if (wasActive) {
        searchActive.store(false);
        searchMotor->move(0);
    } else {
        searchStopColor.store(stopColor);
        searchMotorVoltage.store(motorVoltage);
        enableSensorLed();
        searchActive.store(true);
    }
    searchMotorMutex.give();
    return !wasActive;
}

bool isSearching() {
    return searchActive.load();
}

} // namespace colorseek
