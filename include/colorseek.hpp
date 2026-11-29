#pragma once

#include "pros/optical.hpp"
#include "pros/abstract_motor.hpp"

#include <cstdint>

namespace colorseek {

enum Color {
    BLUE,
    RED,
    YELLOW
};

// Connect this helper to the motor and optical sensor once in initialize().
void initialize(pros::AbstractMotor& motor, pros::Optical& sensor);

// Spin the connected motor until the requested color is seen.
// Returns false if the color is not detected within 5 seconds.
// Example: colorseek::spinUntil(colorseek::BLUE);
bool spinUntil(Color color, std::int32_t motorVoltage = 127,
               std::int32_t timeoutMs = 5000);

// Toggle continuous color seeking. The motor runs for nearby non-stop colors,
// stops on stopColor or when no color is near, and keeps searching until toggled off.
bool toggleSearch(Color stopColor = RED, std::int32_t motorVoltage = -127);

// True while continuous color searching is enabled.
bool isSearching();

} // namespace colorseek
