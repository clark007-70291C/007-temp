#pragma once

#include "pros/misc.hpp"

namespace Autonomous {

void closeSide();
void farSide();
void skills();
void runSelected();
void runForButton(pros::controller_digital_e_t button);

} // namespace Autonomous
