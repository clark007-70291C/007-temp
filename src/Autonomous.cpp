#include "Autonomous.hpp"

#include "lemlib/api.hpp"
#include "brain_screen.hpp"
#include "colorseek.hpp"
#include "dsr.hpp"
#include "liftpid.hpp"
#include "piston.hpp"
#include "pros/misc.hpp"
#include "pros/motors.hpp"
#include "purepursuit.hpp"
#include "ramsete.hpp"

extern pros::Controller controller;
extern pros::Motor RAT;
extern pros::Motor TOGGLE;
extern lemlib::Chassis chassis;

purepursuit::Config purePursuitConfig{
    .lookaheadInches = 8.0,
    .maximumLinearVelocity = 20.0,
    .trackWidthInches = 12.0,
    .wheelDiameterInches = 2.75,
    .maximumMotorRpm = 450.0,
    .waypointToleranceInches = 1.5,
    .endpointToleranceInches = 1.0,
    .timeoutMilliseconds = 5000
};

ramsete::Config skillsRamseteConfig{
    .trackWidthInches = 12.0,
    .wheelDiameterInches = 2.75,
    .maximumMotorRpm = 450.0,
    .waypointToleranceInches = 1.5,
    .finalPositionToleranceInches = 1.0,
    .finalHeadingToleranceDegrees = 3.0,
    .finalSettleTimeoutSeconds = 1.5
};

namespace Autonomous {

void closeSide() {
    colorseek::toggleSearch(colorseek::RED, -127);
    pros::delay(1000);
    RAT.move(10);
    liftpid::moveTo(3.25);
    chassis.moveToPoint(0, 15, 700);
    pros::delay(100);
    chassis.turnToHeading(90, 1000, {.maxSpeed = 60});
    pros::delay(150);
    chassis.moveToPoint(.75, 21, 700, {.maxSpeed = 80});
    chassis.waitUntilDone();
    RAT.move(-127);
    pros::delay(200);
    chassis.moveToPoint(-8, 20, 400, {.forwards = false});
    pros::delay(600);
    RAT.move(0);
    pros::delay(150);
    liftpid::moveTo(0.0);
    pros::delay(100);

    chassis.turnToPoint(6, 31, 1000);
    pros::delay(300);
    RAT.move(85);
    chassis.moveToPoint(6, 31, 1000, {.maxSpeed = 90});
    chassis.waitUntilDone();
    liftpid::moveTo(7.5);
    pros::delay(200);
    chassis.moveToPoint(12, 38, 700);
    pros::delay(200);
    chassis.turnToPoint(14, 36, 1000, {.maxSpeed = 70});

    chassis.moveToPoint(14, 35, 1000, {.maxSpeed = 50});
    pros::delay(1000);
    RAT.move(-127);
    pros::delay(400);

    chassis.moveToPoint(15, 52, 1000, {.forwards = false});

    liftpid::moveTo(0.0);
    RAT.move(0);
    pros::delay(100);
    chassis.turnToPoint(27, 32, 1000);
    pros::delay(100);
    RAT.move(80);
    chassis.moveToPoint(27, 32, 700, {.maxSpeed = 90});

    chassis.moveToPoint(33, 25.5, 700, {.maxSpeed = 60});
    chassis.waitUntilDone();
    liftpid::moveTo(13.5);
    chassis.turnToPoint(30, 23, 400, {.maxSpeed = 75});

    chassis.moveToPoint(29, 23, 700, {.maxSpeed = 80});
    pros::delay(1200);
    RAT.move(-127);
    pros::delay(800);
    RAT.move(0);
    chassis.waitUntilDone();
    chassis.moveToPoint(46, 24, 1000, {.forwards = false});
    pros::delay(100);
    liftpid::moveTo(0.0);
    chassis.turnToPoint(56, 17, 1000);
    RAT.move(90);

    pros::delay(1000);
    chassis.moveToPoint(46, 17, 1000, {.maxSpeed = 70});
    chassis.waitUntilDone();
    chassis.moveToPoint(56, 24, 1000, {.forwards = false});
    pros::delay(10000);
}

void farSide() {
    colorseek::toggleSearch(colorseek::RED, -127);
    pros::delay(1000);
    liftpid::moveTo(3.25);
    chassis.moveToPoint(0, 15, 700);
    pros::delay(100);
    chassis.turnToHeading(90, 1000, {.maxSpeed = 60});
    pros::delay(150);
    chassis.moveToPoint(.75, 21, 700, {.maxSpeed = 80});
    chassis.waitUntilDone();
    RAT.move(-127);
    pros::delay(200);
    chassis.moveToPoint(-8, 20, 400, {.forwards = false});
    pros::delay(600);
    RAT.move(0);
    pros::delay(150);
    liftpid::moveTo(0.0);
    pros::delay(100);

    chassis.turnToPoint(6, 31, 1000);
    pros::delay(300);
    RAT.move(85);
    chassis.moveToPoint(6, 31, 1000, {.maxSpeed = 90});
    chassis.waitUntilDone();
    liftpid::moveTo(7.5);
    pros::delay(200);
    chassis.moveToPoint(12, 38, 700);
    pros::delay(200);
    chassis.turnToPoint(14, 36, 1000, {.maxSpeed = 70});

    chassis.moveToPoint(14, 35, 1000, {.maxSpeed = 50});
    pros::delay(1000);
    RAT.move(-127);
    pros::delay(400);

    chassis.moveToPoint(15, 52, 1000, {.forwards = false});

    liftpid::moveTo(0.0);
    RAT.move(0);
    pros::delay(100);
    chassis.turnToPoint(27, 32, 1000);
    pros::delay(100);
    RAT.move(80);
    chassis.moveToPoint(27, 32, 700, {.maxSpeed = 90});
    chassis.moveToPoint(33, 25.5, 700, {.maxSpeed = 60});
    chassis.waitUntilDone();
    liftpid::moveTo(14.5);
    chassis.turnToPoint(30, 23, 400, {.maxSpeed = 75});

    chassis.moveToPoint(29, 23, 700, {.maxSpeed = 80});
    pros::delay(1200);
    RAT.move(-127);
    pros::delay(10000);
}

void skills() {
    // Add the skills route here.
}

void runSelected() {
    switch (brain_screen::getSelectedAutonRoutine()) {
        case brain_screen::AutonRoutine::CLOSE:
            closeSide();
            break;
        case brain_screen::AutonRoutine::FAR:
            farSide();
            break;
        case brain_screen::AutonRoutine::SKILLS:
            skills();
            break;
    }
}

void runForButton(pros::controller_digital_e_t button) {
    if (!controller.get_digital_new_press(button) || pros::competition::is_connected() ||
        brain_screen::isAngularAutoTuning()) {
        return;
    }

    chassis.setPose(0, 0, 0);
    liftpid::tarePosition();
    runSelected();
    liftpid::stop();
}

} // namespace Autonomous
