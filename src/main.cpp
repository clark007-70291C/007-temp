#include "lemlib/api.hpp" // IWYU pragma: keep
#include "dsr.hpp"
#include "liftpid.hpp"
#include "colorseek.hpp"
#include "controller_buttons.hpp"
#include "piston.hpp"
#include "pros/misc.h"
#include "pros/motors.hpp"
#include "purepursuit.hpp"
#include "ramsete.hpp"
#include "pros/adi.hpp"
#include "pros/misc.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "main.h"
#include "brain_screen.hpp"
#include "pros/rtos.hpp"
#include "Autonomous.hpp"


// Controller used for driver buttons and joystick input.
pros::Controller controller(pros::E_CONTROLLER_MASTER);
bool ratSpinning = false;
// Robot mechanisms.
pros::adi::DigitalOut Claw('A');
pros::Motor TOGGLE(-4);
pros::Motor RAT(2);

// Drive motors. A negative port number reverses that motor.
pros::MotorGroup leftMotors({-11, -12 },
                            pros::MotorGearset::blue);
pros::MotorGroup rightMotors({ 20,  19}, pros::MotorGearset::blue);
pros::Optical colorSensor(3); // Optical sensor used for color seeking.
// Inertial sensor is used to measure robot heading.
pros::Imu imu(9);

// Odometry tracking wheels. Offsets are measured from the robot's center.
pros::Rotation verticalEnc(13);
pros::Rotation horizontalEnc(18);
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -2.0);
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, 2.0);

// Drivetrain measurements and speed settings.
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              12, // Wheel-to-wheel distance, in inches
                              lemlib::Omniwheel::NEW_275, // 2.75-inch wheels
                              450, // Maximum drivetrain RPM
                              8 // Lateral drift setting
);

// PID settings for straight driving and turning.
lemlib::ControllerSettings linearController(11, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            41.50, // derivative gain (kD)
                                            3, // Integral anti-windup limit
                                            .25, // Small position error, in inches
                                            400, // Time within small error, in ms
                                            .50, // Large position error, in inches
                                            500, // Time within large error, in ms
                                            20 // Maximum acceleration
);

lemlib::ControllerSettings angularController(6, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             42.5, // derivative gain (kD)
                                             0, // Integral anti-windup limit
                                             .25, // Small heading error, in degrees
                                             500, // Time within small error, in ms
                                             2.5, // Large heading error, in degrees
                                             500, // Time within large error, in ms
                                             0// Maximum acceleration
);

// Sensors used to track the robot's position.
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // second vertical wheel (not used)
                            &horizontal, // horizontal tracking wheel
                            nullptr, // second horizontal wheel (not used)
                            &imu // inertial sensor
);

// Make joystick driving easier to control at low speeds.
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019); // curve strength
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019); // curve strength

// LemLib combines the motors, movement controllers, and odometry here.
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

// DSR wall coordinates must use this start-based origin before calling resetPosition().

// Set up screens, sensors, and background tasks at program start.
void initialize() {
    brain_screen::initialize();
    colorseek::initialize(TOGGLE, colorSensor);
    PISTON::set(false);

    chassis.calibrate();
    liftpid::initialize();

    // Keep the robot's current position visible in the brain log.
    pros::Task telemetryTask([&]() {
        while (true) {
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            pros::delay(50);
        }
    });
}

// Stop lift PID movement while disabled.
void disabled() {
    liftpid::stop();
}

// Optional setup hook called before a competition match.
void competition_initialize() {
   
}
// PROS calls this when autonomous mode starts.
void autonomous() {
    brain_screen::requestAutonScreenTransition();
    liftpid::tarePosition();

    chassis.setPose(0, 0, 0);
    Autonomous::runSelected();
}
// PROS calls this repeatedly during driver-control mode.
void opcontrol() {
    liftpid::stop();
    liftpid::tarePosition(); // this just for my code but it disables the liftpid when driver starts

    while (true) {
        // Press LEFT to run the selected autonomous when field control is disconnected.
        Autonomous::runForButton(BUTTON_LEFT);

        // Read buttons inside the loop so the values track current controller input.
        bool liftUp = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
     bool liftDown = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            ratSpinning = !ratSpinning;
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
             liftpid::moveTo(liftpid::FIRST);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
            colorseek::toggleSearch(colorseek::RED, -127);
        }
        liftpid::manualControl(liftUp ? 127 : (liftDown ? -80 : 0));
 // this is just a simplified if and else statement
        // Hold L1 to run the intake/search motor.
   
        if (!colorseek::isSearching()) {
            TOGGLE.move(controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1) ? -127 : 0);
        }
     bool ratOpening = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        RAT.move(ratOpening ? -127 : (ratSpinning ? 127 : 0));
        // -127 is spinning backwards and at full speed :0 says otherwise stop the motor the question mark is a ternary operator
        // a ternary operator means that if the condition is true then the first value is used if not then the second value is used

       // you can swap chassis.arcade with chassis.tank if you want single stick arcade just change ANALOG_RIGHT_X to ANALOG_LEFT_X
       int forwardPower = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
       int turnPower = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        if (!brain_screen::isAngularAutoTuning()) {
            chassis.arcade(forwardPower, turnPower);
        }

        // Run this control loop every 10 milliseconds.
        pros::delay(10);
    }
}
//this is so i dont forget how to update the repo when i update the code 
//git add .
//git commit -m "Describe your change" just change this to whatever i did 
//git push