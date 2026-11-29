# 007Temp

A PROS V5 template for a CHS 70291C VEX robot using LemLib.

## Package Installation

Download and apply the template to an existing PROS project:

```bash
pros c fetch 007Temp@1.0.0.zip
pros c apply 007Temp
```

Create or refresh the package:

```bash
pros c create-template . 007Temp 1.0.0 \
  --system "include/Autonomous.hpp" \
  --user "src/Autonomous.cpp" \
  --target v5 \
  --destination 007Temp@1.0.0.zip
```

The template requires LemLib and the project symbols used by `src/Autonomous.cpp`: `controller`, `RAT`, `TOGGLE`, and `chassis`.

## Project Setup

Before running the robot, check every device port and drivetrain measurement in the source files against the actual robot. V5 smart devices must use unique ports.

Most robot setup is in `src/main.cpp`:

- `leftMotors` and `rightMotors` define the drive motors and directions.
- `drivetrain` sets the track width, wheel type, maximum RPM, and lateral drift.
- `imu`, `verticalEnc`, and `horizontalEnc` define inertial and tracking sensors.
- `vertical` and `horizontal` define tracking-wheel offsets from the robot center.
- `linearController` and `angularController` contain LemLib PID settings.
- `chassis` combines the drivetrain, controllers, and odometry sensors.

Autonomous routes and Pure Pursuit/Ramsete tuning are maintained in `src/Autonomous.cpp`. Its public functions are declared in `include/Autonomous.hpp`.

## Autonomous

Add routines to `Autonomous::closeSide()`, `Autonomous::farSide()`, or `Autonomous::skills()`. Use the same coordinate origin for every route and for DSR wall coordinates.

The Brain screen selects the route through `brain_screen::getSelectedAutonRoutine()`. `main.cpp` resets the chassis and lift at the start of autonomous, then calls `Autonomous::runSelected()`.

## Lift PID

Lift hardware and tuning are in `src/liftpid.cpp`:

- Set lift motor ports in `motors`.
- Set the rotation sensor port in `rotation`.
- Adjust the PID gains in `lemlib::PID pid(...)`.
- Update `inchesPerMotorRevolution` to match the lift mechanism.
- Change the named heights in `moveTo(Position)`.

Call `liftpid::tarePosition()` at the chosen zero position, then use `liftpid::moveTo(5.5)` or a named preset such as `liftpid::moveTo(liftpid::FIRST)`.

## Pure Pursuit

Pure Pursuit follows `(x, y)` points in `src/Autonomous.cpp`. Configure `purePursuitConfig` for the robot's geometry and speed limits.

```cpp
purepursuit::execute({
    {0.0, 0.0},
    {12.0, 0.0},
    {24.0, 8.0}
});
```

An action can be attached to a waypoint:

```cpp
{12.0, 0.0, purepursuit::execute([] {
    liftpid::moveTo(liftpid::FIRST);
})}
```

## Ramsete

Ramsete follows time-based trajectories. Configure `skillsRamseteConfig` in `src/Autonomous.cpp`.

```text
time, X, Y, heading, linear velocity, angular velocity
```

```cpp
ramsete::execute({
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {1.0, 12.0, 0.0, 0.0, 10.0, 0.0},
    {2.0, 20.0, 6.0, 45.0, 0.0, 0.0}
});
```

## Distance Sensor Reset

The DSR helper is in `src/dsr.cpp` and uses `dsr::resetPosition()`.

- Set the east, west, north, and south sensor ports.
- Set wall coordinates relative to the odometry origin.
- Set each sensor offset relative to the robot center.
- Call `dsr::resetPosition()` after confirming the robot is at a wall.

The helper updates only axes with valid readings and preserves heading.

## Build and Upload

1. Install Visual Studio Code and the PROS extension/toolchain.
2. Open the project folder containing `project.pros`.
3. Connect and power on the V5 Brain.
4. Build and upload from VS Code, or run:

```bash
pros make
pros upload
```
