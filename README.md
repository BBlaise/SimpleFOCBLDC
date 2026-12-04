# SimpleFOCBLDC

SimpleFOCBLDC groups the setup and sensor readout for a SimpleFOC brushless motor on Teensy 4.0. It links the motor, three-PWM driver, AS5047 SPI encoder, and optional inline current sensor, and gives each motor its own configuration and controller gains. SimpleFOC runs the control loops.

## Install

- Use the Teensy 4.0 Arduino core and install [SimpleFOC](https://github.com/simplefoc/Arduino-FOC). Use a version that exposes `MotionControlType::angle_nocascade`.
- Add [SimpleFOCBLDC.h](src/SimpleFOCBLDC.h) to your project's include path.
- Build one example at a time as the application. Each defines its own `setup()` and `loop()`. Match the pin assignments, motor settings, and sensor calibration to your hardware.

## Usage

Start with [AS5047 readout](examples/read_as5047.cpp) to print shaft angle in radians and velocity in radians per second. The example initializes a SimpleFOC `MagneticSensorSPI`, passes it to `setShaftSensor()`, and calls `readSensors()` periodically.

For motor control, create the SimpleFOC components and collect their pointers in `BLDC_Links`. Use `BLDC_Pins` for the wiring, `BLDC_Params` for the motor and control settings, and `BLDC_Gains` for tuning. Call `linkBLDC()`, `configureBLDC()`, and `initialize()` in that order, then follow the selected example's control loop.

## Examples

- [AS5047 readout](examples/read_as5047.cpp) reads shaft angle and velocity over SPI.
- [Open-loop position](examples/open_loop_position_control.cpp) commands a fixed angle and reports the measured angle.
- [Open-loop velocity](examples/open_loop_velocity_control.cpp) commands a fixed speed and reports the measured speed.
- [Closed-loop position](examples/position_control.cpp) tracks an angle setpoint with encoder feedback.
- [Closed-loop velocity](examples/velocity_control.cpp) tracks a velocity setpoint with encoder feedback.
- [Voltage control](examples/voltage_control.cpp) applies a fixed voltage command and reports q-axis voltage and shaft velocity.
- [Current control](examples/current_control.cpp) commands q-axis current and reports measured current from inline phase sensing.

The examples have been reviewed from source. Compilation and hardware runs are unverified. The header currently repeats a default argument for `configureMotor()`, which standard C++ compilers reject.
