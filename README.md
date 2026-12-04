# SimpleFOCBLDC

A header-only C++ wrapper for configuring and reading a SimpleFOC brushless DC (BLDC) motor on Teensy 4.0. The examples use a three-PWM motor driver, an AS5047 SPI magnetic encoder, and, for current control, inline phase-current sensing.

## Why this class exists

A SimpleFOC application creates several objects for one actuator. The `BLDCMotor` handles commutation and control loops. The `BLDCDriver3PWM` translates phase-voltage requests into PWM outputs for the power stage. A `MagneticSensorSPI` reads the shaft encoder, and an `InlineCurrentSense` measures phase current when the hardware provides it. Application code links these components, sets limits and gains, and initializes them before sending commands.

`SimpleFOCBLDC` collects that setup and the latest readings in one object per actuator. An application can define separate configuration values for each motor and use the same calls to link its components, configure the controller, and read shaft angle and velocity. That keeps setup details such as PWM frequency, sensor direction, and electrical alignment out of higher-level code that works with joint angles, speeds, or torque requests.

The application creates and owns the SimpleFOC objects and keeps them alive while the wrapper uses them. The wrapper stores pointers to those objects, so the application can still call SimpleFOC directly. The examples explicitly schedule their control updates and call the motor's `move()` and, where applicable, `loopFOC()`. Storing a target on the wrapper does not send it to the motor.

## What SimpleFOC controls

A three-phase BLDC driver energizes the motor windings in sequence. In feedback modes, SimpleFOC uses shaft angle to determine the rotor's electrical angle and synchronize the phase outputs with it. With phase-current sensing, it can regulate current in the rotating motor frame. The q-axis current is associated with torque production, and the d-axis current is aligned with rotor flux.

| Mode | Target | What the examples demonstrate |
| --- | --- | --- |
| Open-loop position | Shaft angle in rad | Advances the commanded phase angle toward a target. Encoder readout shows the measured angle for comparison. |
| Open-loop velocity | Shaft velocity in rad/s | Advances the commanded phase angle at the requested rate. Encoder readout shows the measured speed for comparison. |
| Closed-loop position | Shaft angle in rad | Uses encoder feedback to correct position error. The wrapper selects SimpleFOC's non-cascaded angle mode. |
| Closed-loop velocity | Shaft velocity in rad/s | Uses encoder feedback to regulate shaft speed. |
| Voltage | Voltage in V | Uses SimpleFOC's voltage torque mode. The example reports q-axis voltage and shaft velocity. |
| Current | q-axis current in A | Uses FOC current control with phase-current measurements and rotor angle. The example reports the target and measured q-axis current. |

The open-loop examples still initialize the encoder for telemetry. The encoder contributes feedback in the closed-loop modes.

- [SimpleFOC motion control](https://docs.simplefoc.com/motion_control) explains the supported motion modes.
- [SimpleFOC torque and FOC control](https://docs.simplefoc.com/torque_control) explains voltage and current-based torque control.
- [Three-PWM driver](https://docs.simplefoc.com/bldcdriver3pwm), [SPI magnetic sensor](https://docs.simplefoc.com/magnetic_sensor_spi), and [inline current sensing](https://docs.simplefoc.com/inline_current_sense) cover the hardware interfaces used here.

## Configuration structs

| Struct | What it contains |
| --- | --- |
| `BLDC_Links` | Pointers to the SimpleFOC motor, three-PWM driver, SPI shaft sensor, and optional inline current sensor. Pass this to `linkBLDC()`. |
| `BLDC_Pins` | Driver enable and phase PWM pins, plus optional phase-current input pins. Use matching pin assignments when constructing the SimpleFOC driver and current-sense objects. |
| `BLDC_Params` | Motor and controller settings, including the selected mode, open- or closed-loop selection, sensor direction, electrical zero, supply and output limits, alignment voltage, and PWM frequency. Some metadata, including `encoder_zero`, is stored without being applied automatically. |
| `BLDC_Gains` | Position and velocity tuning plus d- and q-axis current-loop tuning. `updateGains()` applies PID gains and supported filters and output ramps to the linked motor. |
| `AS5047_Pins` | A container for chip select and SPI pin assignments. |
| `AS5047_Config` | A container for SPI clock and mode, the angle register and resolution, sensor direction, and zero offset. The examples construct SimpleFOC's `MagneticSensorSPI` directly from their sensor settings. |

## Install

- Set up the Teensy 4.0 Arduino core and install [SimpleFOC](https://github.com/simplefoc/Arduino-FOC). Use a SimpleFOC version that exposes `MotionControlType::angle_nocascade`.
- Add [SimpleFOCBLDC.h](src/SimpleFOCBLDC.h) to your project's include path.
- Build one example at a time. Each provides its own `setup()` and `loop()`. Match the motor, driver, sensor wiring, supply voltage, and limits to your setup.

## Usage

Start with [AS5047 readout](examples/read_as5047.cpp). It initializes a SimpleFOC `MagneticSensorSPI`, links it with `setShaftSensor()`, and calls `readSensors()` at 20 Hz. The serial output shows shaft angle in radians and shaft velocity in radians per second at 115200 baud.

For a motor application, construct the SimpleFOC components and pass their pointers to `linkBLDC()`. Set the motor parameters and desired mode, call `configureBLDC()` and `initialize()`, and apply tuning with `updateGains()` as shown in the relevant example. Follow that example's update sequence for `loopFOC()`, `move()`, and telemetry.

`readSensors()` updates the readings for the linked components. With a current sensor and a motor linked, it also reports the measured d- and q-axis currents. `tareSensor()` uses the linked motor's shaft angle as a software zero for subsequent readouts. `commandTorque()` converts a torque request to a current target by dividing by the configured torque constant and applying the current limit when it is positive. The caller passes the resulting current target to the motor in current-control mode.

## Examples

- [AS5047 readout](examples/read_as5047.cpp) reads shaft angle and velocity over SPI.
- [Open-loop position](examples/open_loop_position_control.cpp) commands a fixed angle and reports the measured angle.
- [Open-loop velocity](examples/open_loop_velocity_control.cpp) commands a fixed speed and reports the measured speed.
- [Closed-loop position](examples/position_control.cpp) tracks an angle setpoint with encoder feedback.
- [Closed-loop velocity](examples/velocity_control.cpp) tracks a velocity setpoint with encoder feedback.
- [Voltage control](examples/voltage_control.cpp) applies a fixed voltage command and reports q-axis voltage and shaft velocity.
- [Current control](examples/current_control.cpp) commands q-axis current and reports measured current from inline phase sensing.

The examples have been reviewed from source. Compilation and hardware runs are unverified. The header currently repeats a default argument for `configureMotor()`, which standard C++ compilers reject.
