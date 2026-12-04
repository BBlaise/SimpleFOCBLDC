// Runs the IPower motor with a fixed voltage command using SimpleFOCBLDC.
// The AS5047 sensor reports shaft velocity while the voltage command is applied.

// Arduino Libraries
#include "Arduino.h"
#include "SPI.h"
#include "SimpleFOC.h"
#include "SimpleFOCBLDC.h"

// Pin assignments for the IPower motor and its AS5047 sensor on a Teensy 4.0.
const int as5047_cs_pin = 23;
const int other_as5047_cs_pin = 22;
const int enable_pin = 6;
const int phaseA_pwm_pin = 3;
const int phaseB_pwm_pin = 4;
const int phaseC_pwm_pin = 5;

const uint32_t serial_baud_rate = 115200;
const float voltage_command = 1.0f;

// Sample and print measured sensor values at 20 Hz.
IntervalTimer timer0;
void timer0Callback(void);
float timer0_freq = 20.0f;
const float dt0 = 1.0f / timer0_freq;

// Bundle the motor driver pins for SimpleFOCBLDC.
BLDC_Pins bldc_pins {
	.enable_pin = enable_pin,
	.phaseA_pwm_pin = phaseA_pwm_pin,
	.phaseB_pwm_pin = phaseB_pwm_pin,
	.phaseC_pwm_pin = phaseC_pwm_pin
};

// Select voltage control and configure the IPower motor.
BLDC_Params bldc_params {
	.ppr = 2048,
	.cpr = 8192,
	.kv = 28.0f,
	.kt = 0.2371f * 0.108f / 0.1f,
	.zero_electric_angle = 0.1315f,
	.encoder_zero = 0.0f,
	.sensor_direction = Direction::CW,
	.n_pole_pairs = 11,
	.resistance = 25.6f / 2.0f,
	.pwm_freq = 20000,
	.control_mode = BLDCMotionControlMode::VoltageControl,
	.closed_loop = true,
	.velocity_limit = 40.0f,
	.supply_voltage = 18.0f,
	.voltage_limit = 15.5f,
	.align_voltage = 6.0f,
	.index_search_velocity = PI,
	.current_limit = 4.0f,
	.skip_align = true,
	.current_a_gain = 1.0f,
	.current_b_gain = -1.0f,
	.current_c_gain = 1.0f
};

// Create the SimpleFOC hardware objects used by the wrapper.
MagneticSensorSPI shaft_sensor(as5047_cs_pin, 14, 0x3FFF, 1000000);
BLDCDriver3PWM driver(phaseA_pwm_pin, phaseB_pwm_pin, phaseC_pwm_pin, enable_pin);
BLDCMotor motor(bldc_params.n_pole_pairs, bldc_params.resistance);

// Group the hardware object pointers; current sensing is not used in this example.
BLDC_Links bldc_links {
	.shaft_sensor = &shaft_sensor,
	.driver = &driver,
	.motor = &motor
};

SimpleFOCBLDC bldc(bldc_pins, bldc_params);

void setup() {
	Serial.begin(serial_baud_rate);
	while (!Serial);
	SimpleFOCDebug::enable(&Serial);

	// Keep the unused AS5047 sensor off the shared SPI bus.
	pinMode(other_as5047_cs_pin, OUTPUT);
	digitalWrite(other_as5047_cs_pin, HIGH);

	Serial.println("Linking IPower motor...");
	bldc.linkBLDC(bldc_links);
	Serial.println("Configuring motor...");
	bldc.configureBLDC();
	Serial.println("Initializing motor and aligning sensor...");
	bldc.initialize();

	bldc.target_voltage = voltage_command;
	bldc.motor->enable();
	Serial.println("Running voltage control.");
	timer0.begin(timer0Callback, (float)(dt0 * 1e6));
}

void loop() {
	if (bldc.closed_loop == true) bldc.motor->loopFOC();
	bldc.motor->move(bldc.target_voltage);
}

void timer0Callback(void) {
	bldc.readSensors();

	Serial.print("Target voltage [V]: ");
	Serial.print(bldc.target_voltage, 4);
	Serial.print('\t');
	Serial.print("Q-axis voltage [V]: ");
	Serial.print(bldc.voltage_q, 4);
	Serial.print('\t');
	Serial.print("Measured velocity [rad/s]: ");
	Serial.println(bldc.shaft_velocity, 4);
}
