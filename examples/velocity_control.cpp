// Runs the GB4106 motor at a fixed closed-loop velocity using SimpleFOCBLDC.
// The AS5047 sensor provides shaft feedback for the velocity controller.

// Arduino Libraries
#include "Arduino.h"
#include "SPI.h"
#include "SimpleFOC.h"
#include "SimpleFOCBLDC.h"

// Pin assignments for the GB4106 motor and its AS5047 sensor on a Teensy 4.0.
const int as5047_cs_pin = 22;
const int other_as5047_cs_pin = 23;
const int enable_pin = 10;
const int phaseA_pwm_pin = 7;
const int phaseB_pwm_pin = 8;
const int phaseC_pwm_pin = 9;

const uint32_t serial_baud_rate = 115200;
const float velocity_command = 2.0f * PI;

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

// Select closed-loop velocity control and configure the GB4106 motor.
BLDC_Params bldc_params {
	.ppr = 2048,
	.cpr = 8192,
	.kv = 53.0f,
	.kt = 0.2f,
	.zero_electric_angle = 0.0f,
	.encoder_zero = 0.0913f,
	.sensor_direction = Direction::UNKNOWN,
	.n_pole_pairs = 7,
	.resistance = 15.6f / 2.0f,
	.pwm_freq = 20000,
	.control_mode = BLDCMotionControlMode::VelocityControl,
	.closed_loop = true,
	.velocity_limit = 40.0f,
	.supply_voltage = 18.0f,
	.voltage_limit = 15.5f,
	.align_voltage = 3.0f,
	.index_search_velocity = PI,
	.current_limit = 3.0f,
	.skip_align = false,
	.current_a_gain = 1.0f,
	.current_b_gain = 1.0f,
	.current_c_gain = 1.0f
};

// Use the GB4106 velocity and current-controller gains.
BLDC_Gains bldc_gains {
	.P_pos = 30.0f,
	.I_pos = 5.0f,
	.D_pos = 0.01f,
	.tf_pos = -1.0f,
	.P_vel = 0.02f,
	.I_vel = 0.5f,
	.D_vel = 0.0f,
	.tf_vel = -1.0f,
	.output_ramp_vel = -1.0f,
	.Pq = 10.0f,
	.Iq = 300.0f,
	.Dq = 0.0f,
	.q_limit = 3.0f,
	.q_ramp = 1e6f,
	.q_tf = 0.01f,
	.Pd = 3.0f,
	.Id = 300.0f,
	.Dd = 0.0f,
	.d_limit = 3.0f,
	.d_ramp = 1e6f,
	.d_tf = 0.01f
};

// Create the SimpleFOC hardware objects used by the wrapper.
MagneticSensorSPI shaft_sensor(as5047_cs_pin, 14, 0x3FFF, 1000000);
BLDCDriver3PWM driver(phaseA_pwm_pin, phaseB_pwm_pin, phaseC_pwm_pin, enable_pin);
BLDCMotor motor(bldc_params.n_pole_pairs, bldc_params.resistance, bldc_params.kv);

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

	Serial.println("Linking GB4106 motor...");
	bldc.linkBLDC(bldc_links);
	Serial.println("Configuring motor...");
	bldc.configureBLDC();
	bldc.updateGains(bldc_gains);
	Serial.println("Initializing motor and aligning sensor...");
	bldc.initialize();

	bldc.target_shaft_velocity = velocity_command;
	bldc.motor->enable();
	Serial.println("Running closed-loop velocity control.");
	timer0.begin(timer0Callback, (float)(dt0 * 1e6));
}

void loop() {
	if (bldc.closed_loop == true) bldc.motor->loopFOC();
	bldc.motor->move(bldc.target_shaft_velocity);
}

void timer0Callback(void) {
	bldc.readSensors();

	Serial.print("Target velocity [rad/s]: ");
	Serial.print(bldc.target_shaft_velocity, 4);
	Serial.print('\t');
	Serial.print("Measured velocity [rad/s]: ");
	Serial.println(bldc.shaft_velocity, 4);
}
