// Runs the IPower motor at a fixed q-axis current using SimpleFOCBLDC.
// The AS5047 sensor provides shaft feedback and the inline sensor measures phase current.

// Arduino Libraries
#include "Arduino.h"
#include "SPI.h"
#include "SimpleFOC.h"
#include "SimpleFOCBLDC.h"

// Pin assignments for the IPower motor and its sensors on a Teensy 4.0.
const int as5047_cs_pin = 23;
const int other_as5047_cs_pin = 22;
const int enable_pin = 6;
const int phaseA_pwm_pin = 3;
const int phaseB_pwm_pin = 4;
const int phaseC_pwm_pin = 5;
const int currentA_pin = 21;
const int currentB_pin = 20;

const uint32_t serial_baud_rate = 115200;
const float current_command = 0.5f;

// Sample and print measured sensor values at 20 Hz.
IntervalTimer timer0;
void timer0Callback(void);
float timer0_freq = 20.0f;
const float dt0 = 1.0f / timer0_freq;

// Bundle the motor driver and current-sense pins for SimpleFOCBLDC.
BLDC_Pins bldc_pins {
	.enable_pin = enable_pin,
	.phaseA_pwm_pin = phaseA_pwm_pin,
	.phaseB_pwm_pin = phaseB_pwm_pin,
	.phaseC_pwm_pin = phaseC_pwm_pin,
	.currentA_pin = currentA_pin,
	.currentB_pin = currentB_pin
};

// Select closed-loop current control and configure the IPower motor.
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
	.control_mode = BLDCMotionControlMode::CurrentControl,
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

// Use the IPower current-controller gains.
BLDC_Gains bldc_gains {
	.P_pos = 15.0f,
	.I_pos = 0.0f,
	.D_pos = 0.0f,
	.tf_pos = 0.0f,
	.P_vel = 2.0f,
	.I_vel = 3.0f,
	.D_vel = 0.0f,
	.tf_vel = 1.0f,
	.output_ramp_vel = 200.0f,
	.Pq = 2.0f,
	.Iq = 100.0f,
	.Dq = 0.0f,
	.q_limit = 4.0f,
	.q_ramp = 1e4f,
	.q_tf = 0.05f,
	.Pd = 2.0f,
	.Id = 100.0f,
	.Dd = 0.0f,
	.d_limit = 4.0f,
	.d_ramp = 1e4f,
	.d_tf = 0.05f
};

// Create the SimpleFOC hardware objects used by the wrapper.
MagneticSensorSPI shaft_sensor(as5047_cs_pin, 14, 0x3FFF, 1000000);
BLDCDriver3PWM driver(phaseA_pwm_pin, phaseB_pwm_pin, phaseC_pwm_pin, enable_pin);
BLDCMotor motor(bldc_params.n_pole_pairs, bldc_params.resistance);
InlineCurrentSense current_sense(0.01f, 50.0f, currentA_pin, currentB_pin);

// Group the hardware object pointers so the wrapper can link and configure them.
BLDC_Links bldc_links {
	.shaft_sensor = &shaft_sensor,
	.driver = &driver,
	.motor = &motor,
	.current_sense = &current_sense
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
	Serial.println("Configuring motor and current sense...");
	bldc.configureBLDC();
	bldc.updateGains(bldc_gains);
	Serial.println("Initializing motor and aligning sensor...");
	bldc.initialize();

	bldc.target_current = current_command;
	bldc.motor->enable();
	Serial.println("Running current control.");
	timer0.begin(timer0Callback, (float)(dt0 * 1e6));
}

void loop() {
	if (bldc.closed_loop == true) bldc.motor->loopFOC();
	bldc.motor->move(bldc.target_current);
}

void timer0Callback(void) {
	bldc.readSensors();

	Serial.print("Target q-axis current [A]: ");
	Serial.print(bldc.target_current, 4);
	Serial.print('\t');
	Serial.print("Measured q-axis current [A]: ");
	Serial.println(bldc.current_q, 4);
}
