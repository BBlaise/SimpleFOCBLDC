// Arduino Libraries
#include "Arduino.h"
#include "SPI.h"
#include "SimpleFOC.h"
#include "encoders/as5047u/MagneticSensorAS5047U.h"
#include "SimpleFOCBLDC.h"
#include "pin_assignments.h"
#include "../include/motor_instances.h"

#define USE_SERIAL_TEMPLATES
#define DEBUG 1
// #define DEBUG 0
#if DEBUG == 1
#define toConsole(x) Serial.print(x)
#define toConsoleP(x, y) Serial.print(x, y)
#define toConsoleLn(x) Serial.println(x)
#define toConsoleLnP(x, y) Serial.println(x, y)
#else
#define toConsole(x)
#define toConsoleP(x, y)
#define toConsoleLn(x)
#define toConsoleLnP(x, y)
#endif

// Function Prototypes
void startTrial(void);
void endTrial(void);

// Timers
const uint32_t serial_baud_rate = 115200;
IntervalTimer timer0;
void timer0Callback(void);		// ISR to update control commands
float timer0_freq = 10.0f;     // timer frequency in Hz
const float dt0 = 1.0f/timer0_freq;      // [s]
volatile bool timer0_triggered = false;
volatile float t_elapsed = 0.0f;
const float t_end = 5.0f;

IntervalTimer timer1;
void timer1Callback(void);		// ISR to update control commands
float timer1_freq = 50.0f;     // timer frequency in Hz
const float dt1 = 1.0f/timer1_freq;      // [s]
volatile bool timer1_triggered = false;

volatile float motor_target = 0.0f;

void printToConsole();
const char delimeter = '\t';
const float print_freq = 10.0f;  // [s] period to print sensor data to seri
const float print_period = 1.0f / print_freq;  // [s] period to print sensor data to serial

// volatile bool run = false;
volatile bool run = true;

SimpleFOCBLDC& bldc = ipower_bldc;

void setup() {
	Serial.begin(serial_baud_rate);
	while (!Serial);
	SimpleFOCDebug::enable(&Serial);

	// Serial.println("AS5047U encoder starting...");
	// Serial.println("Send 'z' to tare the current angle.");
	pinMode(gb_as5047_pins.cs_pin, OUTPUT); digitalWrite(gb_as5047_pins.cs_pin, HIGH);  // disable the other AS5047 CS pin

	Serial.println("Linking BLDC motor...");
	bldc.linkBLDC(ipower_links);
	Serial.println("Configuring BLDC motor...");
	bldc.configureBLDC();
	bldc.updateGains(ipower_gains);
	Serial.println("Initializing BLDC motor...");
	bldc.initialize();

	bldc.printGains();

	// run = false;
	if (run == true) startTrial();
}

void loop() {
    if (run == true && Serial) {
      	if (bldc.closed_loop == true) bldc.motor->loopFOC();
		bldc.motor->move(motor_target);

		if (Serial.available() > 0) {
			const char command = Serial.read();
			if (command == 'z' || command == 'Z') {
				bldc.tareSensor();
				Serial.println("Sensor tared.");
			}
		}

		if (!Serial || t_elapsed >= t_end) {
			bldc.motor->disable();
			endTrial();
		}
    }
}

void timer0Callback(void) {
	t_elapsed += dt0;
	timer0_triggered = true;
	printToConsole();
}

void timer1Callback(void) {
	timer1_triggered = true;
	bldc.readSensors();

	if (bldc.control_mode == BLDCMotionControlMode::VelocityControl) {
		bldc.target_shaft_velocity = 2*PI;
		motor_target = bldc.target_shaft_velocity;
  	}

	if (bldc.control_mode == BLDCMotionControlMode::PositionControl) {
		bldc.target_shaft_angle = PI;
		motor_target = bldc.target_shaft_angle;
	}

	if (bldc.control_mode == BLDCMotionControlMode::CurrentControl || bldc.control_mode == BLDCMotionControlMode::VoltageControl) {
		bldc.target_current = 2.0f;
		motor_target = bldc.target_current;
		// DQCurrent_s foc_current = bldc.motor->current_sense->getFOCCurrents(bldc.motor->electricalAngle());
		// // float dc_current = bldc.motor->current_sense->getDCCurrent(bldc.motor->electricalAngle());
		// bldc.current_q = foc_current.q;
		// bldc.current_q_lpf = bldc.motor->LPF_current_q(bldc.current_q);
		// bldc.voltage_q = bldc.motor->voltage.q;
		// toConsoleP(bldc.target_current, 4); toConsole(delimeter);
		// toConsoleP(bldc.current_q_lpf, 4); toConsole(delimeter);
	}
}

void printToConsole(void) {
	static float time_since_last_print = 0.0;
  	time_since_last_print += dt0;
	if (time_since_last_print >= print_period) {
		time_since_last_print -= print_period;
		Serial.print(t_elapsed);					Serial.print('\t');
		Serial.print("angle [rad]: "); Serial.print(bldc.shaft_angle, 4); Serial.print('\t');
		Serial.print("velocity [rad/s]: "); Serial.print(bldc.shaft_velocity, 4); Serial.print('\t');
		Serial.println();
	}
}

void endTrial(void) {
	bldc.motor->disable();
	timer0.end();
	timer1.end();
	run = false;
	Serial.println("Trial ended.");
}

void startTrial(void) {
	bldc.motor->enable();
	timer0.begin(timer0Callback, (float)(dt0*1e6));
	timer1.begin(timer1Callback, (float)(dt1*1e6));
	Serial.println("Trial started.");
}