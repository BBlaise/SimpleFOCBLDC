// Reads shaft angle and velocity from an AS5047 SPI magnetic sensor using SimpleFOCBLDC.
// This sensor-only example does not configure a motor, driver, or current sensor.

// Arduino Libraries
#include "Arduino.h"
#include "SPI.h"
#include "SimpleFOC.h"
#include "SimpleFOCBLDC.h"

// AS5047 chip-select pin on a Teensy 4.0.
const int as5047_cs_pin = 23;

// Serial output settings for the sensor readout.
const uint32_t serial_baud_rate = 115200;

// Sample and print sensor readings at 20 Hz.
IntervalTimer timer0;
void timer0Callback(void);
float timer0_freq = 20.0f;
const float dt0 = 1.0f / timer0_freq;

// Configure the 14-bit AS5047 angle register over SPI and link it to the wrapper.
MagneticSensorSPI shaft_sensor(as5047_cs_pin, 14, 0x3FFF, 1000000);
SimpleFOCBLDC bldc;

void setup() {
	Serial.begin(serial_baud_rate);
	while (!Serial);
	SimpleFOCDebug::enable(&Serial);

	pinMode(as5047_cs_pin, OUTPUT);
	digitalWrite(as5047_cs_pin, HIGH);

	// Link and initialize the sensor; readSensors() skips the unlinked motor components.
	bldc.setShaftSensor(&shaft_sensor);
	shaft_sensor.init();
	Serial.println("Reading AS5047 sensor...");
	timer0.begin(timer0Callback, (float)(dt0 * 1e6));
}

void loop() {
}

void timer0Callback(void) {
	bldc.readSensors();

	Serial.print("Angle [rad]: ");
	Serial.print(bldc.shaft_angle, 4);
	Serial.print('\t');
	Serial.print("Velocity [rad/s]: ");
	Serial.println(bldc.shaft_velocity, 4);
}
