#ifndef SIMPLEFOCBLDC_H_
#define SIMPLEFOCBLDC_H_

#include "Arduino.h"
#include "SimpleFOC.h"
#include "SPI.h"

struct BLDC_Links {
  MagneticSensorSPI* shaft_sensor = nullptr;
  BLDCDriver3PWM* driver = nullptr;
  BLDCMotor* motor = nullptr;
  InlineCurrentSense* current_sense = nullptr;
};

enum class BLDCMotionControlMode {
    VoltageControl,
    VelocityControl,
    PositionControl,
    CurrentControl
};

struct AS5047_Pins {
  int cs_pin;
  int sck_pin;
  int mosi_pin;
  int miso_pin;
};

struct AS5047_Config {
	long spi_clock_hz;
	int spi_mode;
	int angle_register;
	int bit_resolution;
	int sensor_direction;
	float zero_offset_rad;
	// float sensor_update_period;
	// float velocity_update_period;
};

struct BLDC_Pins {
  int enable_pin;
  int phaseA_pwm_pin;
  int phaseB_pwm_pin;
  int phaseC_pwm_pin;
  // Optional when current sensing is not configured.
  int currentA_pin = -1;
  int currentB_pin = -1;
};

struct BLDC_Gains {      // these are the defaults in SimpleFOC
  float P_pos = 20;
  float I_pos = 0;
  float D_pos = 0;
  float tf_pos = 0;

  float P_vel = 0.5;
  float I_vel = 10;
  float D_vel = 0;
  float tf_vel = 0.1;
  float output_ramp_vel = 1000;

  float Pq = 5;
  float Iq = 1000;
  float Dq = 0;
  float q_limit = 3;
  float q_ramp = 1e6;
  float q_tf = 0.01;

  float Pd = 5;
  float Id = 1000;
  float Dd = 0;
  float d_limit = 3;
  float d_ramp = 1e6;
  float d_tf = 0.01;
};

// add velocity limit and analog write resolution
struct BLDC_Params {
  int ppr;
  int cpr;
  float kv;
  float kt;
  float zero_electric_angle;
  float encoder_zero;
  Direction sensor_direction;
  int n_pole_pairs;
  float resistance;
  int pwm_freq;
  BLDCMotionControlMode control_mode;
  bool closed_loop;
  float velocity_limit;
  float supply_voltage;
  float voltage_limit;
  float align_voltage;
  float index_search_velocity;
  float current_limit;
  bool skip_align;
  float current_a_gain = 1.0f;
  float current_b_gain = 1.0f;
  float current_c_gain = 1.0f;
};

class SimpleFOCBLDC {
  public:
    // Constructor & Deconstructor
    // Create a wrapper for later pin and parameter configuration.
    SimpleFOCBLDC() {};
    // Store the pin assignments for later configuration.
    SimpleFOCBLDC(BLDC_Pins pins_) { setPins(pins_); };
    // Store both the pin assignments and motor parameters.
    SimpleFOCBLDC(BLDC_Pins pins_, BLDC_Params params_) { setPins(pins_); setParams(params_); };
    // Leave the linked objects under the caller's ownership.
    virtual ~SimpleFOCBLDC() {};

    // Linked Objects
//    Encoder* encoder;
    MagneticSensorSPI* shaft_sensor = nullptr;
    BLDCMotor* motor = nullptr;
    BLDCDriver3PWM* driver = nullptr;
    InlineCurrentSense* current_sense = nullptr;

    // Setters
    // Store the motor driver and current-sense pin assignments.
    void setPins(BLDC_Pins pins_) {this->pins = pins_;};
    void setParams(BLDC_Params params_);
//    void setEncoder(Encoder* encoder_) {this->encoder = encoder_;};
    // Store the caller's SPI shaft sensor.
    void setShaftSensor(MagneticSensorSPI* shaft_sensor_) {this->shaft_sensor = shaft_sensor_;};
    // Store the caller's three-PWM motor driver.
    void setDriver(BLDCDriver3PWM* driver_) {this->driver = driver_;};
    // Store the caller's SimpleFOC motor.
    void setMotor(BLDCMotor* motor_) { this->motor = motor_; };
    // Store the caller's optional inline current sensor.
    void setCurrentSense(InlineCurrentSense* current_sense_) { this->current_sense = current_sense_; } ;

    // Methods
    void configurePWM(int pwm_freq_);
    void configureShaftSensor(void);
    // void configureEncoder(int encoder_indx);
    void configureDriver(void);
    void configureMotor(bool already_linked = false);
    void configureCurrentSense(bool skip_align);
    int initialize(void);
    void updateGains(BLDC_Gains bldc_gains_);
    float commandTorque(float commanded_torque);
    // Updates readings for linked components; unlinked components are skipped.
    void readSensors(bool lpf_velocity = true);
    void tareSensor(void);
    void idleMotor(void);
    void linkBLDC(BLDC_Links& links);
    void configureBLDC(void);
    void printGains(void);
    // void home(float home_target = 0);

    // Public Members
    BLDC_Gains gains;
    int ppr;
    int cpr;
    float kv;
    float kt;
    int n_pole_pairs;
    float resistance;
    float zero_electric_angle;
    float encoder_zero;
    float pwm_freq;
    Direction sensor_direction;
    BLDCMotionControlMode control_mode;
    bool closed_loop;
    float supply_voltage;
    float voltage_limit;
    float align_voltage;
    float index_search_velocity;
    bool skip_align;
    bool homing_done = false;
    float current_limit;
    float velocity_limit;
    float current_a_gain = 1.0f;
    float current_b_gain = 1.0f;
    float current_c_gain = 1.0f;

    // Setpoints
    float target_shaft_velocity = 0;
    float target_shaft_angle = 0;
    float target_current = 0;
    float target_voltage = 0;
    float target_torque = 0;

    float shaft_angle = 0;
    float shaft_velocity = 0;
    float shaft_angle_offset = 0;

    DQCurrent_s foc_current;
    float current_q = 0;
    float current_d = 0;
    float current_dc = 0;
    float voltage_q = 0;
    float voltage_d = 0;

  private:
    BLDC_Pins pins;
};

// Convert requested torque to a current target in amps.
float SimpleFOCBLDC::commandTorque(float commanded_torque) {
  // Avoid dividing by zero when no torque constant is available.
  if (kt == 0.0f) {
    target_current = 0.0f;
    return 0.0f;
  }

  constexpr float torque_intercept = 0.0f;
  // constexpr float torque_intercept = 0.0002134f;
  // constexpr float torque_intercept = -0.012f;
    // constexpr float torque_intercept = 0.006f;

  target_torque = commanded_torque;
  target_current = (commanded_torque - torque_intercept) / kt;

  // Apply symmetric current bounds when a positive limit is configured.
  if (current_limit > 0.0f) {
    target_current = constrain(target_current, -current_limit, current_limit);
  }

  return target_current;
}

// Refresh shaft, current, and voltage readings from the available links.
void SimpleFOCBLDC::readSensors(bool lpf_velocity) {
  if (shaft_sensor != nullptr) {
    // Update the sensor before reading velocity and angle.
    shaft_sensor->update();

    // Use the motor's filtered velocity when requested.
    if (motor != nullptr && lpf_velocity == true) {
      shaft_velocity = motor->shaftVelocity();
    }
    else {
      shaft_velocity = shaft_sensor->getVelocity();
      if (motor != nullptr) motor->shaft_velocity = shaft_velocity;
    }

    if (motor != nullptr) {
      motor->shaft_angle = motor->shaftAngle();
      shaft_angle = motor->shaft_angle - shaft_angle_offset;
    }
    else {
      shaft_angle = shaft_sensor->getAngle() - shaft_angle_offset;
    }
  }

  if (current_sense != nullptr) {
    current_dc = current_sense->getDCCurrent();

    if (motor != nullptr) {
      // Use electrical angle to express the measured currents on the motor's d and q axes.
      foc_current = current_sense->getFOCCurrents(motor->electricalAngle());
      current_q = foc_current.q;
      current_d = foc_current.d;
    }
  }

  if (motor != nullptr) {
    voltage_q = motor->voltage.q;
    voltage_d = motor->voltage.d;
  }
}

// Use the motor's current shaft angle as the reporting zero.
void SimpleFOCBLDC::tareSensor(void) {
  shaft_angle_offset = motor->shaftAngle();
  shaft_angle = 0.0f;
}

// Copy the supplied motor and controller settings into the wrapper.
void SimpleFOCBLDC::setParams(BLDC_Params params_) {
  this->ppr = params_.ppr;
  this->cpr = params_.cpr;
  this->kv = params_.kv;
  this->kt = params_.kt;
  this->n_pole_pairs = params_.n_pole_pairs;
  this->zero_electric_angle = params_.zero_electric_angle;
  this->encoder_zero = params_.encoder_zero;
  this->sensor_direction = params_.sensor_direction;
  this->n_pole_pairs = params_.n_pole_pairs;
  this->resistance = params_.resistance;
  this->pwm_freq = params_.pwm_freq;
  this->closed_loop = params_.closed_loop;
  this->control_mode = params_.control_mode;
  this->velocity_limit = params_.velocity_limit;
  this->supply_voltage = params_.supply_voltage;
  this->voltage_limit = params_.voltage_limit;
  this->align_voltage = params_.align_voltage;
  this->index_search_velocity = params_.index_search_velocity;
  this->current_limit = params_.current_limit;
  this->skip_align = params_.skip_align;
  this->current_a_gain = params_.current_a_gain;
  this->current_b_gain = params_.current_b_gain;
  this->current_c_gain = params_.current_c_gain;
}

// Link the shaft sensor and set the motor's alignment parameters.
void SimpleFOCBLDC::configureShaftSensor(void) {
  this->motor->linkSensor(this->shaft_sensor);
  this->motor->sensor_direction = sensor_direction;
  this->motor->zero_electric_angle = zero_electric_angle;
  this->motor->voltage_sensor_align = align_voltage;
}

// Set the Teensy PWM frequency in hertz for all three phases.
void SimpleFOCBLDC::configurePWM(int pwm_freq) {    // pwm_freq as parameter
  // analogWriteResolution(8);
  analogWriteFrequency(this->pins.phaseA_pwm_pin, pwm_freq);
  analogWriteFrequency(this->pins.phaseB_pwm_pin, pwm_freq);
  analogWriteFrequency(this->pins.phaseC_pwm_pin, pwm_freq);
}

// Set the supply voltage, output limit, and PWM frequency for the driver.
void SimpleFOCBLDC::configureDriver(void) {
  this->driver->voltage_power_supply = this->supply_voltage;
  this->driver->voltage_limit = this->voltage_limit;
  this->driver->pwm_frequency = this->pwm_freq;
  configurePWM(this->pwm_freq);
}

// Link and configure the motor, then select its control mode.
void SimpleFOCBLDC::configureMotor(bool already_linked = false) {
  // Apply the driver link and limits during initial configuration.
  if (already_linked == false) {
    this->motor->voltage_sensor_align = this->align_voltage;
    this->motor->velocity_limit = this->velocity_limit;
    this->motor->velocity_index_search = this->index_search_velocity; // default 1 rad/s
    this->motor->voltage_limit = this->voltage_limit;
    this->motor->current_limit = this->current_limit;
    this->motor->linkDriver(this->driver);
  }

  // Select open-loop or feedback control for motion, or torque mode for voltage and current.
  if (this->control_mode == BLDCMotionControlMode::VelocityControl && this->closed_loop == false) this->motor->controller = MotionControlType::velocity_openloop;
  else if (this->control_mode == BLDCMotionControlMode::VelocityControl && this->closed_loop == true) this->motor->controller = MotionControlType::velocity;
  else if (this->control_mode == BLDCMotionControlMode::PositionControl && this->closed_loop == false) this->motor->controller = MotionControlType::angle_openloop;
  else if (this->control_mode == BLDCMotionControlMode::PositionControl && this->closed_loop == true) {
    // this->motor->controller = MotionControlType::angle;
    this->motor->controller = MotionControlType::angle_nocascade;
  }
  else if (this->control_mode == BLDCMotionControlMode::CurrentControl) {
    this->motor->controller = MotionControlType::torque;
    this->motor->torque_controller = TorqueControlType::foc_current;
    // this->motor->torque_controller = TorqueControlType::dc_current;
    // this->motor->foc_modulation = FOCModulationType::SinePWM;
    // this->motor->foc_modulation = FOCModulationType::SpaceVectorPWM;
    this->motor->foc_modulation = FOCModulationType::Trapezoid_120;
    // this->motor->foc_modulation = FOCModulationType::Trapezoid_150;
  } 
  else if (this->control_mode == BLDCMotionControlMode::VoltageControl) {
    this->motor->controller = MotionControlType::torque;
    this->motor->torque_controller = TorqueControlType::voltage;
  }
}

// Link the current sensor to the driver and motor, then adjust gains and alignment.
void SimpleFOCBLDC::configureCurrentSense(bool skip_align = false) {
  this->current_sense->linkDriver(this->driver);
  this->motor->linkCurrentSense(this->current_sense);
  
  // Scale the existing SimpleFOC gains by the configured channel multipliers.
  this->current_sense->gain_a *= current_a_gain;         // SimpleFOC
  this->current_sense->gain_b *= current_b_gain;         // SimpleFOC
  this->current_sense->gain_c *= current_c_gain;         // SimpleFOC

  this->current_sense->skip_align = skip_align;
}

// Initialize the linked components and return the FOC result when alignment runs.
int SimpleFOCBLDC::initialize(void) {
  // Initialize the sensor and driver before starting the motor.
  this->shaft_sensor->init();

  this->driver->init();

  if (this->current_sense != nullptr) this->current_sense->init();

  this->motor->init();
  // Keep the default result for modes that skip FOC initialization.
  int result = -1;
  if (this->closed_loop == true || this->control_mode == BLDCMotionControlMode::VoltageControl) {
    result = this->motor->initFOC();  // align sensor and start FOC
    // Store the electrical zero and direction reported by the motor.
    this->zero_electric_angle = this->motor->zero_electric_angle;
    this->sensor_direction = (Direction)this->motor->sensor_direction;
    Serial3.println(zero_electric_angle, 4);
  }

  if (this->closed_loop == false) {
    this->motor->sensor_direction = (Direction)this->sensor_direction;
  }

  // Serial.print("Sensor zero offset is:"); Serial.println(this->motor->zero_electric_angle, 4);
  // Serial.print("Sensor natural direction is: "); Serial.println(this->motor->sensor_direction == 1 ? "Direction::CW" : "Direction::CCW");
  // Serial.println("Motor Initialized");

  return result;
}

// Apply position, velocity, and current tuning to the linked motor.
void SimpleFOCBLDC::updateGains(BLDC_Gains gains_) {
  this->gains = gains_;
  // For position and velocity, a value of -1 keeps the existing setting.
  if (gains.P_pos != -1) motor->P_angle.P = gains.P_pos;    
  if (gains.I_pos != -1) motor->P_angle.I = gains.I_pos;
  if (gains.D_pos != -1) motor->P_angle.D = gains.D_pos;
  if (gains.tf_pos != -1) motor->LPF_angle.Tf = gains.tf_pos;
  // if (gains.output_ramp_pos != -1) motor->P_angle.output_ramp = gains.output_ramp_pos;

  if (gains.P_vel != -1) motor->PID_velocity.P = gains.P_vel;
  if (gains.I_vel != -1) motor->PID_velocity.I = gains.I_vel;
  if (gains.D_vel != -1) motor->PID_velocity.D = gains.D_vel;
  if (gains.tf_vel != -1) motor->LPF_velocity.Tf = gains.tf_vel;
  if (gains.output_ramp_vel != -1) motor->PID_velocity.output_ramp = gains.output_ramp_vel;

  // Apply q-axis and d-axis current gains, ramps, and filters.
  this->motor->PID_current_q.P = gains.Pq;                       // 3    - Arduino UNO/MEGA
  this->motor->PID_current_q.I = gains.Iq;                    // 300  - Arduino UNO/MEGA
  this->motor->PID_current_q.D = gains.Dq;
  // this->motor->PID_current_q.limit = gains.q_limit; 
  if (gains.q_ramp != -1) this->motor->PID_current_q.output_ramp = gains.q_ramp;                  // 1000 - Arduino UNO/MEGA
  if (gains.q_tf != -1) this->motor->LPF_current_q.Tf = gains.q_tf;                         // 0.01 - Arduino UNO/MEGA

  this->motor->PID_current_d.P = gains.Pd;                       // 3    - Arduino UNO/MEGA
  this->motor->PID_current_d.I = gains.Id;                    // 300  - Arduino UNO/MEGA
  this->motor->PID_current_d.D = gains.Dd;
  // this->motor->PID_current_d.limit = gains.d_limit; 
  if (gains.d_ramp != -1)this->motor->PID_current_d.output_ramp = gains.d_ramp;                  // 1000 - Arduino UNO/MEGA
  if (gains.q_tf != -1) this->motor->LPF_current_d.Tf = gains.d_tf;                         // 0.01 - Arduino UNO/MEGA
}

// Switch the motor controller to velocity mode.
void SimpleFOCBLDC::idleMotor(void) {
  this->motor->controller = MotionControlType::velocity;  
  // this->motor->controller = MotionControlType::velocity_openloop;
    // this->motor->enable();
  // this->motor->move(0);
}

// Store the caller-owned components for subsequent configuration.
void SimpleFOCBLDC::linkBLDC(BLDC_Links& links) {
	this->setShaftSensor(links.shaft_sensor);
	this->setDriver(links.driver);
	this->setMotor(links.motor);
	this->setCurrentSense(links.current_sense);
}

// Configure the linked sensor, PWM, driver, motor, and optional current sensing.
void SimpleFOCBLDC::configureBLDC(void) {
	this->configureShaftSensor();
	this->configurePWM(this->pwm_freq);
	this->configureDriver();
	this->configureMotor();
	if (this->current_sense != nullptr) this->configureCurrentSense(this->skip_align);
}

// Print the linked motor's controller gains and filter settings over Serial.
void SimpleFOCBLDC::printGains(void) {
  Serial.println("Position gains:");
  Serial.print("  P: "); Serial.println(motor->P_angle.P, 6);
  Serial.print("  I: "); Serial.println(motor->P_angle.I, 6);
  Serial.print("  D: "); Serial.println(motor->P_angle.D, 6);
  Serial.print("  LPF Tf: "); Serial.println(motor->LPF_angle.Tf, 6);

  Serial.println("Velocity gains:");
  Serial.print("  P: "); Serial.println(motor->PID_velocity.P, 6);
  Serial.print("  I: "); Serial.println(motor->PID_velocity.I, 6);
  Serial.print("  D: "); Serial.println(motor->PID_velocity.D, 6);
  Serial.print("  Output ramp: ");
  Serial.println(motor->PID_velocity.output_ramp, 6);
  Serial.print("  LPF Tf: "); Serial.println(motor->LPF_velocity.Tf, 6);

  Serial.println("Q-current gains:");
  Serial.print("  P: "); Serial.println(motor->PID_current_q.P, 6);
  Serial.print("  I: "); Serial.println(motor->PID_current_q.I, 6);
  Serial.print("  D: "); Serial.println(motor->PID_current_q.D, 6);
  Serial.print("  Output ramp: ");
  Serial.println(motor->PID_current_q.output_ramp, 6);
  Serial.print("  LPF Tf: "); Serial.println(motor->LPF_current_q.Tf, 6);

  Serial.println("D-current gains:");
  Serial.print("  P: "); Serial.println(motor->PID_current_d.P, 6);
  Serial.print("  I: "); Serial.println(motor->PID_current_d.I, 6);
  Serial.print("  D: "); Serial.println(motor->PID_current_d.D, 6);
  Serial.print("  Output ramp: ");
  Serial.println(motor->PID_current_d.output_ramp, 6);
  Serial.print("  LPF Tf: "); Serial.println(motor->LPF_current_d.Tf, 6);
}

#endif /* SIMPLEFOCBLDC_H_ */
