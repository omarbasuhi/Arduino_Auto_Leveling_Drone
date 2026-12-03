#pragma once
#include <Arduino.h>

#define FW_NAME    "YMFC-AL Flight Controller"
#define FW_VERSION "2.0.0"

// ============================================================================
//  Timing  (the angle maths below assumes exactly 250 Hz - do not change
//  LOOP_TIME_US unless you also understand GYRO_TO_ANGLE)
// ============================================================================
constexpr uint32_t LOOP_TIME_US    = 4000;   // 250 Hz
constexpr uint32_t LOOP_OVERRUN_US = 4050;   // LED on if a cycle takes longer

// ============================================================================
//  Pins  (ESC outputs are PORTD bits 4-7 = D4..D7, receiver = PORTB bits 0-3 = D8..D11)
// ============================================================================
constexpr uint8_t PIN_LED     = 12;
constexpr uint8_t PIN_BATTERY = A0;

// ============================================================================
//  PID gains
// ============================================================================
struct PidGains { float p; float i; float d; float limit; };

const PidGains PID_GAINS_ROLL  = { 1.3f, 0.04f, 18.0f, 400.0f };
const PidGains PID_GAINS_PITCH = PID_GAINS_ROLL;
const PidGains PID_GAINS_YAW   = { 4.0f, 0.02f,  0.0f, 400.0f };

// Reset the I-term while armed but at idle throttle (stops wind-up on the ground)
constexpr bool PID_RESET_I_AT_IDLE = true;

// ============================================================================
//  Flight modes / filters
// ============================================================================
constexpr bool  AUTO_LEVEL         = true;
constexpr float LEVEL_ADJUST_GAIN  = 15.0f;

constexpr float RATE_FILTER_OLD    = 0.7f;      // gyro rate low-pass
constexpr float RATE_FILTER_NEW    = 0.3f;
constexpr float FUSION_GYRO        = 0.9996f;   // complementary filter
constexpr float FUSION_ACC         = 0.0004f;

// Spirit-level trim for the accelerometer (degrees)
constexpr float ACC_PITCH_TRIM     = 0.0f;
constexpr float ACC_ROLL_TRIM      = 0.0f;

// MPU-6050: +/-500 dps -> 65.5 LSB/dps ; +/-8 g
constexpr float GYRO_LSB_PER_DPS   = 65.5f;
constexpr float GYRO_TO_ANGLE      = 1.0f / ((1000000.0f / LOOP_TIME_US) * GYRO_LSB_PER_DPS); // 0.0000611
constexpr float GYRO_TO_RAD_ANGLE  = GYRO_TO_ANGLE * (PI / 180.0f);                           // 0.000001066
constexpr float RAD_TO_DEG_F       = 57.296f;
constexpr uint16_t GYRO_CAL_SAMPLES = 2000;

// ============================================================================
//  Receiver / stick handling  (all values in microseconds)
// ============================================================================
constexpr int16_t RC_CENTER          = 1500;
constexpr int16_t RC_DEADBAND_HIGH   = 1508;
constexpr int16_t RC_DEADBAND_LOW    = 1492;
constexpr float   RC_SETPOINT_DIV    = 3.0f;    // max rate ~164 deg/s

constexpr uint16_t RC_PULSE_MIN_US   = 800;     // ignore glitches outside this window
constexpr uint16_t RC_PULSE_MAX_US   = 2300;
constexpr uint32_t RC_TIMEOUT_US     = 500000UL;// no pulses for 0.5 s = signal lost

// Arming sequence: throttle low + yaw left -> yaw centre = ARMED
//                  throttle low + yaw full right = DISARMED
constexpr int16_t ARM_THROTTLE_MAX   = 1050;
constexpr int16_t ARM_YAW_LEFT       = 1050;
constexpr int16_t ARM_YAW_CENTRE     = 1450;
constexpr int16_t DISARM_YAW_RIGHT   = 1950;

// ============================================================================
//  ESC output
// ============================================================================
constexpr int16_t ESC_DISARMED       = 1000;
constexpr int16_t ESC_IDLE           = 1100;    // motors keep spinning when armed
constexpr int16_t ESC_MAX            = 2000;
constexpr int16_t THROTTLE_LIMIT     = 1800;    // headroom for the PID at full throttle

// ============================================================================
//  Battery (value is in 0.01 V units, 1260 = 12.6 V, 3S LiPo + diode)
// ============================================================================
constexpr float   BATTERY_DIODE_COMP = 65.0f;
constexpr float   BATTERY_SCALE      = 1.2317f;
constexpr float   BATTERY_FILTER_NEW = 0.08f;
constexpr float   BATTERY_LOW        = 1000.0f; // LED warning below 10.0 V
constexpr float   BATTERY_MIN_VALID  = 600.0f;  // below this: no battery connected
constexpr float   BATTERY_COMP_FULL  = 1240.0f; // thrust compensation reference
constexpr float   BATTERY_COMP_DIV   = 3500.0f;
constexpr float   BATTERY_COMP_MIN   = 800.0f;

// ============================================================================
//  Failsafe: if the radio signal is lost while armed, level the craft and
//  ramp the throttle down, then disarm.
// ============================================================================
constexpr bool    FAILSAFE_ENABLED         = true;
constexpr int16_t FAILSAFE_START_MAX_THR   = 1500;  // throttle is capped to this on entry
constexpr uint8_t FAILSAFE_DECAY_LOOPS     = 2;     // -1 us every N loops (~125 us/s)

// If the IMU stops answering for this many consecutive cycles -> disarm
constexpr uint8_t IMU_FAIL_LIMIT           = 25;
