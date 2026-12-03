/*
 * YMFC-AL quadcopter flight controller - v2.0.0
 * Target: ATmega328P (Arduino Uno / Nano) + MPU-6050, 4 ESCs on D4..D7,
 *         PPM-per-channel receiver on D8..D11.
 *
 * !!! The loop MUST run at exactly 4000 us (250 Hz). The angle integration depends on it. !!!
 */
#include <Arduino.h>
#include "config.h"
#include "settings.h"
#include "imu.h"
#include "receiver.h"
#include "pid.h"

enum ArmState : uint8_t { DISARMED = 0, ARM_REQUESTED = 1, ARMED = 2 };

static ArmState      arm_state = DISARMED;
static PidController pid_roll  = { PID_GAINS_ROLL,  0, 0, 0 };
static PidController pid_pitch = { PID_GAINS_PITCH, 0, 0, 0 };
static PidController pid_yaw   = { PID_GAINS_YAW,   0, 0, 0 };

static int16_t  esc[5];                 // index 1..4
static float    battery_voltage;        // 0.01 V units
static uint32_t loop_timer;

static bool     failsafe_active   = false;
static int16_t  failsafe_throttle = 1000;
static uint8_t  failsafe_div      = 0;
static uint8_t  imu_fail_streak   = 0;

#ifdef DEBUG_SERIAL
static uint16_t debug_div      = 0;
static uint32_t max_cycle_us   = 0;
#endif

// ----------------------------------------------------------------------------
//  Helpers
// ----------------------------------------------------------------------------
// 1000 us pulse on all ESC outputs (keeps the ESCs from beeping while we wait)
static inline void esc_idle_pulse() {
  PORTD |= 0xF0;
  delayMicroseconds(1000);
  PORTD &= 0x0F;
}

// Blink the LED `code` times, forever. Motors get no signal.
//   1 = EEPROM empty -> run the YMFC-AL setup program first
//   2 = MPU-6050 missing / unsupported / not answering
//   3 = IMU read errors during gyro calibration
static void halt_with_code(uint8_t code) {
  PORTD &= 0x0F;
  for (;;) {
    for (uint8_t i = 0; i < code; i++) {
      digitalWrite(PIN_LED, HIGH); delay(200);
      digitalWrite(PIN_LED, LOW);  delay(200);
    }
    delay(1500);
  }
}

// Stick deflection in us, with the centre dead band removed
static inline float stick_deflection(int16_t v) {
  if (v > RC_DEADBAND_HIGH) return (float)(v - RC_DEADBAND_HIGH);
  if (v < RC_DEADBAND_LOW)  return (float)(v - RC_DEADBAND_LOW);
  return 0.0f;
}

static inline float read_battery() {
  return (analogRead(PIN_BATTERY) + BATTERY_DIODE_COMP) * BATTERY_SCALE;
}

// ----------------------------------------------------------------------------
//  Setup
// ----------------------------------------------------------------------------
void setup() {
#ifdef DEBUG_SERIAL
  Serial.begin(115200);
  Serial.println(F(FW_NAME " v" FW_VERSION " (DEBUG BUILD - bench only)"));
#endif

  eeprom_load();

  DDRD |= 0xF0;                 // D4..D7 outputs (ESCs)
  DDRB |= 0x30;                 // D12, D13 outputs (LEDs)
  PORTD &= 0x0F;
  digitalWrite(PIN_LED, HIGH);  // warning LED on during start-up

  if (!eeprom_signature_ok()) halt_with_code(1);
  if (!imu_init())            halt_with_code(2);

  // Give the ESCs ~5 s to initialise while sending idle pulses
  for (uint16_t i = 0; i < 1250; i++) {
    esc_idle_pulse();
    delayMicroseconds(3000);
  }

  // Gyro offset calibration - keep the craft still!
  imu_cal_begin();
  uint8_t  failures = 0;
  uint16_t blink    = 0;
  for (uint16_t n = 0; n < GYRO_CAL_SAMPLES;) {
    if ((blink++ % 15) == 0) digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    if (imu_read()) {
      imu_cal_add_sample();
      n++;
    } else if (++failures > 50) {
      halt_with_code(3);
    }
    esc_idle_pulse();
    delay(3);
  }
  imu_cal_finish();

  receiver_init();

  // Wait for a live receiver with throttle low and yaw not hard left
  uint8_t wait_cnt = 0;
  for (;;) {
    receiver_update();
    if (rc.throttle >= 990 && rc.throttle <= 1020 && rc.yaw >= 1400) break;
    esc_idle_pulse();
    delay(3);
    if (++wait_cnt == 125) {                       // every ~500 ms
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
      wait_cnt = 0;
    }
  }

  battery_voltage = read_battery();
  digitalWrite(PIN_LED, LOW);
  loop_timer = micros();
}

// ----------------------------------------------------------------------------
//  Main loop - exactly 4000 us per cycle
// ----------------------------------------------------------------------------
void loop() {
  // 1. Sensor processing (uses the data read at the end of the previous cycle)
  imu_update();

  // 2. Stick values, with failsafe substitution if the radio link is lost
  const bool signal_ok = receiver_signal_ok();
  int16_t r = rc.roll, p = rc.pitch, t = rc.throttle, y = rc.yaw;

  if (FAILSAFE_ENABLED && !signal_ok && arm_state == ARMED) {
    if (!failsafe_active) {
      failsafe_active   = true;
      failsafe_throttle = (t > FAILSAFE_START_MAX_THR) ? FAILSAFE_START_MAX_THR : t;
      failsafe_div      = 0;
    }
    if (++failsafe_div >= FAILSAFE_DECAY_LOOPS) {
      failsafe_div = 0;
      if (failsafe_throttle > ESC_IDLE) failsafe_throttle--;
    }
    r = p = y = RC_CENTER;                         // level the craft
    t = failsafe_throttle;
    if (failsafe_throttle <= ESC_IDLE) arm_state = DISARMED;
  } else if (signal_ok) {
    failsafe_active = false;
  }

  // 3. Arming state machine
  if (signal_ok) {
    switch (arm_state) {
      case DISARMED:
        if (t < ARM_THROTTLE_MAX && y < ARM_YAW_LEFT) arm_state = ARM_REQUESTED;
        break;
      case ARM_REQUESTED:
        if (t >= ARM_THROTTLE_MAX) {
          arm_state = DISARMED;                    // throttle raised too early: cancel
        } else if (y > ARM_YAW_CENTRE) {
          arm_state = ARMED;
          imu_reset_angles();                      // start from the accelerometer angle
          pid_reset(pid_roll); pid_reset(pid_pitch); pid_reset(pid_yaw);
        }
        break;
      case ARMED:
        if (t < ARM_THROTTLE_MAX && y > DISARM_YAW_RIGHT) arm_state = DISARMED;
        break;
    }
  }

  // 4. Setpoints in deg/s
  const float roll_sp  = (stick_deflection(r) - imu.roll_level_adjust)  / RC_SETPOINT_DIV;
  const float pitch_sp = (stick_deflection(p) - imu.pitch_level_adjust) / RC_SETPOINT_DIV;
  const float yaw_sp   = (t > ARM_THROTTLE_MAX) ? stick_deflection(y) / RC_SETPOINT_DIV : 0.0f;

  // 5. PID
  if (arm_state != ARMED) {
    pid_reset(pid_roll); pid_reset(pid_pitch); pid_reset(pid_yaw);
  } else if (PID_RESET_I_AT_IDLE && t < ESC_IDLE) {
    pid_reset_integral(pid_roll); pid_reset_integral(pid_pitch); pid_reset_integral(pid_yaw);
  }
  pid_update(pid_roll,  imu.rate_roll,  roll_sp);
  pid_update(pid_pitch, imu.rate_pitch, pitch_sp);
  pid_update(pid_yaw,   imu.rate_yaw,   yaw_sp);

  // 6. Battery (low-pass filtered)
  battery_voltage = battery_voltage * (1.0f - BATTERY_FILTER_NEW) + read_battery() * BATTERY_FILTER_NEW;
  if (battery_voltage < BATTERY_LOW && battery_voltage > BATTERY_MIN_VALID) digitalWrite(PIN_LED, HIGH);

  // 7. Motor mixing
  if (arm_state == ARMED) {
    if (t > THROTTLE_LIMIT) t = THROTTLE_LIMIT;

    esc[1] = t - pid_pitch.output + pid_roll.output - pid_yaw.output;   // front-right, CCW
    esc[2] = t + pid_pitch.output + pid_roll.output + pid_yaw.output;   // rear-right,  CW
    esc[3] = t + pid_pitch.output - pid_roll.output - pid_yaw.output;   // rear-left,   CCW
    esc[4] = t - pid_pitch.output - pid_roll.output + pid_yaw.output;   // front-left,  CW

    if (battery_voltage < BATTERY_COMP_FULL && battery_voltage > BATTERY_COMP_MIN) {
      const float comp = (BATTERY_COMP_FULL - battery_voltage) / BATTERY_COMP_DIV;
      for (uint8_t i = 1; i <= 4; i++) esc[i] += esc[i] * comp;
    }

    for (uint8_t i = 1; i <= 4; i++) {
      if (esc[i] < ESC_IDLE) esc[i] = ESC_IDLE;
      if (esc[i] > ESC_MAX)  esc[i] = ESC_MAX;
    }
  } else {
    for (uint8_t i = 1; i <= 4; i++) esc[i] = ESC_DISARMED;
  }

  // 8. Timing check + optional telemetry
  const uint32_t cycle_us = micros() - loop_timer;
  if (cycle_us > LOOP_OVERRUN_US) digitalWrite(PIN_LED, HIGH);

#ifdef DEBUG_SERIAL
  if (cycle_us > max_cycle_us) max_cycle_us = cycle_us;
  if (++debug_div >= 50) {                         // ~5 Hz, kept short so the TX buffer never blocks
    debug_div = 0;
    Serial.print(F("R:")); Serial.print(imu.angle_roll, 1);
    Serial.print(F(" P:")); Serial.print(imu.angle_pitch, 1);
    Serial.print(F(" V:")); Serial.print((int)battery_voltage);
    Serial.print(F(" S:")); Serial.print((int)arm_state);
    Serial.print(F(" L:")); Serial.println((unsigned long)max_cycle_us);
    max_cycle_us = 0;
  }
#endif

  // 9. Wait for the 4000 us tick, then output the ESC pulses
  while (micros() - loop_timer < LOOP_TIME_US);
  loop_timer = micros();

  PORTD |= 0xF0;                                   // all ESC lines high
  const uint32_t t1 = esc[1] + loop_timer;
  const uint32_t t2 = esc[2] + loop_timer;
  const uint32_t t3 = esc[3] + loop_timer;
  const uint32_t t4 = esc[4] + loop_timer;

  // While the pulses are running we have ~1000 us of spare time: read the sensors and receiver.
  if (imu_read()) {
    imu_fail_streak = 0;
  } else if (++imu_fail_streak > IMU_FAIL_LIMIT) {
    arm_state = DISARMED;                          // stale IMU data is not safe to fly on
    digitalWrite(PIN_LED, HIGH);
    imu_fail_streak = IMU_FAIL_LIMIT;
  }
  receiver_update();

  // End each pulse when its time is up (rollover-safe comparison)
  while (PORTD & 0xF0) {
    const uint32_t now = micros();
    if ((int32_t)(now - t1) >= 0) PORTD &= 0b11101111;
    if ((int32_t)(now - t2) >= 0) PORTD &= 0b11011111;
    if ((int32_t)(now - t3) >= 0) PORTD &= 0b10111111;
    if ((int32_t)(now - t4) >= 0) PORTD &= 0b01111111;
  }
}
