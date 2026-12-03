#pragma once
#include <Arduino.h>

struct Imu {
  int16_t acc_raw[4];        // index 1..3
  int16_t gyro_raw[4];       // index 1..3
  int16_t temperature_raw;

  float rate_roll, rate_pitch, rate_yaw;        // filtered, deg/s (PID inputs)
  float angle_roll, angle_pitch;                // fused, degrees
  float angle_roll_acc, angle_pitch_acc;        // accelerometer only, degrees
  float roll_level_adjust, pitch_level_adjust;  // auto-level correction (stick units)
};

extern Imu imu;

bool imu_init();               // configure MPU-6050, verify registers
bool imu_read();               // read raw data over I2C, false on failure
void imu_cal_begin();
void imu_cal_add_sample();
void imu_cal_finish();         // computes gyro offsets
void imu_update();             // filters, angle integration, sensor fusion
void imu_reset_angles();       // snap angles to the accelerometer (at arming)
