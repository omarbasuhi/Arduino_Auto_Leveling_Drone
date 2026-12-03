#include "imu.h"
#include "config.h"
#include "settings.h"
#include <Wire.h>

Imu imu;

static uint8_t gyro_address;
static int32_t cal_sum[4];
static float   gyro_offset[4];

static bool write_reg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(gyro_address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static int16_t read_reg(uint8_t reg) {
  Wire.beginTransmission(gyro_address);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom(gyro_address, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

// NOTE: the order of evaluation in "Wire.read()<<8 | Wire.read()" is undefined in C++,
// so the bytes are read explicitly.
static int16_t read_i16() {
  const uint8_t hi = Wire.read();
  const uint8_t lo = Wire.read();
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

bool imu_init() {
  if (eeprom_data[EE_IMU_TYPE] != 1) return false;       // only the MPU-6050 is supported
  gyro_address = eeprom_data[EE_IMU_ADDR];

  Wire.begin();
  Wire.setClock(400000UL);

  if (!write_reg(0x6B, 0x00)) return false;   // PWR_MGMT_1: wake up
  if (!write_reg(0x1B, 0x08)) return false;   // GYRO_CONFIG: 500 dps
  if (!write_reg(0x1C, 0x10)) return false;   // ACCEL_CONFIG: +/-8 g
  if (!write_reg(0x1A, 0x03)) return false;   // CONFIG: DLPF ~43 Hz

  if (read_reg(0x1B) != 0x08) return false;
  if (read_reg(0x1C) != 0x10) return false;
  if (read_reg(0x1A) != 0x03) return false;
  return true;
}

bool imu_read() {
  Wire.beginTransmission(gyro_address);
  Wire.write(0x3B);                                         // ACCEL_XOUT_H, auto-increment
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(gyro_address, (uint8_t)14) != 14) return false;

  imu.acc_raw[1]       = read_i16();
  imu.acc_raw[2]       = read_i16();
  imu.acc_raw[3]       = read_i16();
  imu.temperature_raw  = read_i16();
  imu.gyro_raw[1]      = read_i16();
  imu.gyro_raw[2]      = read_i16();
  imu.gyro_raw[3]      = read_i16();
  return true;
}

void imu_cal_begin() {
  for (uint8_t i = 0; i < 4; i++) { cal_sum[i] = 0; gyro_offset[i] = 0; }
}

void imu_cal_add_sample() {
  for (uint8_t i = 1; i <= 3; i++) cal_sum[i] += imu.gyro_raw[i];
}

void imu_cal_finish() {
  for (uint8_t i = 1; i <= 3; i++) gyro_offset[i] = (float)cal_sum[i] / GYRO_CAL_SAMPLES;
}

// Select an axis (bits 0-1) and optionally invert it (bit 7) as stored by the setup program
static inline float map_axis(const float *src, uint8_t cfg) {
  const float v = src[cfg & 0b00000011];
  return (cfg & 0b10000000) ? -v : v;
}

void imu_update() {
  float gyro[4] = { 0, 0, 0, 0 };
  float acc[4]  = { 0, 0, 0, 0 };
  for (uint8_t i = 1; i <= 3; i++) {
    gyro[i] = (float)imu.gyro_raw[i] - gyro_offset[i];
    acc[i]  = (float)imu.acc_raw[i];
  }

  const float g_roll  = map_axis(gyro, eeprom_data[EE_GYRO_ROLL]);
  const float g_pitch = map_axis(gyro, eeprom_data[EE_GYRO_PITCH]);
  const float g_yaw   = map_axis(gyro, eeprom_data[EE_GYRO_YAW]);

  const float acc_x = map_axis(acc, eeprom_data[EE_GYRO_PITCH]);
  const float acc_y = map_axis(acc, eeprom_data[EE_GYRO_ROLL]);
  const float acc_z = map_axis(acc, eeprom_data[EE_GYRO_YAW]);

  // Filtered rates in deg/s -> PID inputs
  imu.rate_roll  = imu.rate_roll  * RATE_FILTER_OLD + (g_roll  / GYRO_LSB_PER_DPS) * RATE_FILTER_NEW;
  imu.rate_pitch = imu.rate_pitch * RATE_FILTER_OLD + (g_pitch / GYRO_LSB_PER_DPS) * RATE_FILTER_NEW;
  imu.rate_yaw   = imu.rate_yaw   * RATE_FILTER_OLD + (g_yaw   / GYRO_LSB_PER_DPS) * RATE_FILTER_NEW;

  // Integrate gyro
  imu.angle_pitch += g_pitch * GYRO_TO_ANGLE;
  imu.angle_roll  += g_roll  * GYRO_TO_ANGLE;

  // Yaw coupling: transfer roll <-> pitch when the craft yaws (uses pre-update values)
  const float s = sinf(g_yaw * GYRO_TO_RAD_ANGLE);
  const float p = imu.angle_pitch;
  const float r = imu.angle_roll;
  imu.angle_pitch -= r * s;
  imu.angle_roll  += p * s;

  // Accelerometer angles (float math: the squared sum overflows a 32-bit long at +/-8 g)
  const float total = sqrtf(acc_x * acc_x + acc_y * acc_y + acc_z * acc_z);
  if (total > 0.0f) {
    if (fabsf(acc_y) < total) imu.angle_pitch_acc = asinf(acc_y / total) *  RAD_TO_DEG_F;
    if (fabsf(acc_x) < total) imu.angle_roll_acc  = asinf(acc_x / total) * -RAD_TO_DEG_F;
  }
  imu.angle_pitch_acc -= ACC_PITCH_TRIM;
  imu.angle_roll_acc  -= ACC_ROLL_TRIM;

  // Complementary filter
  imu.angle_pitch = imu.angle_pitch * FUSION_GYRO + imu.angle_pitch_acc * FUSION_ACC;
  imu.angle_roll  = imu.angle_roll  * FUSION_GYRO + imu.angle_roll_acc  * FUSION_ACC;

  if (AUTO_LEVEL) {
    imu.pitch_level_adjust = imu.angle_pitch * LEVEL_ADJUST_GAIN;
    imu.roll_level_adjust  = imu.angle_roll  * LEVEL_ADJUST_GAIN;
  } else {
    imu.pitch_level_adjust = 0;
    imu.roll_level_adjust  = 0;
  }
}

void imu_reset_angles() {
  imu.angle_pitch = imu.angle_pitch_acc;
  imu.angle_roll  = imu.angle_roll_acc;
}
