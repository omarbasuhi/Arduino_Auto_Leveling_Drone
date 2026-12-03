#pragma once
#include <Arduino.h>

// EEPROM layout written by the YMFC-AL setup program
constexpr uint8_t EE_SIZE        = 36;
constexpr uint8_t EE_CHANNEL_MAP = 23;   // + function(1..4): roll, pitch, throttle, yaw
constexpr uint8_t EE_GYRO_ROLL   = 28;
constexpr uint8_t EE_GYRO_PITCH  = 29;
constexpr uint8_t EE_GYRO_YAW    = 30;
constexpr uint8_t EE_IMU_TYPE    = 31;   // 1 = MPU-6050
constexpr uint8_t EE_IMU_ADDR    = 32;
constexpr uint8_t EE_SIGNATURE   = 33;   // 'J' 'M' 'B'

extern uint8_t eeprom_data[EE_SIZE];

void eeprom_load();
bool eeprom_signature_ok();
