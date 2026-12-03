#pragma once
#include <Arduino.h>

// Standardised stick values, 1000 - 1500 - 2000 us
struct RcInput {
  int16_t roll;
  int16_t pitch;
  int16_t throttle;
  int16_t yaw;
};

extern RcInput rc;

void receiver_init();          // enable pin-change interrupts on D8..D11
void receiver_update();        // convert raw pulses using the EEPROM calibration
bool receiver_signal_ok();     // false if no valid pulse for RC_TIMEOUT_US
