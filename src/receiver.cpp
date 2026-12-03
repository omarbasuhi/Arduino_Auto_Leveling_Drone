#include "receiver.h"
#include "config.h"
#include "settings.h"
#include <avr/interrupt.h>

RcInput rc = { 1500, 1500, 1000, 1500 };

// Index 1..4 = receiver input channel (D8..D11)
static volatile uint16_t rx_raw[5];
static volatile uint32_t rx_rise_us[5];
static volatile uint32_t rx_last_pulse_us = 0;
static volatile uint8_t  rx_last_pins = 0;

ISR(PCINT0_vect) {
  const uint32_t now     = micros();
  const uint8_t  pins    = PINB & 0x0F;
  const uint8_t  changed = pins ^ rx_last_pins;
  rx_last_pins = pins;

  for (uint8_t ch = 1; ch <= 4; ch++) {
    const uint8_t mask = 1 << (ch - 1);
    if (!(changed & mask)) continue;

    if (pins & mask) {
      rx_rise_us[ch] = now;                          // rising edge
    } else {
      const uint32_t width = now - rx_rise_us[ch];   // falling edge
      if (width >= RC_PULSE_MIN_US && width <= RC_PULSE_MAX_US) {
        rx_raw[ch] = (uint16_t)width;
        rx_last_pulse_us = now;
      }
    }
  }
}

void receiver_init() {
  rx_last_pins = PINB & 0x0F;
  PCICR  |= (1 << PCIE0);   // enable PCMSK0 scan
  PCMSK0 |= 0x0F;           // PCINT0..3 = D8..D11
}

bool receiver_signal_ok() {
  const uint8_t sreg = SREG;
  cli();
  const uint32_t last = rx_last_pulse_us;
  SREG = sreg;
  if (last == 0) return false;
  return (micros() - last) < RC_TIMEOUT_US;
}

// Atomic 16-bit read of a value written by the ISR
static uint16_t rx_get(uint8_t ch) {
  const uint8_t sreg = SREG;
  cli();
  const uint16_t v = rx_raw[ch];
  SREG = sreg;
  return v;
}

static inline int16_t ee_word(uint8_t hi_idx, uint8_t lo_idx) {
  return (int16_t)(((uint16_t)eeprom_data[hi_idx] << 8) | eeprom_data[lo_idx]);
}

// function: 1 = roll, 2 = pitch, 3 = throttle, 4 = yaw
static int16_t convert_channel(uint8_t function) {
  const uint8_t map     = eeprom_data[EE_CHANNEL_MAP + function];
  const uint8_t channel = map & 0b00000111;
  const bool    reverse = map & 0b10000000;

  if (channel < 1 || channel > 4) return RC_CENTER;       // corrupt EEPROM guard

  int16_t actual = (int16_t)rx_get(channel);
  const int16_t low    = ee_word(channel * 2 + 15, channel * 2 + 14);
  const int16_t center = ee_word(channel * 2 - 1,  channel * 2 - 2);
  const int16_t high   = ee_word(channel * 2 + 7,  channel * 2 + 6);

  if (center <= low || high <= center) return RC_CENTER;  // avoid divide by zero

  int16_t diff;
  if (actual < center) {
    if (actual < low) actual = low;
    diff = ((int32_t)(center - actual) * 500L) / (center - low);
    return reverse ? RC_CENTER + diff : RC_CENTER - diff;
  } else if (actual > center) {
    if (actual > high) actual = high;
    diff = ((int32_t)(actual - center) * 500L) / (high - center);
    return reverse ? RC_CENTER - diff : RC_CENTER + diff;
  }
  return RC_CENTER;
}

void receiver_update() {
  rc.roll     = convert_channel(1);
  rc.pitch    = convert_channel(2);
  rc.throttle = convert_channel(3);
  rc.yaw      = convert_channel(4);
}
