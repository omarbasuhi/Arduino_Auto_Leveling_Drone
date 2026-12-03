#include "settings.h"
#include <EEPROM.h>

uint8_t eeprom_data[EE_SIZE];

void eeprom_load() {
  for (uint8_t i = 0; i < EE_SIZE; i++) eeprom_data[i] = EEPROM.read(i);
}

bool eeprom_signature_ok() {
  return eeprom_data[EE_SIGNATURE]     == 'J' &&
         eeprom_data[EE_SIGNATURE + 1] == 'M' &&
         eeprom_data[EE_SIGNATURE + 2] == 'B';
}
