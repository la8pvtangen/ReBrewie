#pragma once
#include <Arduino.h>

void TWIInit(void);
uint8_t PressureReadAll(int16_t*, uint16_t*, uint8_t);
uint8_t ScanTWI();
