#pragma once

#include <Arduino.h>

void BacklightControl_setup();
void BacklightControl_loop();
bool BacklightControl_sensorPresent();
float BacklightControl_lux();
uint8_t BacklightControl_percent();

