/*
  Индикация расшифровки пакета 1090 МГц на GPIO4.
  Выход активен низким уровнем:
  - прием корректного пакета 1090 МГц: одна вспышка.
*/

#pragma once

#include <Arduino.h>

#ifndef ACTIVITY_INDICATOR_PIN
#define ACTIVITY_INDICATOR_PIN 4
#endif

void ActivityIndicator_setup();
void ActivityIndicator_loop();
void ActivityIndicator_signal1090Receive();
