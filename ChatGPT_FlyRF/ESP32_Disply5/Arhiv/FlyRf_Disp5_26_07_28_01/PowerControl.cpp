#include "PowerControl.h"

#include <Arduino.h>
#include "HardwareConfig.h"
#include "ESP32RF.h"

static constexpr uint32_t POWER_OFF_CONFIRM_MS = 30UL;
static constexpr uint32_t POWER_OFF_PULSE_MS = 6000UL;

static uint32_t g_powerOffHighSinceMs = 0;
static bool g_shutdownStarted = false;
static bool g_earlySetupDone = false;

void PowerControl_earlySetup()
{
    if (g_earlySetupDone) return;
    pinMode(POWER_TRACKER_PIN, OUTPUT);
    digitalWrite(POWER_TRACKER_PIN, LOW);
    g_earlySetupDone = true;
}

void PowerControl_setup()
{
    PowerControl_earlySetup();
    pinMode(POWER_IN_PIN, INPUT);

    // Сначала гарантированно выключаем импульс отключения, затем включаем
    // удержание питания. GPIO41 остается HIGH во время всей работы.
    pinMode(POWER_ON_PIN, OUTPUT);
    digitalWrite(POWER_ON_PIN, HIGH);

    if (digitalRead(POWER_IN_PIN) != LOW)
        Serial.println(F("[POWER] WARNING: GPIO46 is HIGH at startup"));
    else
        Serial.println(F("[POWER] GPIO46 LOW; power hold GPIO41 HIGH"));
}

bool PowerControl_loop()
{
    if (g_shutdownStarted) return true;

    if (digitalRead(POWER_IN_PIN) == LOW)
    {
        g_powerOffHighSinceMs = 0;
        return false;
    }

    const uint32_t now = millis();
    if (g_powerOffHighSinceMs == 0)
    {
        g_powerOffHighSinceMs = now;
        return false;
    }
    if ((uint32_t)(now - g_powerOffHighSinceMs) < POWER_OFF_CONFIRM_MS)
        return false;

    g_shutdownStarted = true;
    Serial.println(F("[POWER] GPIO46 HIGH; shutdown sequence started"));
    Display_powerOff();
    digitalWrite(POWER_TRACKER_PIN, HIGH);
    delay(POWER_OFF_PULSE_MS);
    digitalWrite(POWER_TRACKER_PIN, LOW);
    digitalWrite(POWER_ON_PIN, LOW);
    Serial.println(F("[POWER] Power hold GPIO41 LOW"));
    return true;
}

bool PowerControl_shutdownStarted()
{
    return g_shutdownStarted;
}
