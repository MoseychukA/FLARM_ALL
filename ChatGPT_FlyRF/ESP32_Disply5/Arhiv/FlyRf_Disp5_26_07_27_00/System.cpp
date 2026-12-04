#include "System.h"
#include <Arduino.h>
#include "HardwareConfig.h"
#include "DeviceInfo.h"
#include "EEPROMRF.h"
#include "Container.h"
#include "WiFiRF.h"
#include "WebRF.h"
#include "RS485Display.h"
#include "ESP32RF.h"
#include "Bluetooth.h"
#include "OtaRollback.h"
#include "PowerControl.h"

static uint32_t g_lastLoopMs = 0;
static bool g_otaMode = false;

void SystemSetup()
{
    OtaRollback_begin();
    Serial.println();
    Serial.print(F("[SETUP] Version: "));
    Serial.println(DeviceInfo_programVersion());

    PowerControl_setup();
#if BUTTON_2_PIN >= 0
    pinMode(BUTTON_2_PIN, INPUT_PULLUP);
#endif
#if LED_PIN >= 0
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH);
#endif
#ifdef LED_LCD_PIN
    pinMode(LED_LCD_PIN, OUTPUT);
    digitalWrite(LED_LCD_PIN, HIGH);
#endif

    EEPROM_setup();
    TrafficDB.init();
    RS485Display_setup();
    WiFi_setup();
    Web_setup();
    Bluetooth_setup();
    Display_setup();
    Serial.println(F("[SETUP] READY"));
    OtaRollback_setSystemReady();
}

void SystemLoop()
{
    OtaRollback_loop();
    if (PowerControl_loop()) return;
    if (g_otaMode)
    {
        WiFi_loop();
        Web_loop();
        delay(1);
        return;
    }

    RS485Display_loop();
    WiFi_loop();
    Web_loop();
    Bluetooth_loop();
    Traffic_loop();
    Display_loop();

    const uint32_t now = millis();
    if ((uint32_t)(now - g_lastLoopMs) > 500)
    {
        g_lastLoopMs = now;
#if LED_PIN >= 0
        digitalWrite(LED_PIN, (RS485Display_lastRxMs() &&
            (uint32_t)(now - RS485Display_lastRxMs()) < BASE_LINK_TIMEOUT_MS) ? HIGH : LOW);
#endif
    }
}

void SystemEnterOtaMode()
{
    if (g_otaMode) return;
    g_otaMode = true;
    Bluetooth_fini();
    Serial.println(F("[OTA] Display, RS485 and Bluetooth processing paused"));
}

bool SystemOtaMode()
{
    return g_otaMode;
}

bool SystemOtaPendingVerification()
{
    return OtaRollback_pendingVerification();
}

bool SystemOtaBootConfirmed()
{
    return OtaRollback_bootConfirmed();
}

float SystemDisplayCourseDeg()
{
    return ThisAircraft.course;
}
