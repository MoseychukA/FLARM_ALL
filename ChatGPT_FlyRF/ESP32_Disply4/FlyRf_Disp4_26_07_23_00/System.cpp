#include "System.h"
#include <Arduino.h>
#include <esp_ota_ops.h>
#include <esp_err.h>
#include "HardwareConfig.h"
#include "DeviceInfo.h"
#include "EEPROMRF.h"
#include "Container.h"
#include "WiFiRF.h"
#include "WebRF.h"
#include "RS485Display.h"
#include "ESP32RF.h"
#include "Bluetooth.h"

// Do not confirm a freshly installed OTA image before the application proves
// that setup and the main loop are operating normally.
extern "C" bool verifyRollbackLater()
{
    return true;
}

static uint32_t g_lastLoopMs = 0;
static bool g_powerWasDisabled = false;
static bool g_otaMode = false;
static bool g_otaPendingVerification = false;
static bool g_otaBootConfirmed = true;
static uint32_t g_otaVerificationStartMs = 0;
static uint32_t g_otaLastConfirmAttemptMs = 0;
static uint32_t g_healthyLoopCount = 0;

static const uint32_t POWER_OFF_PULSE_MS = 6000UL;
static const uint32_t POWER_OFF_DEBOUNCE_MS = 30UL;
static const uint32_t OTA_CONFIRMATION_DELAY_MS = 15000UL;
static const uint32_t OTA_REQUIRED_LOOP_COUNT = 100UL;

static void beginOtaStartupVerification()
{
    const esp_partition_t* running = esp_ota_get_running_partition();
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    g_otaPendingVerification = running &&
        esp_ota_get_state_partition(running, &state) == ESP_OK &&
        state == ESP_OTA_IMG_PENDING_VERIFY;
    g_otaBootConfirmed = !g_otaPendingVerification;
    g_otaVerificationStartMs = millis();
    g_otaLastConfirmAttemptMs = 0;
    g_healthyLoopCount = 0;

    if (g_otaPendingVerification)
        Serial.println(F("[OTA] New firmware pending verification; stability test started"));
    else
        Serial.println(F("[OTA] Running firmware is already confirmed"));
}

static void serviceOtaStartupVerification()
{
    if (!g_otaPendingVerification) return;

    ++g_healthyLoopCount;
    const uint32_t now = millis();
    if ((uint32_t)(now - g_otaVerificationStartMs) < OTA_CONFIRMATION_DELAY_MS ||
        g_healthyLoopCount < OTA_REQUIRED_LOOP_COUNT ||
        (uint32_t)(now - g_otaLastConfirmAttemptMs) < 1000UL)
        return;

    g_otaLastConfirmAttemptMs = now;
    const esp_err_t result = esp_ota_mark_app_valid_cancel_rollback();
    if (result == ESP_OK)
    {
        g_otaPendingVerification = false;
        g_otaBootConfirmed = true;
        Serial.println(F("[OTA] Startup verified; new firmware confirmed"));
    }
    else
    {
        Serial.printf("[OTA] Confirmation failed: %s\r\n", esp_err_to_name(result));
    }
}

void SystemSetup()
{
    Serial.println();
    Serial.print(F("[SETUP] Version: "));
    Serial.println(DeviceInfo_programVersion());

    pinMode(POWER_ON_PIN, OUTPUT);
    digitalWrite(POWER_ON_PIN, HIGH);
    pinMode(POWER_TRACKER_PIN, OUTPUT);
    digitalWrite(POWER_TRACKER_PIN, LOW);
    pinMode(POWER_IN_PIN, INPUT_PULLUP);
    pinMode(BUTTON_2_PIN, INPUT_PULLUP);
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH);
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
    beginOtaStartupVerification();
    Serial.println(F("[SETUP] READY"));
}

void SystemLoop()
{
    serviceOtaStartupVerification();

    if (g_otaMode)
    {
        WiFi_loop();
        Web_loop();
        delay(1);
        return;
    }

    if (!g_powerWasDisabled && digitalRead(POWER_IN_PIN) == LOW)
    {
        digitalWrite(POWER_ON_PIN, HIGH);
        delay(POWER_OFF_DEBOUNCE_MS);
        if (digitalRead(POWER_IN_PIN) == LOW)
        {
            g_powerWasDisabled = true;
            Display_powerOff();
            digitalWrite(POWER_TRACKER_PIN, HIGH);
            delay(POWER_OFF_PULSE_MS);
            digitalWrite(POWER_TRACKER_PIN, LOW);
            delay(100);
            digitalWrite(POWER_ON_PIN, LOW);
        }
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
        digitalWrite(LED_PIN, (RS485Display_lastRxMs() && (now - RS485Display_lastRxMs() < 3000)) ? HIGH : LOW);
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
    return g_otaPendingVerification;
}

bool SystemOtaBootConfirmed()
{
    return g_otaBootConfirmed;
}

float SystemDisplayCourseDeg()
{
    return ThisAircraft.course;
}
