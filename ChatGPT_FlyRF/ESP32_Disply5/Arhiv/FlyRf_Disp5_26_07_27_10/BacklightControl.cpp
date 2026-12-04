#include "BacklightControl.h"

#include <Wire.h>
#include "EEPROMRF.h"
#include "ProjectHardware.h"

namespace
{
constexpr uint8_t BH1750_ADDR_LOW = 0x23;
constexpr uint8_t BH1750_ADDR_HIGH = 0x5C;
constexpr uint8_t BH1750_POWER_ON = 0x01;
constexpr uint8_t BH1750_RESET = 0x07;
constexpr uint8_t BH1750_CONTINUOUS_HIGH_RES = 0x10;
constexpr uint32_t SENSOR_RETRY_MS = 10000;
constexpr uint32_t SAMPLE_INTERVAL_MS = 500;
constexpr uint32_t DIAGNOSTIC_INTERVAL_MS = 5000;
constexpr uint8_t MAX_STEP_PERCENT = 3;
constexpr uint8_t BACKLIGHT_LEDC_CHANNEL = 7;

uint8_t g_sensorAddress = 0;
bool g_sensorPresent = false;
bool g_haveLux = false;
float g_filteredLux = 0.0f;
uint8_t g_currentPercent = 100;
uint32_t g_lastSampleMs = 0;
uint32_t g_lastProbeMs = 0;
uint32_t g_lastDiagnosticMs = 0;

void initializeI2cBus()
{
    Wire.end();
    pinMode(PROJECT_PIN_I2C_SDA, INPUT_PULLUP);
    pinMode(PROJECT_PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PROJECT_PIN_I2C_SCL, HIGH);
    delay(2);

    if (digitalRead(PROJECT_PIN_I2C_SDA) == LOW)
    {
        Serial.println(F("[I2C] SDA is LOW; attempting bus recovery"));
        for (uint8_t pulse = 0; pulse < 9 &&
                                digitalRead(PROJECT_PIN_I2C_SDA) == LOW; ++pulse)
        {
            digitalWrite(PROJECT_PIN_I2C_SCL, LOW);
            delayMicroseconds(10);
            digitalWrite(PROJECT_PIN_I2C_SCL, HIGH);
            delayMicroseconds(10);
        }
    }

    Wire.begin(PROJECT_PIN_I2C_SDA, PROJECT_PIN_I2C_SCL, 100000);
    Wire.setTimeOut(50);
    delay(10);
}

void scanI2cBus()
{
    uint8_t count = 0;
    Serial.print(F("[I2C] Devices:"));
    for (uint8_t address = 3; address < 0x78; ++address)
    {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() == 0)
        {
            Serial.print(F(" 0x"));
            if (address < 0x10) Serial.print('0');
            Serial.print(address, HEX);
            ++count;
        }
    }
    if (!count) Serial.print(F(" none"));
    Serial.println();
}

bool writeCommand(uint8_t address, uint8_t command)
{
    Wire.beginTransmission(address);
    Wire.write(command);
    return Wire.endTransmission() == 0;
}

bool startSensor(uint8_t address)
{
    Wire.beginTransmission(address);
    if (Wire.endTransmission() != 0) return false;
    if (!writeCommand(address, BH1750_POWER_ON)) return false;
    if (!writeCommand(address, BH1750_RESET)) return false;
    if (!writeCommand(address, BH1750_CONTINUOUS_HIGH_RES)) return false;
    g_sensorAddress = address;
    g_sensorPresent = true;
    g_haveLux = false;
    return true;
}

bool probeSensor()
{
    for (uint8_t attempt = 0; attempt < 3; ++attempt)
    {
        if (startSensor(BH1750_ADDR_LOW) || startSensor(BH1750_ADDR_HIGH))
            return true;
        delay(20);
    }
    return false;
}

bool readLux(float& lux)
{
    if (!g_sensorPresent || Wire.requestFrom(g_sensorAddress, (uint8_t)2) != 2) return false;
    const uint16_t raw = ((uint16_t)Wire.read() << 8) | (uint16_t)Wire.read();
    lux = (float)raw / 1.2f;
    return isfinite(lux);
}

uint8_t targetPercent(float lux)
{
    const settings_t* s = EEPROM_getSettings();
    if (!s->backlight_auto) return s->backlight_max_percent;
    if (lux <= s->backlight_dark_lux) return s->backlight_min_percent;
    if (lux >= s->backlight_bright_lux) return s->backlight_max_percent;

    const float position = (lux - s->backlight_dark_lux) /
                           (float)(s->backlight_bright_lux - s->backlight_dark_lux);
    return (uint8_t)lroundf(s->backlight_min_percent +
        position * (s->backlight_max_percent - s->backlight_min_percent));
}

void applyPercent(uint8_t percent)
{
    percent = constrain(percent, 0, 100);
    const uint32_t maxDuty = (1UL << PROJECT_LCD_BL_PWM_BITS) - 1UL;
    const uint32_t duty = (maxDuty * percent + 50U) / 100U;
    ledcWriteChannel(BACKLIGHT_LEDC_CHANNEL, duty);
    g_currentPercent = percent;
    project_backlight_percent = percent;
}

void approachPercent(uint8_t target)
{
    if (target > g_currentPercent)
        applyPercent(target < g_currentPercent + MAX_STEP_PERCENT
                         ? target : g_currentPercent + MAX_STEP_PERCENT);
    else if (target < g_currentPercent)
        applyPercent(target > (int)g_currentPercent - MAX_STEP_PERCENT
                         ? target : g_currentPercent - MAX_STEP_PERCENT);
}
}

float project_light_lux = NAN;
uint8_t project_backlight_percent = 100;

void BacklightControl_setup()
{
    pinMode(PROJECT_PIN_LCD_BL_PWM, OUTPUT);
    digitalWrite(PROJECT_PIN_LCD_BL_PWM, HIGH);
    if (!ledcAttachChannel(PROJECT_PIN_LCD_BL_PWM, PROJECT_LCD_BL_PWM_FREQ,
                           PROJECT_LCD_BL_PWM_BITS, BACKLIGHT_LEDC_CHANNEL))
    {
        Serial.println(F("[BACKLIGHT] LEDC attach failed; output remains HIGH"));
        return;
    }

    Serial.println(F("[BACKLIGHT] Startup PWM test: 0% -> 100% in 3 seconds"));
    for (uint8_t percent = 0; percent <= 100; ++percent)
    {
        applyPercent(percent);
        delay(30);
    }
    applyPercent(100);
    Serial.println(F("[BACKLIGHT] Startup PWM test completed"));

    initializeI2cBus();
    scanI2cBus();
    g_lastProbeMs = millis();
    if (probeSensor())
    {
        Serial.print(F("[BH1750] Detected at 0x"));
        Serial.println(g_sensorAddress, HEX);
    }
    else
    {
        Serial.println(F("[BH1750] Not detected; backlight remains at 100%"));
    }
}

void BacklightControl_loop()
{
    const uint32_t now = millis();
    if (!g_sensorPresent)
    {
        applyPercent(100);
        if ((uint32_t)(now - g_lastProbeMs) >= SENSOR_RETRY_MS)
        {
            g_lastProbeMs = now;
            if (probeSensor()) Serial.println(F("[BH1750] Sensor connection restored"));
        }
        return;
    }
    if ((uint32_t)(now - g_lastSampleMs) < SAMPLE_INTERVAL_MS) return;
    g_lastSampleMs = now;

    float lux = 0.0f;
    if (!readLux(lux))
    {
        g_sensorPresent = false;
        project_light_lux = NAN;
        applyPercent(100);
        Serial.println(F("[BH1750] Read failed; backlight set to 100%"));
        return;
    }

    if (!g_haveLux)
    {
        g_filteredLux = lux;
        g_haveLux = true;
    }
    else
    {
        g_filteredLux += (lux - g_filteredLux) * 0.20f;
    }
    project_light_lux = g_filteredLux;
    const uint8_t target = targetPercent(g_filteredLux);
    approachPercent(target);

    if ((uint32_t)(now - g_lastDiagnosticMs) >= DIAGNOSTIC_INTERVAL_MS)
    {
        g_lastDiagnosticMs = now;
        Serial.print(F("[BH1750] lux="));
        Serial.print(g_filteredLux, 1);
        Serial.print(F(" target="));
        Serial.print(target);
        Serial.print(F("% output="));
        Serial.print(g_currentPercent);
        Serial.println('%');
    }
}

bool BacklightControl_sensorPresent()
{
    return g_sensorPresent;
}

float BacklightControl_lux()
{
    return project_light_lux;
}

uint8_t BacklightControl_percent()
{
    return g_currentPercent;
}
