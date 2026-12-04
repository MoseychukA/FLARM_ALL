/*
  Неблокирующий формирователь вспышек GPIO4.
  События могут поступать из разных задач, поэтому запросы защищены
  критической секцией. Индикация 1090 МГц имеет приоритет над LoRa.
*/

#include "ActivityIndicator.h"

namespace
{
    constexpr uint32_t kLoRaFlashOnMs = 15UL;
    constexpr uint32_t kLoRaFlashPauseMs = 25UL;
    constexpr uint32_t kAdsb1090FlashOnMs = 50UL;

    enum IndicatorState : uint8_t
    {
        INDICATOR_IDLE = 0,
        INDICATOR_LORA_FIRST_ON,
        INDICATOR_LORA_PAUSE,
        INDICATOR_LORA_SECOND_ON,
        INDICATOR_ADSB_ON
    };

    portMUX_TYPE g_indicatorMux = portMUX_INITIALIZER_UNLOCKED;
    volatile bool g_adsbRequest = false;
    volatile uint8_t g_loraRequests = 0U;
    bool g_ready = false;
    IndicatorState g_state = INDICATOR_IDLE;
    uint32_t g_stateDeadlineMs = 0U;

    static void setLed(bool on)
    {
        digitalWrite(ACTIVITY_INDICATOR_PIN, on ? LOW : HIGH);
    }

    static void startAdsbFlash(uint32_t nowMs)
    {
        setLed(true);
        g_state = INDICATOR_ADSB_ON;
        g_stateDeadlineMs = nowMs + kAdsb1090FlashOnMs;
    }

    static void startLoRaPattern(uint32_t nowMs)
    {
        setLed(true);
        g_state = INDICATOR_LORA_FIRST_ON;
        g_stateDeadlineMs = nowMs + kLoRaFlashOnMs;
    }
}

void ActivityIndicator_setup()
{
    if (g_ready) return;

    pinMode(ACTIVITY_INDICATOR_PIN, OUTPUT);
    setLed(false);
    g_state = INDICATOR_IDLE;
    g_stateDeadlineMs = 0U;
    g_ready = true;
}

void ActivityIndicator_signal1090Receive()
{
    portENTER_CRITICAL(&g_indicatorMux);
    g_adsbRequest = true;
    portEXIT_CRITICAL(&g_indicatorMux);
}

void ActivityIndicator_signalLoRaTransmit()
{
    portENTER_CRITICAL(&g_indicatorMux);
    if (g_loraRequests < 3U) ++g_loraRequests;
    portEXIT_CRITICAL(&g_indicatorMux);
}

void ActivityIndicator_loop()
{
    if (!g_ready) ActivityIndicator_setup();

    const uint32_t nowMs = millis();
    bool adsbRequested = false;

    portENTER_CRITICAL(&g_indicatorMux);
    adsbRequested = g_adsbRequest;
    g_adsbRequest = false;
    portEXIT_CRITICAL(&g_indicatorMux);

    // Пакет 1090 МГц начинает или продлевает длинную вспышку и не теряется,
    // даже если в этот момент выполнялась двойная LoRa-индикация.
    if (adsbRequested)
    {
        startAdsbFlash(nowMs);
        return;
    }

    if (g_state != INDICATOR_IDLE && (int32_t)(nowMs - g_stateDeadlineMs) < 0)
    {
        return;
    }

    switch (g_state)
    {
        case INDICATOR_LORA_FIRST_ON:
            setLed(false);
            g_state = INDICATOR_LORA_PAUSE;
            g_stateDeadlineMs = nowMs + kLoRaFlashPauseMs;
            return;

        case INDICATOR_LORA_PAUSE:
            setLed(true);
            g_state = INDICATOR_LORA_SECOND_ON;
            g_stateDeadlineMs = nowMs + kLoRaFlashOnMs;
            return;

        case INDICATOR_LORA_SECOND_ON:
        case INDICATOR_ADSB_ON:
            setLed(false);
            g_state = INDICATOR_IDLE;
            break;

        case INDICATOR_IDLE:
        default:
            break;
    }

    bool startLoRa = false;
    portENTER_CRITICAL(&g_indicatorMux);
    if (g_loraRequests > 0U)
    {
        --g_loraRequests;
        startLoRa = true;
    }
    portEXIT_CRITICAL(&g_indicatorMux);

    if (startLoRa) startLoRaPattern(nowMs);
}

