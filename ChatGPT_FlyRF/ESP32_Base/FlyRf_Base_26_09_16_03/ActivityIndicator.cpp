/*
  Неблокирующий формирователь вспышек GPIO4.
  События могут поступать из разных задач, поэтому запросы защищены
  критической секцией. Любое принятое событие отображается только двумя
  короткими вспышками, без предшествующего длинного включения.
*/

#include "ActivityIndicator.h"

namespace
{
    constexpr uint32_t kLoRaFlashOnMs = 15UL;
    constexpr uint32_t kLoRaFlashPauseMs = 25UL;
    enum IndicatorState : uint8_t
    {
        INDICATOR_IDLE = 0,
        INDICATOR_LORA_FIRST_ON,
        INDICATOR_LORA_PAUSE,
        INDICATOR_LORA_SECOND_ON
    };

    portMUX_TYPE g_indicatorMux = portMUX_INITIALIZER_UNLOCKED;
    volatile uint8_t g_loraRequests = 0U;
    bool g_ready = false;
    IndicatorState g_state = INDICATOR_IDLE;
    uint32_t g_stateDeadlineMs = 0U;

    static void setLed(bool on)
    {
        digitalWrite(ACTIVITY_INDICATOR_PIN, on ? LOW : HIGH);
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
    if (g_loraRequests < 3U) ++g_loraRequests;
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
