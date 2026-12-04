/*
  Неблокирующий формирователь вспышек GPIO4.
  События могут поступать из разных задач, поэтому запросы защищены
  критической секцией. Передача LoRa дает две короткие вспышки,
  прием 1090 МГц — одну более длинную.
*/

#include "ActivityIndicator.h"

namespace
{
    constexpr uint32_t kLoRaFlashOnMs = 70UL;
    constexpr uint32_t kLoRaFlashPauseMs = 90UL;
    constexpr uint32_t k1090FlashOnMs = 220UL;
    enum IndicatorState : uint8_t
    {
        INDICATOR_IDLE = 0,
        INDICATOR_1090_ON,
        INDICATOR_LORA_FIRST_ON,
        INDICATOR_LORA_PAUSE,
        INDICATOR_LORA_SECOND_ON
    };

    portMUX_TYPE g_indicatorMux = portMUX_INITIALIZER_UNLOCKED;
    volatile uint8_t g_loraRequests = 0U;
    volatile bool g_1090Request = false;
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

    static void start1090Pattern(uint32_t nowMs)
    {
        setLed(true);
        g_state = INDICATOR_1090_ON;
        g_stateDeadlineMs = nowMs + k1090FlashOnMs;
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
    if (g_loraRequests == 0U) g_1090Request = true;
    portEXIT_CRITICAL(&g_indicatorMux);
}

void ActivityIndicator_signalLoRaTransmit()
{
    portENTER_CRITICAL(&g_indicatorMux);
    if (g_loraRequests < 3U) ++g_loraRequests;
    g_1090Request = false;
    portEXIT_CRITICAL(&g_indicatorMux);
}

void ActivityIndicator_loop()
{
    if (!g_ready) ActivityIndicator_setup();

    const uint32_t nowMs = millis();

    bool startLoRa = false;
    portENTER_CRITICAL(&g_indicatorMux);
    if (g_loraRequests > 0U && (g_state == INDICATOR_IDLE || g_state == INDICATOR_1090_ON))
    {
        --g_loraRequests;
        startLoRa = true;
    }
    portEXIT_CRITICAL(&g_indicatorMux);

    // LoRa has priority: an active 1090 pulse must not delay the double flash.
    if (startLoRa)
    {
        startLoRaPattern(nowMs);
        return;
    }

    if (g_state != INDICATOR_IDLE && (int32_t)(nowMs - g_stateDeadlineMs) < 0)
    {
        return;
    }

    switch (g_state)
    {
        case INDICATOR_1090_ON:
            setLed(false);
            g_state = INDICATOR_IDLE;
            break;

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

    bool start1090 = false;
    portENTER_CRITICAL(&g_indicatorMux);
    if (g_loraRequests > 0U)
    {
        --g_loraRequests;
        startLoRa = true;
    }
    else if (g_1090Request)
    {
        g_1090Request = false;
        start1090 = true;
    }
    portEXIT_CRITICAL(&g_indicatorMux);

    if (startLoRa) startLoRaPattern(nowMs);
    else if (start1090) start1090Pattern(nowMs);
}
