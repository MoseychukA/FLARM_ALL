/*
  Неблокирующий формирователь вспышки GPIO4 после успешной
  расшифровки пакета приемника 1090 МГц.
*/

#include "ActivityIndicator.h"

namespace
{
    constexpr uint32_t k1090FlashOnMs = 80UL;
    enum IndicatorState : uint8_t
    {
        INDICATOR_IDLE = 0,
        INDICATOR_1090_ON
    };

    portMUX_TYPE g_indicatorMux = portMUX_INITIALIZER_UNLOCKED;
    volatile bool g_1090Request = false;
    bool g_ready = false;
    IndicatorState g_state = INDICATOR_IDLE;
    uint32_t g_stateDeadlineMs = 0U;

    static void setLed(bool on)
    {
        digitalWrite(ACTIVITY_INDICATOR_PIN, on ? LOW : HIGH);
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
    g_1090Request = true;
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
        case INDICATOR_1090_ON:
            setLed(false);
            g_state = INDICATOR_IDLE;
            break;

        case INDICATOR_IDLE:
        default:
            break;
    }

    bool start1090 = false;
    portENTER_CRITICAL(&g_indicatorMux);
    if (g_1090Request)
    {
        g_1090Request = false;
        start1090 = true;
    }
    portEXIT_CRITICAL(&g_indicatorMux);

    if (start1090) start1090Pattern(nowMs);
}
