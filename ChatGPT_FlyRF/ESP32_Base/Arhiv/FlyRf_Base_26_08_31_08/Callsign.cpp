#include "Callsign.h"

#include <stdio.h>
#include <string.h>

namespace
{
    static bool isAsciiLetter(char c)
    {
        return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
    }

    static bool isAsciiDigit(char c)
    {
        return c >= '0' && c <= '9';
    }

    static int8_t hexValue(char c)
    {
        if (c >= '0' && c <= '9') return (int8_t)(c - '0');
        if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
        if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
        return -1;
    }

    static bool isNumericPrefix(char c)
    {
        return c == FLYRF_CALLSIGN_NUMBER_PREFIX ||
               c == FLYRF_CALLSIGN_LEGACY_NUMBER_PREFIX;
    }

    static bool decodeNumber(const char callsign[FLYRF_CALLSIGN_LENGTH], uint32_t& number)
    {
        if (!isNumericPrefix(callsign[0])) return false;
        uint32_t value = 0U;
        for (size_t i = 1U; i < FLYRF_CALLSIGN_LENGTH; ++i)
        {
            const int8_t digit = hexValue(callsign[i]);
            if (digit < 0) return false;
            value = (value << 4U) | (uint32_t)digit;
        }
        if (value > FLYRF_CALLSIGN_NUMBER_MAX) return false;
        number = value;
        return true;
    }
}

void Callsign_setDefault(char callsign[FLYRF_CALLSIGN_LENGTH])
{
    memset(callsign, ' ', FLYRF_CALLSIGN_LENGTH);
    memcpy(callsign, "FlyRF", 5U);
}

CallsignInputResult Callsign_encodeWebValue(const String& value,
                                           char callsign[FLYRF_CALLSIGN_LENGTH])
{
    const size_t length = value.length();
    if (length == 0U) return CALLSIGN_INPUT_EMPTY;

    const char first = value[0];
    if (isAsciiLetter(first))
    {
        if (length > FLYRF_CALLSIGN_LENGTH) return CALLSIGN_INPUT_TEXT_TOO_LONG;
        memset(callsign, ' ', FLYRF_CALLSIGN_LENGTH);
        memcpy(callsign, value.c_str(), length);
        return CALLSIGN_INPUT_OK;
    }

    if (!isAsciiDigit(first)) return CALLSIGN_INPUT_INVALID_START;
    if (length > 9U) return CALLSIGN_INPUT_NUMBER_TOO_LONG;

    uint64_t number = 0U;
    for (size_t i = 0; i < length; ++i)
    {
        const char c = value[i];
        if (!isAsciiDigit(c)) return CALLSIGN_INPUT_NUMBER_INVALID;
        number = number * 10U + (uint64_t)(c - '0');
    }
    if (number > (uint64_t)FLYRF_CALLSIGN_NUMBER_MAX) return CALLSIGN_INPUT_NUMBER_TOO_LARGE;

    char encoded[FLYRF_CALLSIGN_LENGTH + 1U] = {};
    snprintf(encoded, sizeof(encoded), "%c%07lX",
             FLYRF_CALLSIGN_NUMBER_PREFIX, (unsigned long)number);
    memcpy(callsign, encoded, FLYRF_CALLSIGN_LENGTH);
    return CALLSIGN_INPUT_OK;
}

String Callsign_decodeWebValue(const char callsign[FLYRF_CALLSIGN_LENGTH])
{
    if (isNumericPrefix(callsign[0]))
    {
        uint32_t number = 0U;
        if (decodeNumber(callsign, number)) return String(number);
    }

    size_t length = FLYRF_CALLSIGN_LENGTH;
    while (length > 0U && (callsign[length - 1U] == ' ' || callsign[length - 1U] == '\0')) --length;

    char text[FLYRF_CALLSIGN_LENGTH + 1U] = {};
    memcpy(text, callsign, length);
    return String(text);
}

bool Callsign_decodeStoredNumber(const char callsign[FLYRF_CALLSIGN_LENGTH],
                                 uint32_t& number)
{
    if (callsign == nullptr) return false;
    return decodeNumber(callsign, number);
}

bool Callsign_isStoredValueValid(const char callsign[FLYRF_CALLSIGN_LENGTH])
{
    if (isNumericPrefix(callsign[0]))
    {
        uint32_t number = 0U;
        return decodeNumber(callsign, number);
    }
    return isAsciiLetter(callsign[0]);
}

bool Callsign_formatDisplayValue(const char callsign[FLYRF_CALLSIGN_LENGTH],
                                 char* output, size_t outputSize)
{
    if (callsign == nullptr || output == nullptr || outputSize == 0U)
    {
        return false;
    }

    output[0] = '\0';

    // Новый формат "#" + 7 HEX-символов хранится только внутри char[8].
    // Старый префикс '$' принимается для бесшовного обновления EEPROM.
    // На TFT выводим исходное десятичное число без ведущих нулей.
    if (isNumericPrefix(callsign[0]))
    {
        uint32_t number = 0U;
        if (!decodeNumber(callsign, number))
        {
            return false;
        }
        snprintf(output, outputSize, "%lu", (unsigned long)number);
        return output[0] != '\0';
    }

    // Текстовое значение копируем побайтно. Исходный callsign остаётся строго
    // char[8]; завершающий ноль существует только во временном буфере вывода.
    size_t length = FLYRF_CALLSIGN_LENGTH;
    while (length > 0U &&
           (callsign[length - 1U] == ' ' || callsign[length - 1U] == '\0'))
    {
        --length;
    }
    if (length == 0U)
    {
        return false;
    }

    const size_t copyLength = (length < (outputSize - 1U))
        ? length
        : (outputSize - 1U);
    memcpy(output, callsign, copyLength);
    output[copyLength] = '\0';
    return copyLength > 0U;
}
