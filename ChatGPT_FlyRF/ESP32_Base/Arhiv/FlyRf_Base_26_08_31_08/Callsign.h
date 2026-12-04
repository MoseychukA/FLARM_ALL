#pragma once

#include <Arduino.h>

constexpr size_t FLYRF_CALLSIGN_LENGTH = 8U;
constexpr uint32_t FLYRF_CALLSIGN_NUMBER_MAX = 268435455UL;
constexpr char FLYRF_CALLSIGN_NUMBER_PREFIX = '#';
constexpr char FLYRF_CALLSIGN_LEGACY_NUMBER_PREFIX = '$';

enum CallsignInputResult : uint8_t
{
    CALLSIGN_INPUT_OK = 0,
    CALLSIGN_INPUT_EMPTY,
    CALLSIGN_INPUT_INVALID_START,
    CALLSIGN_INPUT_TEXT_TOO_LONG,
    CALLSIGN_INPUT_NUMBER_TOO_LONG,
    CALLSIGN_INPUT_NUMBER_INVALID,
    CALLSIGN_INPUT_NUMBER_TOO_LARGE
};

void Callsign_setDefault(char callsign[FLYRF_CALLSIGN_LENGTH]);
CallsignInputResult Callsign_encodeWebValue(const String& value,
                                           char callsign[FLYRF_CALLSIGN_LENGTH]);
String Callsign_decodeWebValue(const char callsign[FLYRF_CALLSIGN_LENGTH]);
bool Callsign_decodeStoredNumber(const char callsign[FLYRF_CALLSIGN_LENGTH],
                                 uint32_t& number);
bool Callsign_isStoredValueValid(const char callsign[FLYRF_CALLSIGN_LENGTH]);
bool Callsign_formatDisplayValue(const char callsign[FLYRF_CALLSIGN_LENGTH],
                                 char* output, size_t outputSize);
