/*
  Модуль NMEA.cpp
  Назначение:
  - Формирование и отправка текстовых выходных сообщений о полетных данных.

  Основные задачи модуля:
  - Генерировать NMEA-строки нашего самолета и сторонних целей.
  - Формировать контейнерный текстовый вывод для Serial/RS485/UDP/Bluetooth.
  - Соблюдать выбранные в WEB-интерфейсе режимы вывода.
  - Сопровождать вывод диагностикой и объявлением активного режима Serial.
*/

#include "NMEA.h"
#include "TrafficDB.h"
#include "DeviceInfo.h"
#include "EEPROMRF.h"
#include "RS485Display.h"
#include "Bluetooth.h"
#include "GNSS.h"
#include "Baro.h"
#include "RF.h"
#include "LANRF.h"
#include "WiFiRF.h"
#include <TimeLib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295769236907684886f
#endif

static bool g_rs485Ready = false;
static NMEADiag g_diag = {};
static uint8_t g_lastAnnouncedSerialMode = 0xFFU;
static uint32_t g_lastPgrmzMs = 0;

static const char* serialModeHeaderName(uint8_t mode)
{
    switch (mode)
    {
        case OUTPUT_MODE_CONTAINER: return "Container";
        case OUTPUT_MODE_NMEA: return "NMEA";
        case OUTPUT_MODE_FLARM: return "FLARM RX";
        case OUTPUT_MODE_LORA_RAW: return "LoRa RAW RX";
        case OUTPUT_MODE_MAVLINK: return "MAVLink";
        case OUTPUT_MODE_ADSB_ESP32: return "ADSB ESP32S3 RX";
        default: return "Off";
    }
}

void NMEA_announceSerialModeIfNeeded()
{
    const uint8_t mode = (settings != nullptr) ? settings->serial_out : OUTPUT_MODE_OFF;
    if (mode == g_lastAnnouncedSerialMode)
    {
        return;
    }

    g_lastAnnouncedSerialMode = mode;
    if (mode == OUTPUT_MODE_MAVLINK)
    {
        return;
    }

    Serial.print("=== SERIAL MODE: ");
    Serial.print(serialModeHeaderName(mode));
    Serial.print(" ===\r\n");
    vTaskDelay(pdMS_TO_TICKS(4));
}

static uint8_t nmeaChecksum(const char* sentenceWithoutChecksum)
{
    uint8_t cs = 0;
    if (sentenceWithoutChecksum == nullptr) return 0;
    while (*sentenceWithoutChecksum)
    {
        cs ^= (uint8_t)*sentenceWithoutChecksum++;
    }
    return cs;
}

static size_t wrapNMEALine(const char* body, char* out, size_t outSize)
{
    if (body == nullptr || out == nullptr || outSize < 8)
    {
        return 0;
    }

    const uint8_t cs = nmeaChecksum(body);
    const int written = snprintf(out, outSize, "$%s*%02X\r\n", body, cs);
    if (written <= 0 || (size_t)written >= outSize)
    {
        return 0;
    }
    return (size_t)written;
}

static void rs485Write(const char* data, size_t len)
{
    if (!g_rs485Ready || data == nullptr || len == 0)
    {
        return;
    }

#if SOC_GPIO_PIN_RS485_DE >= 0
    digitalWrite(SOC_GPIO_PIN_RS485_DE, HIGH);
    delayMicroseconds(100);
#endif
    RS485_SERIAL.write((const uint8_t*)data, len);
    RS485_SERIAL.flush();
#if SOC_GPIO_PIN_RS485_DE >= 0
    delayMicroseconds(100);
    digitalWrite(SOC_GPIO_PIN_RS485_DE, LOW);
#endif
}

static bool sendNmeaToConfiguredOutput(const char* line, size_t len)
{
    if (settings == nullptr || line == nullptr || len == 0)
    {
        return false;
    }

    g_diag.nmeaOutput = settings->nmea_out;
    g_diag.udpPort = (settings->udp_port != 0U) ? settings->udp_port : (uint16_t)NMEA_UDP_PORT;
    g_diag.bluetoothMode = settings->bluetooth;

    bool sent = false;
    switch (settings->nmea_out)
    {
        case NMEA_OUTPUT_SERIAL:
            Serial.write((const uint8_t*)line, len);
            ++g_diag.sentencesSerial;
            sent = true;
            break;
        case NMEA_OUTPUT_UDP:
        {
            bool udpSent = false;
            if (LAN_udpWorking())
            {
                LAN_sendUDP((const uint8_t*)line, len);
                udpSent = true;
            }
            if (WiFi_transmitUDP(g_diag.udpPort, (const uint8_t*)line, len))
            {
                udpSent = true;
            }
            if (udpSent)
            {
                ++g_diag.sentencesUDP;
                sent = true;
            }
            break;
        }
        case NMEA_OUTPUT_BLUETOOTH:
            {
                const size_t written = Bluetooth_write((const uint8_t*)line, len);
                if (written > 0)
                {
                    ++g_diag.sentencesBluetooth;
                    sent = true;
                }
            }
            break;
        case NMEA_OUTPUT_OFF:
        default:
            break;
    }

    if (settings->serial_out == OUTPUT_MODE_NMEA && settings->nmea_out != NMEA_OUTPUT_SERIAL)
    {
        Serial.write((const uint8_t*)line, len);
        ++g_diag.sentencesSerial;
        sent = true;
    }

    if (settings->rs485_out == OUTPUT_MODE_NMEA)
    {
        rs485Write(line, len);
        ++g_diag.sentencesRS485;
        sent = true;
    }

    return sent;
}

static void sendContainerToConfiguredOutputs(const char* line, size_t len)
{
    if (settings == nullptr || line == nullptr || len == 0)
    {
        return;
    }

    g_diag.serialMode = settings->serial_out;
    g_diag.rs485Mode = settings->rs485_out;

    // Для Serial в режиме OUTPUT_MODE_CONTAINER используется штатный дамп
    // ThisAircraft / Container[i] ниже в NMEA_loop().
    // Здесь оставляем вывод контейнера только для RS485, чтобы при выборе
    // "Вывод данных в Serial = Container" в Serial не появлялся второй,
    // лишний формат строк вида ICAO=... .
    if (settings->rs485_out != OUTPUT_MODE_RS485_DISPLAY && settings->rs485_out == OUTPUT_MODE_CONTAINER)
    {
        rs485Write(line, len);
        ++g_diag.sentencesRS485;
    }
}

static bool aircraftHasCoordinates(const Aircraft& ac)
{
    return fabsf(ac.lat) > 0.00001f || fabsf(ac.lon) > 0.00001f;
}

static void sanitizeCallsign(const char* src, char* dst, size_t dstSize)
{
    if (dst == nullptr || dstSize == 0) return;
    memset(dst, 0, dstSize);
    if (src == nullptr) return;

    size_t outIdx = 0;
    for (size_t i = 0; src[i] != '\0' && outIdx < (dstSize - 1); ++i)
    {
        const char c = src[i];
        if (c == ' ' || c == ',' || c == '*') break;
        dst[outIdx++] = c;
    }
    dst[outIdx] = 0;
}

static void makeFallbackCallsign(const Aircraft& ac, char* dst, size_t dstSize)
{
    if (dst == nullptr || dstSize == 0) return;
    const char* prefix = "T";
    switch (ac.protocol)
    {
        case RF_PROTOCOL_LEGACY:    prefix = "FLR"; break;
        case RF_PROTOCOL_OGNTP:     prefix = "OGN"; break;
        case RF_PROTOCOL_P3I:       prefix = "PAW"; break;
        case RF_PROTOCOL_ADSB_1090: prefix = "ADS"; break;
        case RF_PROTOCOL_ADSB_UAT:  prefix = "UAT"; break;
        case RF_PROTOCOL_FANET:     prefix = "FAN"; break;
        case RF_PROTOCOL_APRS:      prefix = "HAM"; break;
        default:                    break;
    }
    snprintf(dst, dstSize, "%s_%06lX", prefix, (unsigned long)(ac.addr & 0xFFFFFFUL));
}

static bool getOwnshipPosition(float& lat, float& lon)
{
    lat = ThisAircraft.latitude;
    lon = ThisAircraft.longitude;

    if (fabsf(lat) <= 0.00001f && fabsf(lon) <= 0.00001f)
    {
        lat = ThisAircraft.local_latitude;
        lon = ThisAircraft.local_longitude;
    }
    if (fabsf(lat) <= 0.00001f && fabsf(lon) <= 0.00001f && GNSS_coordinatesValid())
    {
        lat = GNSS_latitude();
        lon = GNSS_longitude();
    }

    return fabsf(lat) > 0.00001f || fabsf(lon) > 0.00001f;
}

static bool outputTimeValid()
{
    return GNSS_timeValid() ||
           (settings != nullptr && FlyRfMode_usesLocalCoordinates(settings->mode));
}

static uint8_t outputCentisecond()
{
    return GNSS_timeValid() ? GNSS_timeCentisecond() : 0U;
}

static bool buildDateTimeFields(char* utcTime, size_t utcTimeSize, char* utcDate, size_t utcDateSize)
{
    if (!outputTimeValid() || utcTime == nullptr || utcDate == nullptr || utcTimeSize < 7 || utcDateSize < 7)
    {
        return false;
    }

    const time_t t = now();
    snprintf(utcTime, utcTimeSize, "%02d%02d%02d", hour(t), minute(t), second(t));
    snprintf(utcDate, utcDateSize, "%02d%02d%02d", day(t), month(t), year(t) % 100);
    return true;
}

// - utcTime: Временная отметка, интервал или значение тайм-аута.
// - body: Параметр геометрии, координаты, размера или угла.
static void sendOwnshipRMC()
{
    if (settings == nullptr) return;
    float lat = 0.0f;
    float lon = 0.0f;
    if (!getOwnshipPosition(lat, lon) || !outputTimeValid()) return;
    const char latHem = (lat >= 0.0f) ? 'N' : 'S';
    const char lonHem = (lon >= 0.0f) ? 'E' : 'W';
    const float absLat = fabsf(lat);
    const float absLon = fabsf(lon);
    const int latDeg = (int)absLat;
    const int lonDeg = (int)absLon;
    const float latMin = (absLat - (float)latDeg) * 60.0f;
    const float lonMin = (absLon - (float)lonDeg) * 60.0f;

    char utcTime[16] = {};
    char utcDate[16] = {};
    if (!buildDateTimeFields(utcTime, sizeof(utcTime), utcDate, sizeof(utcDate))) return;

    char body[160];
    char sentence[180];
    snprintf(body, sizeof(body),
             "GPRMC,%s.%02u,A,%02d%07.4f,%c,%03d%07.4f,%c,%.1f,%.1f,%s,,,P",
             utcTime,
             (unsigned)outputCentisecond(),
             latDeg, latMin, latHem,
             lonDeg, lonMin, lonHem,
             ThisAircraft.speed,
             ThisAircraft.course,
             utcDate);
    const size_t len = wrapNMEALine(body, sentence, sizeof(sentence));
    sendNmeaToConfiguredOutput(sentence, len);
}

// - utcTime: Временная отметка, интервал или значение тайм-аута.
// - body: Параметр геометрии, координаты, размера или угла.
static void sendOwnshipGGA()
{
    if (settings == nullptr) return;
    float lat = 0.0f;
    float lon = 0.0f;
    if (!getOwnshipPosition(lat, lon) || !outputTimeValid()) return;
    const char latHem = (lat >= 0.0f) ? 'N' : 'S';
    const char lonHem = (lon >= 0.0f) ? 'E' : 'W';
    const float absLat = fabsf(lat);
    const float absLon = fabsf(lon);
    const int latDeg = (int)absLat;
    const int lonDeg = (int)absLon;
    const float latMin = (absLat - (float)latDeg) * 60.0f;
    const float lonMin = (absLon - (float)lonDeg) * 60.0f;
    char utcTime[16] = {};
    char utcDate[16] = {};
    if (!buildDateTimeFields(utcTime, sizeof(utcTime), utcDate, sizeof(utcDate))) return;
    (void)utcDate;

    char body[160];
    char sentence[180];
    const float hdop = (ThisAircraft.hdop > 0U) ? ((float)ThisAircraft.hdop / 100.0f) : 2.3f;
    snprintf(body, sizeof(body),
             "GPGGA,%s.%02u,%02d%07.4f,%c,%03d%07.4f,%c,3,,%.1f,%.1f,M,%.1f,M,,",
             utcTime,
             (unsigned)outputCentisecond(),
             latDeg, latMin, latHem,
             lonDeg, lonMin, lonHem,
             (double)hdop,
             (double)ThisAircraft.altitude,
             (double)ThisAircraft.geoid_separation);
    const size_t len = wrapNMEALine(body, sentence, sizeof(sentence));
    sendNmeaToConfiguredOutput(sentence, len);
}

static void sendOwnshipGSA()
{
    float lat = 0.0f;
    float lon = 0.0f;
    if (settings == nullptr || !getOwnshipPosition(lat, lon)) return;

    const float hdop = (ThisAircraft.hdop > 0U) ? ((float)ThisAircraft.hdop / 100.0f) : 2.3f;
    const float vdop = 1.2f;
    const float pdop = sqrtf(hdop * hdop + vdop * vdop);
    char body[96];
    char sentence[112];
    snprintf(body, sizeof(body), "GPGSA,A,3,,,,,,,,,,,,,%.1f,%.1f,%.1f",
             (double)pdop, (double)hdop, (double)vdop);
    const size_t len = wrapNMEALine(body, sentence, sizeof(sentence));
    sendNmeaToConfiguredOutput(sentence, len);
}

// - body: Параметр геометрии, координаты, размера или угла.
static void sendOwnshipPGRMZ()
{
    if (settings == nullptr) return;
    if ((uint32_t)(millis() - g_lastPgrmzMs) < 1000UL) return;

    const int altitudeFt = constrain((int)lroundf(ThisAircraft.pressure_altitude * 3.28084f), -1000, 60000);
    char body[64];
    char sentence[80];
    snprintf(body, sizeof(body), "PGRMZ,%d,f,%c", altitudeFt,
             GNSS_coordinatesValid() ? '3' : '1');
    const size_t len = wrapNMEALine(body, sentence, sizeof(sentence));
    if (len > 0)
    {
        sendNmeaToConfiguredOutput(sentence, len);
        g_lastPgrmzMs = millis();
    }
}

static void sendOwnshipLK8EX1()
{
    const int altitudeMeters =
        constrain((int)lroundf(ThisAircraft.pressure_altitude), -1000, 99998);
    const int verticalSpeedCms =
        (int)lroundf((float)ThisAircraft.vert_rate * 0.508f);
    const int temperatureC =
        constrain((int)lroundf(Baro_available() ? Baro_temperatureC() : 0.0f), -99, 98);

    char body[96];
    char sentence[112];
    snprintf(body, sizeof(body), "LK8EX1,999999,%d,%d,%d,0.0",
             altitudeMeters, verticalSpeedCms, temperatureC);
    const size_t len = wrapNMEALine(body, sentence, sizeof(sentence));
    sendNmeaToConfiguredOutput(sentence, len);
}

static void sendOwnshipHeartbeat()
{
    if (settings == nullptr || ThisAircraft.addr == 0U) return;

    uint32_t txPackets = 0;
    uint32_t rxPackets = 0;
    RF_GetPacketCounters(txPackets, rxPackets);

    char body[96];
    char sentence[112];
    snprintf(body, sizeof(body), "PSRFH,%06lX,%u,%lu,%lu,0",
             (unsigned long)(ThisAircraft.addr & 0xFFFFFFUL),
             (unsigned)settings->rf_protocol,
             (unsigned long)rxPackets,
             (unsigned long)txPackets);
    const size_t len = wrapNMEALine(body, sentence, sizeof(sentence));
    sendNmeaToConfiguredOutput(sentence, len);
}

static int exportSignalSource(uint8_t source)
{
    /*
     * Совместимость с форматом FlyRf24_08_30_01:
     *   0 - LoRa/FLARM
     *   1 - ADS-B/DUMP1090
     *   2 - текстовая строка GSM/Iridium
     *
     * Внутри текущего проекта TrafficSource использует другие значения
     * (1 = FLARM/LoRa, 2 = ADS-B). Для $FLYRF наружу возвращаем старую
     * кодировку, иначе сторонние UDP-приемники смещают/отбрасывают цель.
     */
    switch (source)
    {
        case TRAFFIC_SOURCE_FLARM_LORA: return 1;
        case TRAFFIC_SOURCE_ADSB_DUMP1090: return 2;
        default: return 0;
    }
}

static bool aircraftAltitudeLooksMissing(const Aircraft& ac)
{
    return ac.altitude <= 0.5f && ThisAircraft.altitude > 100.0f;
}

static float exportAircraftAltitude(const Aircraft& ac)
{
    if (aircraftAltitudeLooksMissing(ac))
    {
        return ThisAircraft.altitude;
    }
    return ac.altitude;
}

static float exportAircraftPressureAltitude(const Aircraft& ac, float exportAltitude)
{
    if (ac.pressure_altitude < -100.0f || ac.pressure_altitude <= 0.5f)
    {
        return exportAltitude;
    }
    return ac.pressure_altitude;
}

// - body: Параметр геометрии, координаты, размера или угла.
static void sendAircraftFLYRF(const Aircraft& ac)
{
    if (settings == nullptr) return;
    if (!ac.valid || ac.addr == 0U || !aircraftHasCoordinates(ac)) return;
    // Пакет, уже принятый из LAN, нельзя снова передавать в LAN:
    // несколько устройств иначе будут бесконечно ретранслировать одну цель.
    if (ac.signal_source == TRAFFIC_SOURCE_FLYRF_LAN) return;

    char callsign[9] = {};
    memcpy(callsign, ac.callsign, 8);
    callsign[8] = '\0';

    const float exportAltitude = exportAircraftAltitude(ac);
    const float exportPressureAltitude = exportAircraftPressureAltitude(ac, exportAltitude);

    char body[256];
    char sentence[280];
    snprintf(body, sizeof(body),
             "FLYRF,%06lX,%d,%8.8s,%d,%d,%d,%d,%d,%.6f,%.6f,%d,%d,%d,%d,%u",
             (unsigned long)(ac.addr & 0xFFFFFFUL),
             ac.squawk,
             callsign,
             (int)lroundf(exportAltitude),
             (int)lroundf(exportPressureAltitude),
             (int)lroundf(ac.speed),
             (int)lroundf(ac.course),
             ac.vert_rate,
             (double)ac.latitude,
             (double)ac.longitude,
             (int)ac.aircraft_type,
             exportSignalSource(ac.signal_source),
             (int)ac.hour_msg,
             (int)ac.min_msg,
             (unsigned)ac.delay_time_msg);

    const size_t len = wrapNMEALine(body, sentence, sizeof(sentence));
    sendNmeaToConfiguredOutput(sentence, len);
}

static void sendOwnshipFLYRF()
{
    if (settings == nullptr || settings->nmea_out != NMEA_OUTPUT_UDP)
    {
        return;
    }

    // В отличие от OGNTP-пакета положения, $FLYRF переносит все восемь байт
    // callsign. Поэтому собственный пакет нужен принимающему устройству для
    // сопоставления адреса цели с текстовым или числовым именем.
    Aircraft own = EmptyFO;
    own.addr = ThisAircraft.addr;
    own.addr_type = ADDR_TYPE_ICAO;
    own.squawk = ThisAircraft.squawk;
    memcpy(own.callsign, ThisAircraft.callsign, sizeof(own.callsign));
    own.altitude = ThisAircraft.altitude;
    own.pressure_altitude = ThisAircraft.pressure_altitude;
    own.speed = ThisAircraft.speed;
    own.course = ThisAircraft.course;
    own.vert_rate = ThisAircraft.vert_rate;
    own.latitude = ThisAircraft.latitude;
    own.longitude = ThisAircraft.longitude;
    own.aircraft_type = ThisAircraft.aircraft_type;
    own.signal_source = TRAFFIC_SOURCE_UNKNOWN;
    own.timestamp = (ThisAircraft.timestamp > 0)
        ? ThisAircraft.timestamp
        : (time_t)(millis() / 1000UL);
    own.timemsg = own.timestamp;
    own.hour_msg = (uint8_t)hour();
    own.min_msg = (uint8_t)minute();
    own.delay_time_msg = 0U;
    own.valid = own.addr != 0U;

    if ((own.aircraft_type & 0x0FU) == AIRCRAFT_TYPE_STATIC)
    {
        own.aircraft_type = AIRCRAFT_TYPE_STATIC;
        own.speed = 0.0f;
        own.course = 0.0f;
        own.vert_rate = 0;
        if (settings->lan_enabled != 0U || FlyRfMode_usesLocalCoordinates(settings->mode))
        {
            own.altitude = (float)settings->lan_object_altitude;
            own.pressure_altitude = own.altitude;
        }
    }

    sendAircraftFLYRF(own);
}

// - body: Параметр геометрии, координаты, размера или угла.
static void sendAircraftPFLAA(const Aircraft& ac, int& totalObjects, float& hpDistance, int& hpRelNorth, int& hpRelEast, int& hpAltDiff, uint32_t& hpAddr)
{
    if (settings == nullptr) return;
    if (!ac.valid || ac.addr == 0U) return;
    if (!aircraftHasCoordinates(ac)) return;
    if (ThisAircraft.local_latitude == 0.0f && ThisAircraft.local_longitude == 0.0f) return;

    const float exportAltitude = exportAircraftAltitude(ac);
    const int relNorth = (int)lroundf(ac.distance * cosf(ac.bearing * DEG_TO_RAD));
    const int relEast = (int)lroundf(ac.distance * sinf(ac.bearing * DEG_TO_RAD));
    const int relVertical = (int)lroundf(exportAltitude - ThisAircraft.altitude);
    const int alarmLevel = (ac.alarm_level >= 0) ? ac.alarm_level : 0;
    char callsign[16] = {};
    sanitizeCallsign(ac.callsign, callsign, sizeof(callsign));
    if (callsign[0] == '\0')
    {
        makeFallbackCallsign(ac, callsign, sizeof(callsign));
    }

    char climbRate[12] = {};
    snprintf(climbRate, sizeof(climbRate), "%.1f", ac.vert_rate / 196.8504f);

    char body[220];
    char sentence[244];
    snprintf(body, sizeof(body),
             "PFLAA,%d,%d,%d,%d,%u,%06lX!%s,%d,,%d,%s,%X",
             alarmLevel,
             relNorth,
             relEast,
             relVertical,
             (unsigned)min((uint8_t)3U, ac.addr_type),
             (unsigned long)(ac.addr & 0xFFFFFFUL),
             callsign,
             (int)lroundf(ac.course),
             (int)lroundf(ac.speed),
             climbRate,
             (unsigned)ac.aircraft_type);

    const size_t len = wrapNMEALine(body, sentence, sizeof(sentence));
    if (len > 0)
    {
        sendNmeaToConfiguredOutput(sentence, len);
        ++totalObjects;
        if (ac.distance < hpDistance)
        {
            hpDistance = ac.distance;
            hpRelNorth = relNorth;
            hpRelEast = relEast;
            hpAltDiff = relVertical;
            hpAddr = ac.addr & 0xFFFFFFUL;
        }
    }
}

// - body: Параметр геометрии, координаты, размера или угла.
static void sendPFLAU(int totalObjects, float hpDistance, int hpRelNorth, int hpRelEast, int hpAltDiff, uint32_t hpAddr)
{
    if (settings == nullptr) return;

    char body[160];
    char sentence[180];
    float ownLat = 0.0f;
    float ownLon = 0.0f;
    const int gnssStatus = getOwnshipPosition(ownLat, ownLon) ? 2 : 0;
    int relBearing = 0;
    if (hpDistance < 1.0e9f)
    {
        relBearing = (int)lroundf(atan2f((float)hpRelEast, (float)hpRelNorth) * 57.2957795f - ThisAircraft.course);
        while (relBearing < -180) relBearing += 360;
        while (relBearing > 180) relBearing -= 360;
        snprintf(body, sizeof(body),
                 "PFLAU,%d,1,%d,1,0,%d,2,%d,%d,%06lX",
                 totalObjects,
                 gnssStatus,
                 relBearing,
                 hpAltDiff,
                 (int)lroundf(hpDistance),
                 (unsigned long)hpAddr);
    }
    else
    {
        snprintf(body, sizeof(body),
                 "PFLAU,0,1,%d,1,0,,0,,,",
                 gnssStatus);
    }
    const size_t len = wrapNMEALine(body, sentence, sizeof(sentence));
    sendNmeaToConfiguredOutput(sentence, len);
}

// - line: Счетчик, индекс, позиция или номер элемента.
static void sendAircraftContainer(const Aircraft& ac)
{
    char line[180];  // Текстовая строка или буфер: хранит входное сообщение, сформированный ответ либо промежуточный текст.
    const int written = snprintf(line, sizeof(line),
                                 "ICAO=%06lX,SRC=%u,LAT=%.6f,LON=%.6f,ALT=%d,SPD=%.1f,CRS=%.1f,RSSI=%d,SNR=%.1f,AGE=%lu\r\n",
                                 (unsigned long)ac.icao,
                                 (unsigned)ac.source,
                                 ac.lat,
                                 ac.lon,
                                 (int)lroundf(ac.altitude),
                                 ac.speed,
                                 ac.course,
                                 ac.rssi,
                                 ac.snr,
                                 (unsigned long)(millis() - ac.lastUpdate));
    if (written > 0)
    {
        sendContainerToConfiguredOutputs(line, (size_t)written);
    }
}

static void makeCallsignString(const char* src, char* dst, size_t dstSize)
{
    if (dst == nullptr || dstSize == 0)
    {
        return;
    }

    memset(dst, 0, dstSize);
    if (src == nullptr)
    {
        return;
    }

    const size_t copyLen = dstSize > 0 ? min((size_t)8, dstSize - 1) : 0;
    memcpy(dst, src, copyLen);
    dst[copyLen] = 0;
}

static void printLocalAircraftToSerial(const LocalAircraftState& ac)
{
    char callsign[9] = {};
    makeCallsignString(ac.callsign, callsign, sizeof(callsign));
    Serial.printf("%06X:%d:%8s:%.0f:%.0f:%.0f:%.0f:%d:%.6f:%.6f\r\n",
                  (unsigned)(ac.addr & 0xFFFFFFUL),
                  ac.squawk,
                  callsign,
                  (double)ac.altitude,
                  (double)ac.altitude,
                  (double)ac.speed,
                  (double)ac.course,
                  ac.vert_rate,
                  (double)ac.latitude,
                  (double)ac.longitude);
    vTaskDelay(pdMS_TO_TICKS(4));
}

static void printContainerAircraftToSerial(const ufo_t* ac)
{
    if (ac == nullptr)
    {
        return;
    }

    char callsign[9] = {};
    makeCallsignString(ac->callsign, callsign, sizeof(callsign));
    Serial.printf("%06X:%d:%8s:%.0f:%.0f:%.0f:%.0f:%d:%.6f:%.6f:%d:%d:%d\r\n",
                  (unsigned)(ac->addr & 0xFFFFFFUL),
                  ac->squawk,
                  callsign,
                  (double)ac->altitude,
                  (double)ac->altitude,
                  (double)ac->speed,
                  (double)ac->course,
                  ac->vert_rate,
                  (double)ac->latitude,
                  (double)ac->longitude,
                  (int)ac->rssi_LoRa,
                  (int)ac->rssi_adsb,
                  (int)ac->signal_source);
    vTaskDelay(pdMS_TO_TICKS(4));
}

static void printContainerDump(const ufo_t* arr, int n)
{
    if (arr == nullptr || n <= 0)
    {
        return;
    }
    for (int i = 0; i < n; ++i)
    {
        Serial.print("Container[");
        Serial.print(i);
        Serial.print("]:");
        printContainerAircraftToSerial(&arr[i]);
    }
    vTaskDelay(pdMS_TO_TICKS(4));
}

void NMEA_setup()
{
    memset(&g_diag, 0, sizeof(g_diag));
    g_lastAnnouncedSerialMode = 0xFFU;
    g_lastPgrmzMs = 0;

#if SOC_GPIO_PIN_RS485_DE >= 0
    pinMode(SOC_GPIO_PIN_RS485_DE, OUTPUT);
    digitalWrite(SOC_GPIO_PIN_RS485_DE, LOW);
#endif

#if SOC_GPIO_PIN_RS485_RX >= 0 && SOC_GPIO_PIN_RS485_TX >= 0
    if (settings == nullptr || settings->rs485_out != OUTPUT_MODE_RS485_DISPLAY)
    {
        RS485_SERIAL.setRxBufferSize(1024);
        RS485_SERIAL.setTxBufferSize(1024);
        RS485_SERIAL.begin(115200, SERIAL_8N1, SOC_GPIO_PIN_RS485_RX, SOC_GPIO_PIN_RS485_TX);
        g_rs485Ready = true;
    }
    else
    {
        g_rs485Ready = false;
    }
#else
    g_rs485Ready = false;
#endif

    g_diag.rs485Ready = g_rs485Ready;
}

void NMEA_loop()
{
    static uint32_t lastSendMs = 0;
    const uint32_t nowMs = millis();
    if ((uint32_t)(nowMs - lastSendMs) < NMEA_UPDATE_INTERVAL_MS)
    {
        return;
    }
    lastSendMs = nowMs;

    const Aircraft* list = TrafficDB.getList();

    NMEA_announceSerialModeIfNeeded();

    if (settings != nullptr && settings->serial_out == OUTPUT_MODE_CONTAINER)
    {
        Serial.print("ThisAircraft:");
        printLocalAircraftToSerial(ThisAircraft);
        Serial.println("--------------------------------------------------------------------");
        printContainerDump(list, MAX_AIRCRAFT);
        Serial.println("===========================================================================");
    }

    sendOwnshipGGA();
    sendOwnshipGSA();
    sendOwnshipRMC();
    sendOwnshipFLYRF();

    int totalObjects = 0;
    float hpDistance = 1.0e9f;
    int hpRelNorth = 0;
    int hpRelEast = 0;
    int hpAltDiff = 0;
    uint32_t hpAddr = 0;

    for (int i = 0; i < MAX_AIRCRAFT; ++i)
    {
        if (!list[i].valid)
        {
            continue;
        }

        sendAircraftPFLAA(list[i], totalObjects, hpDistance, hpRelNorth, hpRelEast, hpAltDiff, hpAddr);
        sendAircraftFLYRF(list[i]);
        sendAircraftContainer(list[i]);
    }

    sendPFLAU(totalObjects, hpDistance, hpRelNorth, hpRelEast, hpAltDiff, hpAddr);
    sendOwnshipHeartbeat();
    sendOwnshipPGRMZ();
    sendOwnshipLK8EX1();

    ++g_diag.batchesSent;
    g_diag.lastBatchMs = nowMs;
}

void NMEA_fini()
{
    if (g_rs485Ready)
    {
        RS485_SERIAL.flush();
        RS485_SERIAL.end();
    }
    g_rs485Ready = false;
    g_diag.rs485Ready = false;
}

bool NMEA_getDiag(NMEADiag& outDiag)
{
    outDiag = g_diag;
    return true;
}
