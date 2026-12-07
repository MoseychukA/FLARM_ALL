/*
  Модуль EEPROMRF.cpp
  Назначение:
  - Хранение, загрузка и нормализация всех пользовательских настроек проекта.

  Основные задачи модуля:
  - Читать настройки из EEPROM и проверять их корректность.
  - Заполнять значения по умолчанию при первом запуске или повреждении данных.
  - Сохранять изменения, внесенные через WEB-интерфейс и другие модули.
  - Поддерживать согласованность настроек вывода, режимов работы и порогов оповещения.
*/

#include "EEPROMRF.h"
#include "NMEA.h"
#include "DeviceInfo.h"
#include "Bluetooth.h"
#include "WiFiRF.h"
#include "RadioProtocols.h"
#include "RF.h"
#include "Container.h"
#include "Callsign.h"
#include <freqplan.h>
#include <string.h>

eeprom_t eeprom_block = {};
settings_t* settings = nullptr;



static bool normalizeFixed868Settings(settings_t* s)
{
    if (s == nullptr)
    {
        return false;
    }

    bool changed = false;

    if (s->band != RF_BAND_RU)
    {
        s->band = RF_BAND_RU; // Только 868.x МГц с шагом 0.1 МГц
        changed = true;
    }
    if (s->lora_fixed_channel != 1U)
    {
        s->lora_fixed_channel = 1U;
        changed = true;
    }
    if (s->lora_fixed_freq > 9U)
    {
        s->lora_fixed_freq = 8U;
        changed = true;
    }
    // Keep the stored power user-selectable. Values outside the SX127x range
    // are migrated to the project's former 20 dBm default.
    if (s->txpower < 2U || s->txpower > 20U)
    {
        s->txpower = 20U;
        changed = true;
    }

    if (s->lora_profile > 4U)
    {
        s->lora_profile = 0U;
        changed = true;
    }
    if (s->lora_custom_sf < 7U || s->lora_custom_sf > 12U)
    {
        s->lora_custom_sf = 12U;
        changed = true;
    }
    if (s->lora_custom_bw > 2U)
    {
        s->lora_custom_bw = 0U;
        changed = true;
    }
    if (s->lora_custom_cr > 3U)
    {
        s->lora_custom_cr = 3U;
        changed = true;
    }

    return changed;
}

static int16_t clampAlarmValue(int value, int lo, int hi)
{
    if (value < lo) return (int16_t)lo;
    if (value > hi) return (int16_t)hi;
    return (int16_t)value;
}

static bool normalizeAlarmSettings(settings_t* s)
{
    if (s == nullptr)
    {
        return false;
    }

    bool changed = false;

    const int16_t attention = clampAlarmValue(s->alarm_attention, 2000, 3000);
    const int16_t warning   = clampAlarmValue(s->alarm_warning,   200, 2000);
    const int16_t danger    = clampAlarmValue(s->alarm_danger,     10,  500);
    const int16_t height    = clampAlarmValue(s->alarm_height,     30,  300);

    if (s->alarm_attention != attention) { s->alarm_attention = attention; changed = true; }
    if (s->alarm_warning   != warning)   { s->alarm_warning   = warning;   changed = true; }
    if (s->alarm_danger    != danger)    { s->alarm_danger    = danger;    changed = true; }
    if (s->alarm_height    != height)    { s->alarm_height    = height;    changed = true; }

    if (s->alarm_warning > s->alarm_attention)
    {
        s->alarm_warning = s->alarm_attention;
        changed = true;
    }
    if (s->alarm_danger > s->alarm_warning)
    {
        s->alarm_danger = s->alarm_warning;
        changed = true;
    }

    return changed;
}

static int16_t clampLanObjectAltitude(int32_t altitudeMeters)
{
    if (altitudeMeters < FLYRF_LAN_ALTITUDE_MIN_M) return FLYRF_LAN_ALTITUDE_MIN_M;
    if (altitudeMeters > FLYRF_LAN_ALTITUDE_MAX_M) return FLYRF_LAN_ALTITUDE_MAX_M;
    return (int16_t)altitudeMeters;
}

static int16_t clampThresholdLevel(int value)
{
    if (value < 400) return 400;
    if (value > 1500) return 1500;
    return (int16_t)value;
}

bool EEPROM_isStandardGnssBaud(uint32_t baud)
{
    switch (baud)
    {
        case 4800UL:
        case 9600UL:
        case 19200UL:
        case 38400UL:
        case 57600UL:
        case 115200UL:
        case 230400UL:
        case 460800UL:
        case 921600UL:
            return true;
        default:
            return false;
    }
}

uint32_t EEPROM_normalizeGnssBaud(uint32_t baud)
{
    return EEPROM_isStandardGnssBaud(baud) ? baud : 9600UL;
}

static void setDefaultsBody()
{
    memset(&eeprom_block, 0, sizeof(eeprom_block));

    eeprom_block.field.magic   = FLYRF_EEPROM_MAGIC;
    eeprom_block.field.version = FLYRF_EEPROM_VERSION;

    eeprom_block.field.settings.mode = FLYRF_MODE_NORMAL;
    eeprom_block.field.settings.test_mode = TEST_MODE_STATIC;
    eeprom_block.field.settings.input_coordinates = IMPUT_COORD_GNSS;
    eeprom_block.field.settings.local_latitude  = 55.95501f;
    eeprom_block.field.settings.local_longitude = 37.23166f;
    eeprom_block.field.settings.serial_out = OUTPUT_MODE_OFF;
    eeprom_block.field.settings.rf_protocol = RF_PROTOCOL_OGNTP;
    eeprom_block.field.settings.band = RF_BAND_RU;
    eeprom_block.field.settings.aircraft_type = AIRCRAFT_TYPE_UNKNOWN;
    eeprom_block.field.settings.bluetooth = BLUETOOTH_OFF;
    eeprom_block.field.settings.display_enabled = 1;
    eeprom_block.field.settings.lan_enabled = 1;
    eeprom_block.field.settings.lan_object_altitude = 0;
    Callsign_setDefault(eeprom_block.field.settings.callsign);
    eeprom_block.field.settings.callsign_view = 0;
    eeprom_block.field.settings.wifi_mode = WIFI_CONTROL_ON;
    eeprom_block.field.settings.reserved_legacy_receiver = 0;
    eeprom_block.field.settings.adsb_esp32_serial_out = 0;
    eeprom_block.field.settings.gnss_baud = 9600UL;
    eeprom_block.field.settings.gnss_module = GNSS_MODULE_ATGM336H;
    eeprom_block.field.settings.lan_state_view = 1;
    eeprom_block.field.settings.gps_state_view = 1;
    eeprom_block.field.settings.tft_memory_view = 0;
    eeprom_block.field.settings.display_sos = 1;
    eeprom_block.field.settings.rs485_out = OUTPUT_MODE_RS485_DISPLAY;
    eeprom_block.field.settings.nmea_out = NMEA_OUTPUT_UDP;
    eeprom_block.field.settings.tracker_send = 2; // Auto by default
    eeprom_block.field.settings.threshold_level = 910;
    eeprom_block.field.settings.txpower = 20;
    eeprom_block.field.settings.g_localIP[0] = 192;
    eeprom_block.field.settings.g_localIP[1] = 168;
    eeprom_block.field.settings.g_localIP[2] = 1;
    eeprom_block.field.settings.g_localIP[3] = 155;
    eeprom_block.field.settings.g_gatewayIP[0] = 192;
    eeprom_block.field.settings.g_gatewayIP[1] = 168;
    eeprom_block.field.settings.g_gatewayIP[2] = 1;
    eeprom_block.field.settings.g_gatewayIP[3] = 1;
    eeprom_block.field.settings.g_subnetMask[0] = 255;
    eeprom_block.field.settings.g_subnetMask[1] = 255;
    eeprom_block.field.settings.g_subnetMask[2] = 255;
    eeprom_block.field.settings.g_subnetMask[3] = 0;
    eeprom_block.field.settings.g_dns_server[0] = 8;
    eeprom_block.field.settings.g_dns_server[1] = 8;
    eeprom_block.field.settings.g_dns_server[2] = 8;
    eeprom_block.field.settings.g_dns_server[3] = 8;
    eeprom_block.field.settings.lora_fixed_freq = 8; // 868.8 MHz default, Web: 868.0..868.9 MHz step 0.1
    eeprom_block.field.settings.lora_profile = 0;    // OGN compatible по умолчанию для совместимости
    eeprom_block.field.settings.lora_custom_sf = 12; // Пользовательский режим: максимальная дальность по умолчанию
    eeprom_block.field.settings.lora_custom_bw = 0;  // BW125
    eeprom_block.field.settings.lora_custom_cr = 3;  // CR4/8
    eeprom_block.field.settings.lora_fixed_channel = 1;
    eeprom_block.field.settings.radar_range_mode = 0; // Auto by default
    eeprom_block.field.settings.udp_port = FLYRF_DEFAULT_NMEA_UDP_PORT;
    eeprom_block.field.settings.block_addr[0] = 0U;
    eeprom_block.field.settings.block_addr[1] = 0U;
    eeprom_block.field.settings.block_addr[2] = 0U;
    eeprom_block.field.settings.alarm_attention = 3000;
    eeprom_block.field.settings.alarm_warning = 2000;
    eeprom_block.field.settings.alarm_danger = 500;
    eeprom_block.field.settings.alarm_height = 300;
}

void EEPROM_defaults(void)
{
    setDefaultsBody();
    settings = &eeprom_block.field.settings;
}

void EEPROM_setup(void)
{
    if (!EEPROM.begin(EEPROM_SIZE))
    {
        Serial.println("[EEPROM] begin failed, using defaults");
        EEPROM_defaults();
        return;
    }

    for (size_t i = 0; i < sizeof(eeprom_t); ++i)
    {
        eeprom_block.raw[i] = EEPROM.read((int)i);
    }

    if (eeprom_block.field.magic != FLYRF_EEPROM_MAGIC)
    {
        EEPROM_defaults();
        EEPROM_store();
    }
    else
    {
        settings = &eeprom_block.field.settings;
        if (eeprom_block.field.version != FLYRF_EEPROM_VERSION)
        {
            if (eeprom_block.field.version == FLYRF_EEPROM_PREV_VERSION)
            {
                // Структура EEPROM не менялась. Устаревшие значения callsign
                // не преобразуем: ниже они проходят общую проверку, в которой
                // единственным признаком числового имени является '#'.
                eeprom_block.field.version = FLYRF_EEPROM_VERSION;
                EEPROM_store();
            }
            else
            {
                EEPROM_defaults();
                EEPROM_store();
            }
        }
    }

    bool changed = false;
    if (settings != nullptr)
    {
        if (!EEPROM_isStandardGnssBaud(settings->gnss_baud))
        {
            settings->gnss_baud = 9600UL;
            changed = true;
        }
        if (settings->gnss_module > GNSS_MODULE_SIMCOM_A7663E)
        {
            settings->gnss_module = GNSS_MODULE_ATGM336H;
            changed = true;
        }
        if (settings->nmea_out > 3)
        {
            settings->nmea_out = NMEA_OUTPUT_UDP;
            changed = true;
        }
        if (settings->rf_protocol != RF_PROTOCOL_OGNTP && settings->rf_protocol != RF_PROTOCOL_MAVLINK)
        {
            settings->rf_protocol = RF_PROTOCOL_OGNTP;
            changed = true;
        }
        if (settings->tracker_send != 2)
        {
            settings->tracker_send = 2;
            changed = true;
        }
        if (settings->aircraft_type > AIRCRAFT_TYPE_STATIC)
        {
            settings->aircraft_type = AIRCRAFT_TYPE_UNKNOWN;
            changed = true;
        }
        if (!Callsign_isStoredValueValid(settings->callsign))
        {
            Callsign_setDefault(settings->callsign);
            changed = true;
        }
        const int16_t lanObjectAltitude = clampLanObjectAltitude(settings->lan_object_altitude);
        if (settings->lan_object_altitude != lanObjectAltitude)
        {
            settings->lan_object_altitude = lanObjectAltitude;
            changed = true;
        }
        const int16_t threshold = clampThresholdLevel(settings->threshold_level);
        if (settings->threshold_level != threshold)
        {
            settings->threshold_level = threshold;
            changed = true;
        }
        if (settings->udp_port == 0)
        {
            settings->udp_port = FLYRF_DEFAULT_NMEA_UDP_PORT;
            changed = true;
        }
        if (settings->lan_state_view > 1)
        {
            settings->lan_state_view = 1;
            changed = true;
        }
        if (settings->display_enabled > 1)
        {
            settings->display_enabled = 1;
            changed = true;
        }
        if (settings->callsign_view > 1)
        {
            settings->callsign_view = 0;
            changed = true;
        }
        if (settings->lan_enabled > 1)
        {
            settings->lan_enabled = 1;
            changed = true;
        }
        if (settings->wifi_mode == WIFI_CONTROL_AP)
        {
            settings->wifi_mode = WIFI_CONTROL_ON;
            changed = true;
        }
        if (settings->wifi_mode > WIFI_CONTROL_ON)
        {
            settings->wifi_mode = WIFI_CONTROL_ON;
            changed = true;
        }
        if (settings->gps_state_view > 1)
        {
            settings->gps_state_view = 1;
            changed = true;
        }
        if (settings->adsb_esp32_serial_out > 1)
        {
            settings->adsb_esp32_serial_out = 0;
            changed = true;
        }
        if (settings->display_sos > 1)
        {
            settings->display_sos = 1;
            changed = true;
        }
        if (settings->mode > FLYRF_MODE_TXRX_TEST_MAX)
        {
            settings->mode = FLYRF_MODE_NORMAL;
            changed = true;
        }
        if (settings->bluetooth > BLUETOOTH_AUTO)
        {
            settings->bluetooth = BLUETOOTH_OFF;
            changed = true;
        }
        const uint8_t targetBluetooth = (settings->nmea_out == NMEA_OUTPUT_BLUETOOTH) ? BLUETOOTH_LE : BLUETOOTH_OFF;
        if (settings->bluetooth != targetBluetooth)
        {
            settings->bluetooth = targetBluetooth;
            changed = true;
        }
        for (size_t i = 0; i < 3; ++i)
        {
            if (settings->block_addr[i] > 0xFFFFFFUL)
            {
                settings->block_addr[i] = 0U;
                changed = true;
            }
        }
        if (settings->test_mode > TEST_MODE_RESERVED2)
        {
            settings->test_mode = TEST_MODE_STATIC;
            changed = true;
        }
        const uint8_t desiredCoordMode = FlyRfMode_usesLocalCoordinates(settings->mode) ? IMPUT_COORD_MANUAL : IMPUT_COORD_GNSS;
        if (settings->input_coordinates != desiredCoordMode)
        {
            settings->input_coordinates = desiredCoordMode;
            changed = true;
        }
        if (normalizeAlarmSettings(settings))
        {
            changed = true;
        }
        if (normalizeFixed868Settings(settings))
        {
            changed = true;
        }
    }

    if (changed)
    {
        EEPROM_store();
    }
}

void EEPROM_store(void)
{
    if (settings == nullptr)
    {
        settings = &eeprom_block.field.settings;
    }

    for (size_t i = 0; i < sizeof(eeprom_t); ++i)
    {
        EEPROM.write((int)i, eeprom_block.raw[i]);
    }

    EEPROM.commit();
}

void EEPROM_clear(void)
{
    for (size_t i = 0; i < EEPROM_SIZE; ++i)
    {
        EEPROM.write((int)i, 0xFF);
    }
    EEPROM.commit();
    EEPROM_defaults();
    EEPROM_store();
}

settings_t* EEPROM_getSettings(void)
{
    return settings;
}

void EEPROM_setThresholdLevel(int16_t level, bool storeNow)
{
    if (settings == nullptr)
    {
        EEPROM_defaults();
    }

    settings->threshold_level = clampThresholdLevel(level);
    if (storeNow)
    {
        EEPROM_store();
    }
}
