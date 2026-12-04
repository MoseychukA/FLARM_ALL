/*
  WiFiRF.cpp
  Base WiFi AP and UDP support.
*/

#include "WiFiRF.h"
#include "Log.h"
#include "DeviceInfo.h"
#include "EEPROMRF.h"
#include "LANRF.h"
#include <esp_wifi.h>
#include <esp_wifi_ap_get_sta_list.h>

String host_name;

namespace
{
    static bool g_wifiReady = false;
    static IPAddress g_apIP(192, 168, 1, 1);
    static IPAddress g_udpBroadcastIP(192, 168, 1, 255);
    static WiFiUDP g_udp;
    static uint32_t g_lastWifiCheckMs = 0;
    static uint8_t g_lastStationCount = 0;

    constexpr uint8_t kApChannel = 1;
    constexpr uint8_t kApMaxClients = 4;
    constexpr uint32_t kWifiCheckIntervalMs = 3000UL;
    constexpr size_t kUdpRxBufferSize = 512U;
    const IPAddress kApLocalIP(192, 168, 1, 1);
    const IPAddress kApGateway(192, 168, 1, 1);
    const IPAddress kApSubnet(255, 255, 255, 0);

    void applyMaxWifiPower()
    {
        WiFi.setSleep(false);
        WiFi.setTxPower(WIFI_POWER_19_5dBm);
    }

    void refreshRuntimeInfo()
    {
        g_apIP = WiFi.softAPIP();
        if (g_apIP == IPAddress((uint32_t)0))
        {
            g_apIP = kApLocalIP;
        }
        g_udpBroadcastIP = IPAddress(g_apIP[0], g_apIP[1], g_apIP[2], 255);
        g_lastStationCount = WiFi.softAPgetStationNum();
    }

    bool startAP(bool fullReset)
    {
        WiFi.persistent(false);
        applyMaxWifiPower();

        if (fullReset)
        {
            g_udp.stop();
            WiFi.softAPdisconnect(true);
            WiFi.mode(WIFI_OFF);
            delay(250);
        }

        WiFi.mode(WIFI_AP);
        delay(150);
        applyMaxWifiPower();

        const bool cfgOk = WiFi.softAPConfig(kApLocalIP, kApGateway, kApSubnet);
        delay(100);
        const bool apOk = WiFi.softAP(host_name.c_str(), FLYRF_WIFI_AP_PASSWORD);
        delay(400);
        applyMaxWifiPower();

        refreshRuntimeInfo();
        g_udp.stop();
        g_udp.begin(WiFi_defaultNmeaUdpPort());

        g_wifiReady = cfgOk && apOk && g_apIP != IPAddress((uint32_t)0);
        return g_wifiReady;
    }

    void pollIncomingUdp()
    {
        if (!g_wifiReady)
        {
            return;
        }

        int packetSize = g_udp.parsePacket();
        while (packetSize > 0)
        {
            char payload[kUdpRxBufferSize];
            const int maxRead = (int)sizeof(payload) - 1;
            const int bytesToRead = (packetSize < maxRead) ? packetSize : maxRead;
            const int bytesRead = g_udp.read((uint8_t*)payload, (size_t)bytesToRead);

            int remaining = packetSize - ((bytesRead > 0) ? bytesRead : 0);
            while (remaining > 0)
            {
                (void)g_udp.read();
                --remaining;
            }

            // Не разбираем усеченную датаграмму. В полном пакете сохраняется
            // внутренний '$' перед семью HEX-цифрами числового callsign.
            if (bytesRead > 0 && packetSize <= maxRead)
            {
                payload[bytesRead] = '\0';
                LAN_parseNmeaPayload(payload);
            }

            packetSize = g_udp.parsePacket();
        }
    }
}

void WiFi_setup()
{
    host_name = String(FLYRF_WIFI_AP_SSID_PREFIX) + "-" + DeviceInfo_chipIdHex();

    if (settings != nullptr && settings->wifi_mode == WIFI_CONTROL_OFF)
    {
        WiFi_fini();
        Serial.println(F("[WIFI] Disabled by settings"));
        return;
    }

    bool ok = startAP(true);
    if (!ok)
    {
        Serial.println(F("[WIFI] AP start retry"));
        delay(500);
        ok = startAP(true);
    }

    Serial.print(F("[WIFI] SSID: "));
    Serial.println(host_name);
    Serial.print(F("[WIFI] PASS: "));
    Serial.println(FLYRF_WIFI_AP_PASSWORD);
    Serial.print(F("[WIFI] AP IP: "));
    Serial.println(g_apIP);
    Serial.print(F("[WIFI] CH: "));
    Serial.println(kApChannel);
    Serial.print(F("[WIFI] Ready: "));
    Serial.println(ok ? F("YES") : F("NO"));
}

void WiFi_loop()
{
    if (settings != nullptr && settings->wifi_mode == WIFI_CONTROL_OFF)
    {
        return;
    }

    // UDP принимается постоянно, а не один раз за интервал проверки состояния
    // точки доступа. Иначе короткие $FLYRF-пакеты могли теряться в сокете.
    pollIncomingUdp();

    const uint32_t nowMs = millis();
    if ((nowMs - g_lastWifiCheckMs) < kWifiCheckIntervalMs)
    {
        return;
    }
    g_lastWifiCheckMs = nowMs;

    const wifi_mode_t mode = WiFi.getMode();
    const IPAddress liveIp = WiFi.softAPIP();
    const bool apModeOk = mode == WIFI_AP || mode == WIFI_AP_STA;
    const bool ipOk = liveIp != IPAddress((uint32_t)0);

    if (!apModeOk || !ipOk)
    {
        g_wifiReady = false;
        return;
    }

    g_wifiReady = true;
    g_apIP = liveIp;
    g_udpBroadcastIP = IPAddress(g_apIP[0], g_apIP[1], g_apIP[2], 255);
    const uint8_t stationCount = WiFi.softAPgetStationNum();
    if (stationCount != g_lastStationCount)
    {
        g_lastStationCount = stationCount;
        WiFi.setSleep(false);
    }
}

void WiFi_fini()
{
    g_udp.stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    g_wifiReady = false;
}

void WiFi_pauseUDP(void)
{
    g_udp.stop();
}

void WiFi_resumeUDP(void)
{
    if (!g_wifiReady)
    {
        return;
    }
    g_udp.stop();
    g_udp.begin(WiFi_defaultNmeaUdpPort());
}

bool WiFi_setControlMode(uint8_t mode, bool storeNow)
{
    if (mode == WIFI_CONTROL_AP)
    {
        mode = WIFI_CONTROL_ON;
    }
    if (mode > WIFI_CONTROL_ON)
    {
        mode = WIFI_CONTROL_ON;
    }

    if (settings != nullptr)
    {
        settings->wifi_mode = mode;
        if (storeNow)
        {
            EEPROM_store();
        }
    }

    if (mode == WIFI_CONTROL_OFF)
    {
        WiFi_fini();
        return true;
    }

    return startAP(true);
}

uint8_t WiFi_controlMode(void)
{
    if (settings == nullptr)
    {
        return WIFI_CONTROL_ON;
    }
    return settings->wifi_mode;
}

const char* WiFi_controlModeName(uint8_t mode)
{
    switch (mode)
    {
        case WIFI_CONTROL_OFF: return "OFF";
        case WIFI_CONTROL_AP:  return "ON";
        case WIFI_CONTROL_ON:  return "ON";
        default:               return "ON";
    }
}

const char* WiFi_ssid(void) { return host_name.c_str(); }
const char* WiFi_password(void) { return FLYRF_WIFI_AP_PASSWORD; }
IPAddress WiFi_apIP(void) { return g_apIP; }
String WiFi_macAddressStr(void) { return WiFi.softAPmacAddress(); }
bool WiFi_ready(void) { return g_wifiReady; }
uint16_t WiFi_defaultNmeaUdpPort(void) { return (uint16_t)FLYRF_DEFAULT_NMEA_UDP_PORT; }
IPAddress WiFi_udpBroadcastIP(void) { return g_udpBroadcastIP; }

bool WiFi_transmitUDP(uint16_t port, const uint8_t* data, size_t size)
{
    if (!g_wifiReady || data == nullptr || size == 0)
    {
        return false;
    }

    const uint16_t targetPort = (port != 0U) ? port : WiFi_defaultNmeaUdpPort();

    bool sent = false;
    const wifi_mode_t mode = WiFi.getMode();
    if (mode == WIFI_AP || mode == WIFI_AP_STA)
    {
        wifi_sta_list_t stations = {};
        wifi_sta_mac_ip_list_t stationInfo = {};
        if (esp_wifi_ap_get_sta_list(&stations) == ESP_OK &&
            esp_wifi_ap_get_sta_list_with_ip(&stations, &stationInfo) == ESP_OK)
        {
            for (int i = 0; i < stationInfo.num; ++i)
            {
                const IPAddress clientIP(stationInfo.sta[i].ip.addr);
                if (clientIP == IPAddress((uint32_t)0))
                {
                    continue;
                }
                if (g_udp.beginPacket(clientIP, targetPort))
                {
                    const size_t written = g_udp.write(data, size);
                    const bool ok = g_udp.endPacket() == 1;
                    sent = sent || (ok && written == size);
                }
            }
        }
    }

    IPAddress dst = g_udpBroadcastIP;
    if (mode == WIFI_STA || mode == WIFI_AP_STA)
    {
        const IPAddress ip = WiFi.localIP();
        const IPAddress mask = WiFi.subnetMask();
        if (ip != IPAddress((uint32_t)0) && mask != IPAddress((uint32_t)0))
        {
            dst = IPAddress((uint32_t)ip | ~(uint32_t)mask);
        }
    }

    if (!g_udp.beginPacket(dst, targetPort))
    {
        return sent;
    }
    const size_t written = g_udp.write(data, size);
    const bool ok = g_udp.endPacket() == 1;
    return sent || (ok && written == size);
}
