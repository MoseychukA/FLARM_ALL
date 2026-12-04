#include "LANRF.h"
#include "NMEA.h"
#include "EEPROMRF.h"
#include "Container.h"
#include "Log.h"
#include <SPI.h>
#include <Ethernet2.h>
#include <EthernetUdp2.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define W5500_CS    19
#define W5500_SCLK  12
#define W5500_MISO  13
#define W5500_MOSI  11
#define W5500_INT   16

static EthernetUDP g_udp;
static EthernetClient g_tcpClient;
static bool g_lanReady = false;
static byte g_mac[6] = { 0x02, 0x46, 0x6C, 0x79, 0x52, 0x46 };
static IPAddress g_localIp(0,0,0,0);
static IPAddress g_fallbackIp(192,168,75,247);
static IPAddress g_fallbackGateway(192,168,75,1);
static IPAddress g_fallbackSubnet(255,255,255,0);
static IPAddress g_fallbackDns(8,8,8,8);
static portMUX_TYPE g_lanCountersMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t g_udpTxPackets = 0;
static volatile uint32_t g_udpRxPackets = 0;
static volatile uint32_t g_tcpTxPackets = 0;
static volatile uint32_t g_tcpRxPackets = 0;
static volatile uint32_t g_lastUdpActivityMs = 0;
static volatile uint32_t g_lastDhcpAttemptMs = 0;
static volatile bool g_dhcpLeaseActive = false;
static volatile bool g_lanConfigBusy = false;
static volatile bool g_linkUp = false;
static volatile uint32_t g_lastLinkCheckMs = 0;
static volatile bool g_udpSocketReady = false;
static volatile uint16_t g_udpSocketPort = 0;

static const size_t LAN_UDP_RX_BUFFER_SIZE = 512U;
static const size_t FLYRF_FIELD_COUNT = 16U;

static int hexDigitValue(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool parseUnsignedField(const char* text, unsigned long minValue,
                               unsigned long maxValue, unsigned long& value,
                               int base = 10)
{
    if (text == nullptr || *text == '\0' || *text == '+' || *text == '-') return false;

    char* end = nullptr;
    const unsigned long parsed = strtoul(text, &end, base);
    if (end == text || *end != '\0' || parsed < minValue || parsed > maxValue) return false;

    value = parsed;
    return true;
}

static bool parseSignedField(const char* text, long minValue, long maxValue, long& value)
{
    if (text == nullptr || *text == '\0') return false;

    char* end = nullptr;
    const long parsed = strtol(text, &end, 10);
    if (end == text || *end != '\0' || parsed < minValue || parsed > maxValue) return false;

    value = parsed;
    return true;
}

static bool parseCoordinateField(const char* text, double minValue,
                                 double maxValue, float& value)
{
    if (text == nullptr || *text == '\0') return false;

    char* end = nullptr;
    const double parsed = strtod(text, &end);
    if (end == text || *end != '\0' || !isfinite(parsed) ||
        parsed < minValue || parsed > maxValue)
    {
        return false;
    }

    value = (float)parsed;
    return true;
}

static bool splitFlyrfFields(char* body, char* fields[FLYRF_FIELD_COUNT])
{
    if (body == nullptr || fields == nullptr) return false;

    size_t count = 0;
    fields[count++] = body;
    for (char* p = body; *p != '\0'; ++p)
    {
        if (*p != ',') continue;
        if (count >= FLYRF_FIELD_COUNT) return false;
        *p = '\0';
        fields[count++] = p + 1;
    }
    return count == FLYRF_FIELD_COUNT;
}

static bool verifyAndRemoveNmeaChecksum(char* line)
{
    if (line == nullptr || line[0] != '$') return false;

    char* star = strrchr(line, '*');
    if (star == nullptr || star <= line + 1) return false;
    if (star[1] == '\0' || star[2] == '\0' || star[3] != '\0') return false;

    const int checksumHigh = hexDigitValue(star[1]);
    const int checksumLow = hexDigitValue(star[2]);
    if (checksumHigh < 0 || checksumLow < 0) return false;

    uint8_t calculated = 0;
    for (char* p = line + 1; p < star; ++p)
    {
        calculated ^= (uint8_t)*p;
    }

    const uint8_t received = (uint8_t)((checksumHigh << 4) | checksumLow);
    if (calculated != received) return false;

    *star = '\0';
    return true;
}

static bool parseFlyrfSentence(char* line)
{
    if (!verifyAndRemoveNmeaChecksum(line)) return false;

    char* fields[FLYRF_FIELD_COUNT] = {};
    if (!splitFlyrfFields(line + 1, fields)) return false;
    if (strcmp(fields[0], "FLYRF") != 0) return false;

    unsigned long addr = 0;
    unsigned long squawk = 0;
    long altitude = 0;
    long pressureAltitude = 0;
    long speed = 0;
    long course = 0;
    long verticalRate = 0;
    float latitude = 0.0f;
    float longitude = 0.0f;
    unsigned long aircraftType = 0;
    unsigned long originalSignalSource = 0;
    unsigned long hour = 0;
    unsigned long minute = 0;
    unsigned long delay = 0;

    if (!parseUnsignedField(fields[1], 1UL, 0xFFFFFFUL, addr, 16) ||
        !parseUnsignedField(fields[2], 0UL, 9999UL, squawk) ||
        strlen(fields[3]) > 8U ||
        !parseSignedField(fields[4], -5000L, 100000L, altitude) ||
        !parseSignedField(fields[5], -5000L, 100000L, pressureAltitude) ||
        !parseSignedField(fields[6], 0L, 10000L, speed) ||
        !parseSignedField(fields[7], -360L, 720L, course) ||
        !parseSignedField(fields[8], -100000L, 100000L, verticalRate) ||
        !parseCoordinateField(fields[9], -90.0, 90.0, latitude) ||
        !parseCoordinateField(fields[10], -180.0, 180.0, longitude) ||
        !parseUnsignedField(fields[11], AIRCRAFT_TYPE_UNKNOWN, AIRCRAFT_TYPE_STATIC, aircraftType) ||
        !parseUnsignedField(fields[12], TRAFFIC_SOURCE_UNKNOWN,
                            TRAFFIC_SOURCE_ADSB_DUMP1090, originalSignalSource) ||
        !parseUnsignedField(fields[13], 0UL, 23UL, hour) ||
        !parseUnsignedField(fields[14], 0UL, 59UL, minute) ||
        !parseUnsignedField(fields[15], 0UL, 65535UL, delay))
    {
        return false;
    }

    // Нулевая пара координат не является положением цели и в Container не заносится.
    if (latitude == 0.0f && longitude == 0.0f) return false;

    Aircraft traffic = EmptyFO;
    traffic.addr = (uint32_t)addr;
    traffic.addr_type = ADDR_TYPE_ICAO;
    traffic.protocol = (settings != nullptr) ? settings->rf_protocol : 0U;
    traffic.squawk = (int)squawk;

    // callsign имеет ровно 8 байт без завершающего NUL. Пробелы и числовой
    // префикс '#' являются частью принятого значения и поэтому не удаляются.
    memset(traffic.callsign, ' ', sizeof(traffic.callsign));
    memcpy(traffic.callsign, fields[3], strlen(fields[3]));

    traffic.altitude = (float)altitude;
    traffic.pressure_altitude = (float)pressureAltitude;
    traffic.speed = (float)speed;
    traffic.course = fmodf((float)course + 360.0f, 360.0f);
    traffic.vert_rate = (int)verticalRate;
    traffic.latitude = latitude;
    traffic.longitude = longitude;
    traffic.aircraft_type = (uint8_t)aircraftType;

    if (traffic.aircraft_type == AIRCRAFT_TYPE_STATIC)
    {
        traffic.speed = 0.0f;
        traffic.course = 0.0f;
        traffic.vert_rate = 0;
    }

    // Источник внутри Container отмечается как LAN, чтобы пакет не был
    // ретранслирован. Исходное поле проверено выше для совместимости формата.
    (void)originalSignalSource;
    traffic.signal_source = TRAFFIC_SOURCE_FLYRF_LAN;
    traffic.timestamp = (time_t)(millis() / 1000UL);
    traffic.timemsg = traffic.timestamp;
    traffic.seen = traffic.timestamp;
    traffic.hour_msg = (uint8_t)hour;
    traffic.min_msg = (uint8_t)minute;
    traffic.delay_time_msg = (uint16_t)delay;
    traffic.valid = true;

    return Traffic_Add(&traffic);
}

void LAN_parseNmeaPayload(char* payload)
{
    if (payload == nullptr) return;

    char* line = payload;
    while (*line != '\0')
    {
        while (*line == '\r' || *line == '\n') ++line;
        if (*line == '\0') break;

        char* end = strpbrk(line, "\r\n");
        if (end != nullptr) *end = '\0';
        (void)parseFlyrfSentence(line);

        if (end == nullptr) break;
        line = end + 1;
    }
}


static uint16_t configuredUdpPort()
{
    const uint16_t port = (settings != nullptr) ? settings->udp_port : 0U;
    return (port != 0U) ? port : (uint16_t)NMEA_UDP_PORT;
}

static const uint32_t LAN_DHCP_START_DELAY_MS = 15000UL;
static const uint32_t LAN_DHCP_RETRY_INTERVAL_MS = 60000UL;
static const unsigned long LAN_DHCP_TIMEOUT_MS = 1200UL;
static const unsigned long LAN_DHCP_RESPONSE_TIMEOUT_MS = 250UL;
static volatile uint32_t g_lastDhcpMaintainMs = 0;

static bool ipArrayHasAnyValue(const uint8_t ip[4])
{
    return ip && (ip[0] || ip[1] || ip[2] || ip[3]);
}

static bool isUnicastIpv4(const uint8_t ip[4])
{
    if (!ipArrayHasAnyValue(ip)) return false;
    if (ip[0] == 0 || ip[0] == 255) return false;
    if (ip[3] == 0 || ip[3] == 255) return false;
    return true;
}

static bool isValidSubnetMask(const uint8_t ip[4])
{
    if (!ipArrayHasAnyValue(ip)) return false;
    uint32_t mask = ((uint32_t)ip[0] << 24) | ((uint32_t)ip[1] << 16) | ((uint32_t)ip[2] << 8) | (uint32_t)ip[3];
    if (mask == 0 || mask == 0xFFFFFFFFUL) return false;
    bool seenZero = false;
    for (int i = 31; i >= 0; --i)
    {
        const bool bit = (mask >> i) & 1U;
        if (!bit) seenZero = true;
        else if (seenZero) return false;
    }
    return true;
}

static IPAddress ipFromSettingsChecked(const uint8_t ip[4], const IPAddress& fallback, bool subnet = false)
{
    if (subnet)
    {
        if (!isValidSubnetMask(ip)) return fallback;
    }
    else
    {
        if (!isUnicastIpv4(ip)) return fallback;
    }
    return IPAddress(ip[0], ip[1], ip[2], ip[3]);
}

static bool isValidIpAddress(const IPAddress& ip)
{
    return !((uint32_t)ip == 0UL) && ip[0] != 0 && ip[0] != 255 && ip[3] != 0 && ip[3] != 255;
}

static void refreshLocalIpFromEthernet();

static bool hasEffectiveDhcpLease()
{
    refreshLocalIpFromEthernet();
    return g_dhcpLeaseActive && g_linkUp && isValidIpAddress(g_localIp) && (g_localIp != g_fallbackIp);
}

static void buildMacFromChipId()
{
    const uint64_t chipid = ESP.getEfuseMac();
    g_mac[0] = 0x02;
    g_mac[1] = (uint8_t)(chipid >> 40);
    g_mac[2] = (uint8_t)(chipid >> 32);
    g_mac[3] = (uint8_t)(chipid >> 24);
    g_mac[4] = (uint8_t)(chipid >> 16);
    g_mac[5] = (uint8_t)(chipid >> 8);
}

static uint8_t w5500ReadCommonReg(uint16_t addr)
{
    SPI.beginTransaction(SPISettings(14000000, MSBFIRST, SPI_MODE0));
    digitalWrite(W5500_CS, LOW);
    SPI.transfer((uint8_t)(addr >> 8));
    SPI.transfer((uint8_t)(addr & 0xFF));
    SPI.transfer((uint8_t)0x00);
    uint8_t value = SPI.transfer((uint8_t)0x00);
    digitalWrite(W5500_CS, HIGH);
    SPI.endTransaction();
    return value;
}

static bool readW5500LinkState()
{
    const uint8_t phycfgr = w5500ReadCommonReg(0x002E);
    return (phycfgr & 0x01) != 0;
}

static IPAddress currentSubnetMask()
{
    const IPAddress liveMask = Ethernet.subnetMask();
    const uint8_t maskBytes[4] = { liveMask[0], liveMask[1], liveMask[2], liveMask[3] };
    if (isValidSubnetMask(maskBytes))
    {
        return liveMask;
    }
    return g_fallbackSubnet;
}

static void refreshLocalIpFromEthernet()
{
    const IPAddress liveIp = Ethernet.localIP();
    if (isValidIpAddress(liveIp))
    {
        g_localIp = liveIp;
    }
}

static void restartLanSockets();

static void handleLinkStateChange(bool linkNow)
{
    if (linkNow == g_linkUp)
    {
        return;
    }

    g_linkUp = linkNow;
    if (!g_linkUp)
    {
        g_dhcpLeaseActive = false;
        g_lanConfigBusy = false;
        g_localIp = IPAddress(0,0,0,0);
        g_udp.stop();
        if (g_tcpClient)
        {
            g_tcpClient.stop();
        }
        g_udpSocketReady = false;
        g_udpSocketPort = 0;
        return;
    }

    g_lastDhcpAttemptMs = 0;
    restartLanSockets();
}

static void loadFallbackNetworkFromSettings()
{
    const IPAddress defaultIp(192,168,75,247);
    const IPAddress defaultGateway(192,168,75,1);
    const IPAddress defaultSubnet(255,255,255,0);
    const IPAddress defaultDns(8,8,8,8);

    if (settings == nullptr)
    {
        g_fallbackIp = defaultIp;
        g_fallbackGateway = defaultGateway;
        g_fallbackSubnet = defaultSubnet;
        g_fallbackDns = defaultDns;
        return;
    }

    g_fallbackIp      = ipFromSettingsChecked(settings->g_localIP, defaultIp, false);
    g_fallbackGateway = ipFromSettingsChecked(settings->g_gatewayIP, defaultGateway, false);
    g_fallbackSubnet  = ipFromSettingsChecked(settings->g_subnetMask, defaultSubnet, true);
    g_fallbackDns     = ipFromSettingsChecked(settings->g_dns_server, defaultDns, false);
}

static void applyStaticLanConfig()
{
    g_lanConfigBusy = true;
    Ethernet.begin(g_mac, g_fallbackIp, g_fallbackDns, g_fallbackGateway, g_fallbackSubnet);
    delay(20);
    refreshLocalIpFromEthernet();
    if (!isValidIpAddress(g_localIp))
    {
        g_localIp = g_fallbackIp;
    }
    g_dhcpLeaseActive = false;
    g_lanConfigBusy = false;
    g_lastDhcpMaintainMs = 0;
}

static void tryDhcpLease()
{
    if (!g_lanReady || g_lanConfigBusy || !g_linkUp) return;

    g_lanConfigBusy = true;
    g_lastDhcpAttemptMs = millis();
    g_dhcpLeaseActive = false;

    restartLanSockets();
    yield();
    g_localIp = IPAddress(0,0,0,0);

    const int dhcpResult = Ethernet.begin(g_mac);
    delay(10);
    yield();

    refreshLocalIpFromEthernet();
    const bool dhcpOk = (dhcpResult == 1) && isValidIpAddress(g_localIp);
    if (dhcpOk)
    {
        const IPAddress liveMask = Ethernet.subnetMask();
        const uint8_t maskBytes[4] = { liveMask[0], liveMask[1], liveMask[2], liveMask[3] };
        if (isValidSubnetMask(maskBytes))
        {
            g_fallbackSubnet = liveMask;
        }
        g_dhcpLeaseActive = true;
    }
    else
    {
        applyStaticLanConfig();
    }

    restartLanSockets();
    g_lanConfigBusy = false;
}

static void restartLanSockets()
{
    g_udp.stop();
    if (g_tcpClient)
    {
        g_tcpClient.stop();
    }
    const uint16_t udpPort = configuredUdpPort();
    g_udpSocketReady = (g_udp.begin(udpPort) == 1);
    g_udpSocketPort = g_udpSocketReady ? udpPort : 0U;
}

void LAN_setup()
{
    buildMacFromChipId();
    loadFallbackNetworkFromSettings();

    pinMode(W5500_INT, INPUT);
    SPI.begin(W5500_SCLK, W5500_MISO, W5500_MOSI, W5500_CS);
    pinMode(W5500_CS, OUTPUT);
    digitalWrite(W5500_CS, HIGH);

    Ethernet.init(W5500_CS);

    g_lanReady = false;
    g_udpSocketReady = false;
    g_udpSocketPort = 0;
    g_localIp = IPAddress(0,0,0,0);
    g_linkUp = readW5500LinkState();
    g_lastLinkCheckMs = millis();
    g_lastDhcpAttemptMs = 0;
    g_lastDhcpMaintainMs = 0;
    g_dhcpLeaseActive = false;
    g_lanConfigBusy = false;

    portENTER_CRITICAL(&g_lanCountersMux);
    g_udpTxPackets = 0;
    g_udpRxPackets = 0;
    g_tcpTxPackets = 0;
    g_tcpRxPackets = 0;
    g_lastUdpActivityMs = 0;
    portEXIT_CRITICAL(&g_lanCountersMux);

    applyStaticLanConfig();

    // Не открываем UDP-сокет вслепую на этапе setup, пока линк не подтвержден.
    // Это уменьшает нагрузку во время старта и исключает повторные открытия порта
    // на нестабильном питании/линке. Сокет будет открыт позже из LAN_loop().
    if (g_linkUp)
    {
        restartLanSockets();
    }
    else
    {
        g_udpSocketReady = false;
        g_udpSocketPort = 0U;
    }

    g_lanReady = true;
}

void LAN_loop()
{
    if (!g_lanReady) return;

    const uint32_t nowMs = millis();
    if ((uint32_t)(nowMs - g_lastLinkCheckMs) >= 1000UL)
    {
        g_lastLinkCheckMs = nowMs;
        handleLinkStateChange(readW5500LinkState());
        refreshLocalIpFromEthernet();
        const uint16_t udpPortNow = configuredUdpPort();
        if (g_linkUp && (!g_udpSocketReady || g_udpSocketPort != udpPortNow))
        {
            restartLanSockets();
        }
    }

    if (g_linkUp && !g_lanConfigBusy)
    {
        if (g_dhcpLeaseActive)
        {
            if ((uint32_t)(nowMs - g_lastDhcpMaintainMs) >= 5000UL)
            {
                g_lastDhcpMaintainMs = nowMs;
                (void)Ethernet.maintain();
                refreshLocalIpFromEthernet();
            }
        }
        else if ((g_lastDhcpAttemptMs == 0 && nowMs >= LAN_DHCP_START_DELAY_MS) || ((uint32_t)(nowMs - g_lastDhcpAttemptMs) >= LAN_DHCP_RETRY_INTERVAL_MS))
        {
            tryDhcpLease();
            refreshLocalIpFromEthernet();
        }
    }

    if (g_lanConfigBusy) return;

    int udpPacketSize = g_udp.parsePacket();
    if (udpPacketSize > 0)
    {
        char payload[LAN_UDP_RX_BUFFER_SIZE];
        const int maxRead = (int)sizeof(payload) - 1;
        const int bytesToRead = (udpPacketSize < maxRead) ? udpPacketSize : maxRead;
        const int bytesRead = g_udp.read((uint8_t*)payload, (size_t)bytesToRead);

        int remaining = udpPacketSize - ((bytesRead > 0) ? bytesRead : 0);
        while (remaining > 0)
        {
            (void)g_udp.read();
            --remaining;
        }

        portENTER_CRITICAL(&g_lanCountersMux);
        ++g_udpRxPackets;
        g_lastUdpActivityMs = millis();
        portEXIT_CRITICAL(&g_lanCountersMux);

        // Переполненный пакет намеренно не разбирается: усеченная строка не
        // должна пройти проверку даже при случайном совпадении контрольной суммы.
        if (bytesRead > 0 && udpPacketSize <= maxRead)
        {
            payload[bytesRead] = '\0';
            LAN_parseNmeaPayload(payload);
        }
    }
}

void LAN_fini()
{
    g_udp.stop();
    if (g_tcpClient) g_tcpClient.stop();
    g_lanReady = false;
    g_udpSocketReady = false;
    g_udpSocketPort = 0;
    g_localIp = IPAddress(0,0,0,0);
    g_linkUp = false;
}

static IPAddress currentBroadcastIp()
{
    const IPAddress ip = g_localIp;
    const IPAddress mask = currentSubnetMask();
    const uint8_t maskBytes[4] = { mask[0], mask[1], mask[2], mask[3] };
    if (isValidIpAddress(ip) && isValidSubnetMask(maskBytes))
    {
        return IPAddress((uint8_t)(ip[0] | (uint8_t)~mask[0]),
                         (uint8_t)(ip[1] | (uint8_t)~mask[1]),
                         (uint8_t)(ip[2] | (uint8_t)~mask[2]),
                         (uint8_t)(ip[3] | (uint8_t)~mask[3]));
    }
    return IPAddress(255,255,255,255);
}

void LAN_sendUDP(const uint8_t* data, size_t len)
{
    if (!g_lanReady || !g_udpSocketReady || !data || !len) return;

    const IPAddress dst = currentBroadcastIp();

    bool sent = false;
    const uint16_t udpPort = configuredUdpPort();

    if (g_udp.beginPacket(dst, udpPort) == 1)
    {
        if (g_udp.write(data, len) == len)
        {
            sent = (g_udp.endPacket() == 1);
        }
        else
        {
            (void)g_udp.endPacket();
        }
    }

    if (!sent && dst != IPAddress(255,255,255,255))
    {
        if (g_udp.beginPacket(IPAddress(255,255,255,255), udpPort) == 1)
        {
            if (g_udp.write(data, len) == len)
            {
                sent = (g_udp.endPacket() == 1);
            }
            else
            {
                (void)g_udp.endPacket();
            }
        }
    }

    if (sent)
    {
        portENTER_CRITICAL(&g_lanCountersMux);
        ++g_udpTxPackets;
        g_lastUdpActivityMs = millis();
        portEXIT_CRITICAL(&g_lanCountersMux);
    }
    else
    {
        restartLanSockets();
    }
}

bool LAN_ready() { return g_lanReady; }
IPAddress LAN_localIP()
{
    refreshLocalIpFromEthernet();
    return g_localIp;
}
String LAN_localIPStr()
{
    refreshLocalIpFromEthernet();
    return g_localIp.toString();
}
String LAN_macAddressStr()
{
    char buf[18];
    snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X", g_mac[0], g_mac[1], g_mac[2], g_mac[3], g_mac[4], g_mac[5]);
    return String(buf);
}
String LAN_tcpAddressStr()
{
    return LAN_localIPStr();
}

void LAN_getPacketCounters(uint32_t& txPackets, uint32_t& rxPackets, uint32_t& udpTxPackets, uint32_t& udpRxPackets, uint32_t& tcpTxPackets, uint32_t& tcpRxPackets)
{
    portENTER_CRITICAL(&g_lanCountersMux);
    udpTxPackets = g_udpTxPackets;
    udpRxPackets = g_udpRxPackets;
    tcpTxPackets = g_tcpTxPackets;
    tcpRxPackets = g_tcpRxPackets;
    portEXIT_CRITICAL(&g_lanCountersMux);

    txPackets = udpTxPackets + tcpTxPackets;
    rxPackets = udpRxPackets + tcpRxPackets;
}

bool LAN_udpWorking()
{
    if (!g_lanReady) return false;

    const bool udpEnabled = (settings != nullptr) && (settings->nmea_out == NMEA_OUTPUT_UDP);
    if (!udpEnabled) return false;

    refreshLocalIpFromEthernet();
    return g_linkUp && g_udpSocketReady && isValidIpAddress(g_localIp);
}

String LAN_udpStatusStr()
{
    return LAN_udpWorking() ? F("UDP Ok") : F("UDP No");
}

bool LAN_linkUp()
{
    return g_lanReady && g_linkUp;
}

String LAN_linkStatusStr()
{
    if (!g_lanReady) return F("LAN Off");
    return LAN_linkUp() ? F("LAN On") : F("LAN Off");
}

bool LAN_dhcpLeaseActive()
{
    return hasEffectiveDhcpLease();
}


String LAN_addressModeStr()
{
    if (!g_lanReady) return F("Off");
    if (hasEffectiveDhcpLease()) return F("DHCP");
    if (g_linkUp)
    {
        const uint32_t nowMs = millis();
        if ((g_lastDhcpAttemptMs == 0 && nowMs < LAN_DHCP_START_DELAY_MS) ||
            (g_lastDhcpAttemptMs != 0 && (uint32_t)(nowMs - g_lastDhcpAttemptMs) < LAN_DHCP_RETRY_INTERVAL_MS))
        {
            return F("DHCP...");
        }
    }
    return F("Static");
}
