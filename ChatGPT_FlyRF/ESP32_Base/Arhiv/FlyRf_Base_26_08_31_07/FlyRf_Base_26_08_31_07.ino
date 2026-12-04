/*
    FlyRf Base for ESP32-S3, Arduino ESP32 core 3.3.10.

    Required Arduino IDE options:
    Board: ESP32S3 Dev Module
    USB Mode: Hardware CDC and JTAG
    USB CDC On Boot: Disabled
    Upload Mode: UART0 / Hardware CDC
    CPU Frequency: 240MHz (WiFi)
    Flash Mode: DIO 80MHz
    Flash Size: 16MB (128Mb)
    PSRAM: OPI PSRAM

    UART0 is restored for the system Serial. Hardware UART1 receives GNSS
    on the existing GPIO15. UART2 remains dedicated to RS485.
*/

#include <Arduino.h>

/*
 * Явный список библиотек нужен Visual Micro 2019 для корректного поиска
 * зависимостей ESP32 core 3.3.10. В частности, WiFi.h зависит от Network.h.
 * Arduino CLI также принимает этот список без специальных настроек.
 */
#include <Wire.h>
#include <SPI.h>
#include <EEPROM.h>
#include <Network.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <BLEDevice.h>
#include <FS.h>
#include <SPIFFS.h>
#include <TFT_eSPI.h>
#include <Ethernet2.h>
#include <EthernetUdp2.h>
#include <TinyGPS++.h>
#include <TimeLib.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <SoftwareSerial.h>
#include <basicmac.h>
#include <lib_crc.h>
#include <protocol.h>
#include <freqplan.h>

#include "System.h"
#include "DeviceInfo.h"

void setup()
{
    Serial.begin(115200);
    delay(200);
    DeviceInfo_setProgramVersion(DeviceInfo_programVersionFromFile(__FILE__));
    SystemSetup();
}

void loop()
{
    SystemLoop();
}
