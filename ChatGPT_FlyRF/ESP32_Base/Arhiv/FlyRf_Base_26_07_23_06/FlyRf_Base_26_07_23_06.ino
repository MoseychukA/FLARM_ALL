/*
    FlyRf Base for ESP32-S3, Arduino ESP32 core 3.3.10.

    Required Arduino IDE options:
    Board: ESP32S3 Dev Module
    USB Mode: Hardware CDC and JTAG
    USB CDC On Boot: Enabled
    Upload Mode: UART0 / Hardware CDC
    CPU Frequency: 240MHz (WiFi)
    Flash Mode: DIO 80MHz
    Flash Size: 16MB (128Mb)
    PSRAM: OPI PSRAM

    USB CDC On Boot must remain enabled because hardware UART0 is reserved
    for receive-only GNSS input on GPIO15.
*/

#include <Arduino.h>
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
