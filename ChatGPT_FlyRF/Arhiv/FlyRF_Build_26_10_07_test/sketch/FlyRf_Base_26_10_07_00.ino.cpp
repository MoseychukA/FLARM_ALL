#line 1 "D:\\1 GIT FLARM_ALL\\ChatGPT_FlyRF\\ESP32_Base\\FlyRf_Base_26_10_07_00\\FlyRf_Base_26_10_07_00.ino"
#line 1 "D:\\1 GIT FLARM_ALL\\ChatGPT_FlyRF\\ESP32_Base\\FlyRf_Base_26_10_07_00\\FlyRf_Base_26_10_07_00.ino"
/*
    FlyRf_Base_26_10_07_00 for ESP32-S3, Arduino ESP32 core 3.3.10.

    Required Arduino IDE options:
    Board: ESP32S3 Dev Module
    USB Mode: Hardware CDC and JTAG
    USB CDC On Boot: Disabled
    Upload Mode: UART0 / Hardware CDC
    CPU Frequency: 240MHz (WiFi)
    Flash Mode: DIO 80MHz
    Flash Size: 16MB (128Mb)
    PSRAM: OPI PSRAM (mandatory; QSPI PSRAM leaves the TFT buffers unavailable)

    UART0 is restored for the system Serial. Hardware UART1 receives GNSS
    on the existing GPIO15. UART2 remains dedicated to RS485.
*/

#include <Arduino.h>
#include "System.h"
#include "DeviceInfo.h"

#line 22 "D:\\1 GIT FLARM_ALL\\ChatGPT_FlyRF\\ESP32_Base\\FlyRf_Base_26_10_07_00\\FlyRf_Base_26_10_07_00.ino"
void setup();
#line 30 "D:\\1 GIT FLARM_ALL\\ChatGPT_FlyRF\\ESP32_Base\\FlyRf_Base_26_10_07_00\\FlyRf_Base_26_10_07_00.ino"
void loop();
#line 22 "D:\\1 GIT FLARM_ALL\\ChatGPT_FlyRF\\ESP32_Base\\FlyRf_Base_26_10_07_00\\FlyRf_Base_26_10_07_00.ino"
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

