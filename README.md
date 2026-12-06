# ESP32 DHT11 with MQTT, PCD8544 Display, and FreeRTOS

This project implements a DHT11 sensor (for temperature and humidity), an MQTT client for remote data publishing, a PCD8544 LCD display for showing real-time data, and FreeRTOS for multitasking. The project runs on an ESP32 (or ESP8266) and leverages a runtime configuration portal for WiFi and MQTT credentials.

## Features

- **WiFi Connectivity & NTP Sync**  
  Automatically connects to WiFi and synchronizes time via an NTP server. Reconnects use exponential delays capped at 60 seconds. After 3 consecutive WiFi failures or 10 consecutive MQTT failures, the device restarts into the configuration portal; successful connections reset the relevant failure counter.

- **MQTT Communication**  
  Publishes sensor data (temperature, humidity, heat index) to a remote broker and subscribes to control topics for on-board devices (e.g., LED). Configuration changes are saved persistently in SPIFFS.

- **DHT11 Sensor Monitoring**  
  Reads and processes sensor data with dedicated FreeRTOS tasks. Queues pass independent copies to MQTT and display tasks; an event group signals display and NTP state changes. Non-finite or out-of-range DHT11 samples are discarded before reaching either consumer.

- **Display Options**  
  - **PCD8544 LCD Display:** Provides an 84x48 pixel monochrome display for detailed status information.  
  - **16x2 LCD (LiquidCrystal):** An alternative for alphanumeric output with appropriate wiring adjustments.

- **FreeRTOS-Driven Tasks**  
  Manages simultaneous tasks for WiFi handling, MQTT communication and publishing, sensor reading, and display updates.

- **Runtime Configuration and OTA**  
  A protected device web dashboard provides live sensor values, the NTP-synchronized UTC+3 device time, WiFi/MQTT status, nearby Wi-Fi scanning and selection, settings, and firmware upload. Settings are stored in SPIFFS for later boots.

## Hardware Requirements

- **ESP32 Microcontroller** (e.g., ESP32 Dev Board)
- **DHT11 Sensor** for temperature and humidity measurements
- **Display Module Options:**
  - **PCD8544 LCD Display:**  
    - SCLK (GPIO18)  
    - DIN (GPIO23)  
    - DC (GPIO5)  
    - CS (GPIO17)  
    - RST (GPIO16)
  - **16x2 LCD (LiquidCrystal):** Requires appropriate wiring and library inclusion.
- **Onboard LED:** Provides visual status feedback via MQTT commands.
- **Optional RTC:** DS1302 for enhanced real-time clock support alongside NTP.

## Dependencies

- [Espressif Arduino core for ESP32](https://github.com/espressif/arduino-esp32): WiFi, FreeRTOS, SPIFFS, cJSON, WebServer, DNSServer, and Update are included with the core.
- [ArduinoMqttClient](https://github.com/arduino-libraries/ArduinoMqttClient) for MQTT.
- [Adafruit DHT Sensor Library](https://github.com/adafruit/DHT-sensor-library) for DHT11/DHT22 (requires [Adafruit Unified Sensor](https://github.com/adafruit/Adafruit_Sensor)).
- [Adafruit PCD8544](https://github.com/adafruit/Adafruit-PCD8544-Nokia-5110-LCD-library) and [Adafruit GFX](https://github.com/adafruit/Adafruit-GFX-Library) for the Nokia 5110 display option.
- [LiquidCrystal](https://github.com/arduino-libraries/LiquidCrystal) for the 16x2 LCD option.

## Software Configuration

### Wokwi Simulation

The repository includes `diagram.json` and `libraries.txt` for a Wokwi ESP32 DevKit simulation with the current 16x2 LCD pin mapping. Wokwi provides a DHT22 simulator rather than a DHT11, so define `WOKWI_SIMULATION` in the sketch before building there; leave it undefined for the physical DHT11. To use the online editor, create a new ESP32 project at [Wokwi](https://wokwi.com/projects/new/esp32), and add `esp32-dht11-mqtt.ino`, `default_config.h`, `diagram.json`, and `libraries.txt` from this repository. The sensor and display can be exercised; live MQTT and OTA behavior depend on network access and are not fully represented by this circuit.

### WiFi and MQTT Settings

The sketch loads WiFi and MQTT settings from SPIFFS at `/config.json`. The dashboard populates its form from the device's current settings. If no WiFi SSID is configured, the ESP32 starts the setup AP immediately; repeated WiFi failures also enter setup mode. Connect to the `ESP_<device-id>` setup network; its password is printed to Serial Monitor. When no dashboard password is configured, the setup AP's WPA password protects the setup page. Set `WEB_ADMIN_PASSWORD` in local `myconfig.h` to enable dashboard login after the device joins WiFi. The page provides WiFi scanning and selection, MQTT settings with an enable/disable toggle, live monitoring, and firmware upload. Disable MQTT to test WiFi, the sensor, display, and web monitor without an MQTT broker; WiFi is still required to open the dashboard. Settings are saved on the device and loaded on later boots. After joining the configured WiFi, open the dashboard address printed to Serial Monitor. Reconnect delays grow from 1 to 2, 4, 8, 16, 32, then 60 seconds and remain capped at 60 seconds. Thresholds are configurable with `WIFI_FAIL_THRESHOLD` and `MQTT_FAIL_THRESHOLD`.

The repository includes an ignored local file, `myconfig.h`, with placeholders. Replace those values with your WiFi and MQTT settings and set a unique `WEB_ADMIN_PASSWORD` of at least 12 characters. The dashboard uses HTTP Basic Authentication with `WEB_ADMIN_USER` and `WEB_ADMIN_PASSWORD`; the server remains disabled until a non-placeholder password is set. The sketch detects this file and uses its values as initial settings. Keep real credentials only in `myconfig.h`, never in tracked `default_config.h`.

SPIFFS stores `config.json` as ordinary device data, not encrypted secrets storage. Use a trusted network and restrict physical access to the device. In Arduino IDE, set **Tools > Core Debug Level > None** before using the settings form or sharing serial logs: verbose ESP32 WebServer logs can print submitted form fields, including credentials. Never share verbose logs or commit exported configuration files.
### NTP and Time Settings

Configure the NTP server and time offsets used for system time:

```cpp
#define NTP_SERVER "pool.ntp.org"  // NTP server address
#define UTC_OFFSET 0               // Time zone offset in seconds (adjust as necessary)
#define UTC_OFFSET_DST 0           // Daylight savings offset, if applicable
```

The PCD8544 display keeps the previous GMT+3 display adjustment in `DISPLAY_TIME_OFFSET_SECONDS`. Change it if the displayed time should use another additional offset.

## Setup Instructions

1. **Install Dependencies**  
   Using the Arduino IDE or PlatformIO, install the following libraries:
   - [Adafruit PCD8544](https://github.com/adafruit/Adafruit-PCD8544-Nokia-5110-LCD-library) and [Adafruit GFX](https://github.com/adafruit/Adafruit-GFX-Library) (Nokia 5110 option)
   - [ArduinoMqttClient](https://github.com/arduino-libraries/ArduinoMqttClient)
   - [DHT Sensor Library](https://github.com/adafruit/DHT-sensor-library) and its Adafruit Unified Sensor dependency
   - [LiquidCrystal](https://github.com/arduino-libraries/LiquidCrystal) (16x2 LCD option)

2. **Configure the Code**  
   Set `WEB_ADMIN_PASSWORD` in the ignored `myconfig.h`, compile, and upload over USB the first time. Change hardware pin assignments in the sketch only when your wiring differs from the documented defaults. Choose a partition layout under **Tools > Partition Scheme** that matches the board's flash size. The `ESP32 Dev Module` menu in ESP32 core 3.3.12 includes:

   | Partition scheme | OTA | Filesystem | Notes |
   | --- | --- | --- | --- |
   | Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS) | Yes | SPIFFS | OTA works, but the 1.2MB app slot is too small for the current build. |
   | Default 4MB with ffat (1.2MB APP/1.5MB FATFS) | Yes | FATFS | Same app-size limit; this project uses SPIFFS. |
   | 8M with spiffs (3MB APP/1.5MB SPIFFS) | Yes | SPIFFS | For boards with 8MB flash. |
   | Minimal (1.3MB APP/700KB SPIFFS) | No | SPIFFS | Single app slot; not suitable for OTA. |
   | No FS 4MB (2MB APP x2) | Yes | None | OTA available, but no filesystem for `/config.json`. |
   | No OTA (2MB APP/2MB SPIFFS) / No OTA (1MB APP/3MB SPIFFS) | No | SPIFFS | No wireless firmware updates. |
   | No OTA (2MB APP/2MB FATFS) / No OTA (1MB APP/3MB FATFS) | No | FATFS | No OTA; FATFS instead of SPIFFS. |
   | Huge APP (3MB No OTA/1MB SPIFFS) | No | SPIFFS | Larger single app slot; no OTA. |
   | Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS) | Yes | SPIFFS | Recommended for this build on a 4MB board; includes two OTA app slots and space for `/config.json`. |
   | 16M Flash (2MB APP/12.5MB FATFS) / (3MB APP/9.9MB FATFS) | Yes | FATFS | For boards with 16MB flash; not this project's SPIFFS layout. |
   | RainMaker 4MB / RainMaker 8MB | Yes | None | RainMaker-specific layout; not recommended here. |
   | RainMaker 4MB No OTA | No | None | RainMaker-specific; no OTA or filesystem. |
   | Storage APP (2MB APP/1MB NVS/1MB SPIFFS) | No | SPIFFS | No OTA; reserves extra NVS storage. |
   | Zigbee ZCZR 4MB / 8MB with spiffs | Yes | SPIFFS | Zigbee-specific layout; use only if the project needs Zigbee partitions. |

   The default 4MB SPIFFS layout also supports OTA; its application slot is too small for this sketch's current firmware image. The current build fits the 1.9MB OTA slot. Re-upload over USB after changing the partition scheme, then use OTA for later updates.

3. **Upload to the ESP32**  
   In your Arduino IDE (or PlatformIO), select the ESP32 board, compile, and upload the sketch.

4. **Monitor Execution**  
   Open the Serial Monitor to view connection statuses, sensor data, and debug messages.

5. **Runtime Configuration**  
   When the device reaches CONFIG_MODE after repeated connection failures, join its password-protected `ESP_<device-id>` access point. Sign in with the dashboard credentials from `myconfig.h`, then save network settings or upload a firmware `.bin` file. Keep the device powered during OTA and do not disconnect it until it restarts.

## Task Breakdown

- **WiFi Task:**  
  Manages the WiFi connection, monitors status, and initiates NTP synchronization.

- **MQTT Task:**  
  Maintains the MQTT connection, polls for incoming messages, and publishes the newest queued sensor sample.

- **Sensor Task:**  
  Reads and validates data from the DHT11 sensor.

- **Display Task:**  
  Updates the selected display with sensor values, connection statuses, and the current time.

## Future Improvements

- **Sensor Upgrade:**  
  Consider switching from the DHT11 to the DHT22 for improved accuracy.

- **Enhanced UI:**  
  Expand the display interface to show more detailed or graphical information.

- **Robust Error Handling:**  
  Introduce advanced recovery procedures for persistent WiFi or MQTT failures.

## License

This project is licensed under the MIT License. See the LICENSE file for details.
