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

- **Runtime Configuration**  
  A user-friendly configuration mode (CONFIG_MODE) launches a WiFiManager portal for updating WiFi and MQTT settings. New settings are stored in SPIFFS for use on subsequent boots.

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

- ESP32/ESP8266 WiFi Library
- [ArduinoMqttClient](https://github.com/arduino-libraries/ArduinoMqttClient) (MQTT)
- DHT Sensor Library
- Adafruit PCD8544 and Adafruit GFX
- FreeRTOS
- WiFiManager (for runtime configuration)
- ArduinoJson (for JSON-based configuration file management)

## Software Configuration

### WiFi and MQTT Settings

The sketch loads WiFi and MQTT settings from SPIFFS at `/config.json`. After 3 consecutive WiFi reconnect failures or 10 consecutive MQTT reconnect failures, the device restarts in configuration mode. Connect to the `ESP_<device-id>` setup network to enter or update settings in the WiFiManager portal. The WiFiManager portal accepts the WiFi network and MQTT server, client ID, username, password, and topics. Settings are saved on the device and loaded on later boots. Reconnect delays grow from 1 to 2, 4, 8, 16, 32, then 60 seconds and remain capped at 60 seconds. Thresholds are configurable with `WIFI_FAIL_THRESHOLD` and `MQTT_FAIL_THRESHOLD`.

The repository includes an ignored local file, `myconfig.h`, with placeholders. Replace those values with your WiFi and MQTT settings; the sketch detects this file and uses its values as initial settings. Keep real credentials only in `myconfig.h`, never in tracked `default_config.h`. If `myconfig.h` is absent, use the WiFiManager portal to configure the device.

SPIFFS stores `config.json` as ordinary device data, not encrypted secrets storage. Use a trusted network and restrict physical access to the device. Never print passwords or commit exported configuration files.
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
   - Adafruit PCD8544 and Adafruit GFX
   - ArduinoMqttClient
   - DHT Sensor Library
   - WiFiManager
   - ArduinoJson

2. **Configure the Code**  
   Configure WiFi and MQTT settings through the WiFiManager portal as described above. Change hardware pin assignments in the sketch only when your wiring differs from the documented defaults.

3. **Upload to the ESP32**  
   In your Arduino IDE (or PlatformIO), select the ESP32 board, compile, and upload the sketch.

4. **Monitor Execution**  
   Open the Serial Monitor to view connection statuses, sensor data, and debug messages.

5. **Runtime Configuration**  
   When the device boots into CONFIG_MODE (after multiple connection failures), follow the on-screen instructions on the WiFiManager portal to update WiFi and MQTT settings. The new configuration will be saved to SPIFFS for future boots.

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
