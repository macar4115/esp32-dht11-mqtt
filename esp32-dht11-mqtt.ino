/**
 * @file esp32-dht11-mqtt.ino
 * @brief ESP32 application reading DHT11 data, publishing via MQTT, and displaying info.
 *
 * Version: 1.2
 * Updated: 20/04/2025
 *
 * Reads data from a DHT sensor, publishes the data over MQTT,
 * and displays sensor readings on a selected display.
 *
 * Hardware: ESP32, DHT11, Nokia 5110 LCD/PCD8544, optional DS1302 RTC.
 * Dependencies: WiFi, ArduinoMqttClient, cJSON, DHT, Adafruit_GFX, Adafruit_PCD8544, FreeRTOS.
 */

/** ---------------------- Includes ---------------------- */

/** Standard Arduino core library */
#include <Arduino.h>
#include <freertos/event_groups.h>

#ifdef ESP8266
#include <ESP8266WiFi.h>
#else
#include <WiFi.h>
#endif

/** Network libraries */
#include <WiFiUdp.h>
#include <ArduinoMqttClient.h>

/** Sensor and time libraries */
#include "DHT.h"
#include <time.h>

/** File system and string support */
#include "SPIFFS.h"
#include "WString.h"

/** Load private local credentials when present; this header is ignored by Git. */
#if __has_include("myconfig.h")
#include "myconfig.h"
#define USE_DEFAULT_CONFIG
#endif
#include "default_config.h"

/** WiFi & MQTT setup helper libraries */
#include <WiFiManager.h> /**< https://github.com/tzapu/WiFiManager */
#include <cJSON.h>

/** Display libraries based on configuration */
#if SCREEN_SELECTION == SCREEN_SELECTION_LCD
#include <LiquidCrystal.h>
#elif SCREEN_SELECTION == SCREEN_SELECTION_PCD8544
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_PCD8544.h>
#endif

/** ---------------------- Screen Selection ---------------------- */
#define SCREEN_SELECTION_LCD 1
#define SCREEN_SELECTION_PCD8544 2

#ifndef SCREEN_SELECTION
#define SCREEN_SELECTION SCREEN_SELECTION_LCD
#endif

/** Pin configuration for onboard LED and DHT sensor */
#define LED_BUILTIN 2
#define DHTPIN 12 /**< GPIO pin for DHT sensor */
#define DHTTYPE DHT11 /**< DHT sensor type */

#ifndef WIFI_FAIL_THRESHOLD
#define WIFI_FAIL_THRESHOLD 3
#endif

#ifndef MQTT_FAIL_THRESHOLD
#define MQTT_FAIL_THRESHOLD 10
#endif

#define RECONNECT_BASE_DELAY_MS 1000UL
#define RECONNECT_MAX_DELAY_MS 60000UL

/** NTP Time configuration */
#define NTP_SERVER "pool.ntp.org"
#define UTC_OFFSET 0 /**< UTC offset; adjust if needed */
#define UTC_OFFSET_DST 0 /**< DST offset; 0 if not applicable */
#define DISPLAY_TIME_OFFSET_SECONDS (3 * 3600) /**< Extra display offset retained from the previous time wrapper */

/** Interval for reading sensor data (20 seconds) */
#define POST_INTERVAL 20000

/** DS1302 RTC pins (if using RTC) */
#define PIN_ENA 26 /**< Enable pin for RTC */
#define PIN_CLK 14 /**< Clock pin for RTC */
#define PIN_DAT 27 /**< Data pin for RTC */

#if SCREEN_SELECTION == SCREEN_SELECTION_LCD
/** ---------------------- LCD Pin Configuration ---------------------- */

#define LCD_RS_PIN 4 /**< LCD RS pin */
#define LCD_EN_PIN 16 /**< LCD Enable pin */
#define LCD_D4_PIN 18 /**< LCD Data pin 4 */
#define LCD_D5_PIN 19 /**< LCD Data pin 5 */
#define LCD_D6_PIN 5 /**< LCD Data pin 6 */
#define LCD_D7_PIN 17 /**< LCD Data pin 7 */
#elif SCREEN_SELECTION == SCREEN_SELECTION_PCD8544
/** ---------------------- PCD8544 Display Pin Configuration ---------------------- */
#define SCLK_PIN 18 /**< SCLK */
#define DIN_PIN 23 /**< DIN */
#define DC_PIN 5 /**< DC */
#define CS_PIN 17 /**< CS */
#define RST_PIN 16 /**< RST */
#endif

/** ---------------------- Enumerations ---------------------- */
enum DeviceMode {
  NORMAL_MODE,
  CONFIG_MODE,
  SLEEP_MODE
};

/** ---------------------- Global Configuration ---------------------- */
/** (Constants and configuration defined above apply globally) */

/** ---------------------- Global Variables ---------------------- */

/** Current device mode */
DeviceMode deviceMode;

/** WiFi & MQTT configuration strings */
String WifiSSID = "";
String WifiPass = "";
String MqttServer = "";
String MqttClientID = "";
String MqttUser = "";
String MqttPass = "";
String PublishTopic = "";
String SubscribeTopic = "";
int MqttPort = 1883; /**< MQTT broker port (default 1883) */

/** Flags */
EventGroupHandle_t displayEventGroup = NULL;
const EventBits_t DISPLAY_UPDATE_BIT = (1 << 0);
const EventBits_t TIME_READY_BIT = (1 << 1);

/** Queue handles for inter-task communication */
QueueHandle_t sensorQueue; /**< Buffered samples for MQTT publishing */
QueueHandle_t displayQueue; /**< Latest sample for display (length one) */

/** ---------------------- Global Objects ---------------------- */

/** Display objects based on screen selection */
#if SCREEN_SELECTION == SCREEN_SELECTION_LCD
LiquidCrystal lcd(LCD_RS_PIN, LCD_EN_PIN, LCD_D4_PIN, LCD_D5_PIN, LCD_D6_PIN, LCD_D7_PIN);
#elif SCREEN_SELECTION == SCREEN_SELECTION_PCD8544
SPIClass displaySPI(VSPI); /**< SPI interface for the display */
Adafruit_PCD8544 display(DC_PIN, CS_PIN, RST_PIN, &displaySPI); /**< PCD8544 Display object */
#endif

/** Sensor instance */
DHT dht(DHTPIN, DHTTYPE); /**< DHT sensor */

/** WiFi & MQTT instances */
WiFiManager wifiMqttManager; /**< WiFi & MQTT configuration manager */
WiFiClient espClient; /**< WiFi client instance */
MqttClient client(espClient); /**< MQTT client using the WiFi client */

/** RTC instance */
/** ---------------------- Struct Definitions ---------------------- */
/**
 * @brief Structure for holding sensor readings.
 */
struct SensorData {
  float humidity;
  float temperature;
  float heatIndex;
};

/** ---------------------- Helper Functions ---------------------- */
/**
 * @brief Prints the current WiFi connection status.
 */
void printWiFiStatus() {
  Serial.println(WiFi.status() == WL_CONNECTED ? F("WiFi connected!") : F("WiFi not connected!"));
}

/**
 * @brief Prints the current MQTT connection status.
 */
void printMQTTStatus() {
  Serial.println(client.connected() ? F("MQTT connected!") : F("MQTT not connected!"));
}

/**
 * @brief Loads the device mode configuration from SPIFFS.
 *
 * Reads "/device_mode.cfg" and sets the device mode. Valid values:
 * "NORMAL", "CONFIG", "SLEEP". Defaults to NORMAL_MODE if not found.
 */
void loadDeviceModeConfig() {
  deviceMode = NORMAL_MODE;
  File file = SPIFFS.open("/device_mode.cfg", "r");
  if (!file) {
    Serial.println(F("Device mode config file not found. Using NORMAL mode."));
    deviceMode = NORMAL_MODE;
    return;
  }
  String modeStr = file.readStringUntil('\n');
  modeStr.trim();
  if (modeStr.equalsIgnoreCase("CONFIG")) {
    deviceMode = CONFIG_MODE;
  } else if (modeStr.equalsIgnoreCase("SLEEP")) {
    deviceMode = SLEEP_MODE;
  } else {
    deviceMode = NORMAL_MODE;
  }
  Serial.print(F("Selected Device Mode: "));
  Serial.println(modeStr);
  file.close();
}

/**
 * @brief Saves the current device mode configuration to SPIFFS.
 *
 * Writes the current mode ("NORMAL", "CONFIG", or "SLEEP") to "/device_mode.cfg".
 */
void saveDeviceModeConfig() {
  File file = SPIFFS.open("/device_mode.cfg", FILE_WRITE);
  if (!file) {
    Serial.println(F("Failed to open device mode config file for writing!"));
    return;
  }

  String modeStr;
  switch (deviceMode) {
    case CONFIG_MODE:
      modeStr = "CONFIG";
      break;
    case SLEEP_MODE:
      modeStr = "SLEEP";
      break;
    case NORMAL_MODE:
    default:
      modeStr = "NORMAL";
      break;
  }

  file.println(modeStr);
  file.close();
  Serial.print(F("Device mode saved: "));
  Serial.println(modeStr);
}

/**
 * @brief Loads WiFi and MQTT configuration from SPIFFS.
 *
 * First, assigns default values from defined macros. Then, if a valid "/config.json"
 * is found, updates the configuration from the JSON object.
 *
 * @return true if the configuration file was parsed successfully, false otherwise.
 */
bool loadWiFiMQTTConfig() {
/** Use default configuration values */
#ifdef USE_DEFAULT_CONFIG
  WifiSSID = WIFI_SSID;
  WifiPass = WIFI_PASS;
  MqttServer = MQTT_SERVER;
  MqttPort = MQTT_PORT;
  MqttClientID = MQTT_CLIENT_ID;
  MqttUser = MQTT_USER;
  MqttPass = MQTT_PASS;
  PublishTopic = PUBLISH_TOPIC;
  SubscribeTopic = SUBSCRIBE_TOPIC;
#endif /**< USE_DEFAULT_CONFIG */

  File configFile = SPIFFS.open("/config.json", "r");
  if (configFile) {
    String configJson = configFile.readString();
    configFile.close();
    cJSON *doc = cJSON_Parse(configJson.c_str());
    if (doc != NULL && cJSON_IsObject(doc)) {
      const cJSON *wifiSSID = cJSON_GetObjectItemCaseSensitive(doc, "wifiSSID");
      const cJSON *wifiPass = cJSON_GetObjectItemCaseSensitive(doc, "wifiPass");
      const cJSON *mqttServer = cJSON_GetObjectItemCaseSensitive(doc, "mqttServer");
      const cJSON *mqttPort = cJSON_GetObjectItemCaseSensitive(doc, "mqttPort");
      const cJSON *mqttClientID = cJSON_GetObjectItemCaseSensitive(doc, "mqttClientID");
      const cJSON *mqttUser = cJSON_GetObjectItemCaseSensitive(doc, "mqttUser");
      const cJSON *mqttPass = cJSON_GetObjectItemCaseSensitive(doc, "mqttPass");
      const cJSON *publishTopic = cJSON_GetObjectItemCaseSensitive(doc, "publishTopic");
      const cJSON *subscribeTopic = cJSON_GetObjectItemCaseSensitive(doc, "subscribeTopic");

      bool validConfig = cJSON_IsString(wifiSSID) && cJSON_IsString(wifiPass) &&
                         cJSON_IsString(mqttServer) && cJSON_IsString(mqttClientID) &&
                         cJSON_IsString(mqttUser) && cJSON_IsString(mqttPass) &&
                         cJSON_IsString(publishTopic) && cJSON_IsString(subscribeTopic) &&
                         (mqttPort == NULL || cJSON_IsNumber(mqttPort));
      if (validConfig) {
        WifiSSID = wifiSSID->valuestring;
        WifiPass = wifiPass->valuestring;
        MqttServer = mqttServer->valuestring;
        MqttClientID = mqttClientID->valuestring;
        MqttUser = mqttUser->valuestring;
        MqttPass = mqttPass->valuestring;
        PublishTopic = publishTopic->valuestring;
        SubscribeTopic = subscribeTopic->valuestring;
        if (mqttPort != NULL) MqttPort = mqttPort->valueint;
        cJSON_Delete(doc);
        Serial.println(F("Loaded MQTT configuration from SPIFFS"));
        return true;
      }
      cJSON_Delete(doc);
      Serial.println(F("config.json is missing required configuration fields"));
    } else {
      if (doc != NULL) cJSON_Delete(doc);
      Serial.println(F("Failed to parse config.json"));
    }
  } else {
    Serial.println(F("config.json not found - using defaults"));
  }
  return false;
}

/**
 * @brief Saves the current WiFi and MQTT configuration to SPIFFS.
 *
 * Writes configuration parameters to "/config.json" in JSON format.
 */
void saveWiFiMQTTConfig() {
  cJSON *doc = cJSON_CreateObject();
  if (doc == NULL) {
    Serial.println(F("Failed to create MQTT configuration JSON"));
    return;
  }

  bool jsonCreated = cJSON_AddStringToObject(doc, "wifiSSID", WifiSSID.c_str()) != NULL &&
                     cJSON_AddStringToObject(doc, "wifiPass", WifiPass.c_str()) != NULL &&
                     cJSON_AddStringToObject(doc, "mqttServer", MqttServer.c_str()) != NULL &&
                     cJSON_AddNumberToObject(doc, "mqttPort", MqttPort) != NULL &&
                     cJSON_AddStringToObject(doc, "mqttClientID", MqttClientID.c_str()) != NULL &&
                     cJSON_AddStringToObject(doc, "mqttUser", MqttUser.c_str()) != NULL &&
                     cJSON_AddStringToObject(doc, "mqttPass", MqttPass.c_str()) != NULL &&
                     cJSON_AddStringToObject(doc, "publishTopic", PublishTopic.c_str()) != NULL &&
                     cJSON_AddStringToObject(doc, "subscribeTopic", SubscribeTopic.c_str()) != NULL;
  if (!jsonCreated) {
    cJSON_Delete(doc);
    Serial.println(F("Failed to serialize MQTT configuration fields"));
    return;
  }
  char *configJson = cJSON_PrintUnformatted(doc);
  cJSON_Delete(doc);
  if (configJson == NULL) {
    Serial.println(F("Failed to serialize MQTT configuration JSON"));
    return;
  }

  File configFile = SPIFFS.open("/config.json", "w");
  if (configFile) {
    configFile.print(configJson);
    configFile.close();
    Serial.println(F("Saved MQTT configuration to SPIFFS"));
  } else {
    Serial.println(F("Failed to open config file for writing"));
  }
  cJSON_free(configJson);
}

/**
 * @brief Retrieves a shortened, unique chip ID in hexadecimal format.
 *
 * Extracts parts of the ESP32's MAC address to form a 32-bit chip ID,
 * converts it to a hexadecimal string, and pads it to 8 characters.
 *
 * @return A zero-padded, uppercase hexadecimal string representing the chip ID.
 */
String getChipIdHex() {
  uint64_t mac = ESP.getEfuseMac();
  uint32_t chipId = (uint32_t)(mac & 0xFFFFFFFFUL);
  char buf[9];
  snprintf(buf, sizeof(buf), "%08lX", (unsigned long)chipId);
  return String(buf);
}

/**
 * @brief Begins the WiFi/MQTT configuration portal.
 *
 * Displays a configuration portal to update WiFi and MQTT settings.
 * After obtaining input, saves new settings and restarts the device.
 */
void beginWiFiMQTTConfig() {
/** Use stored credentials if available */
/** (Call loadWiFiMQTTConfig() if desired before proceeding) */

/** Generate an AP SSID based on the device's MAC address. */
  String apSSID = "ESP_" + getChipIdHex();

/** Define custom MQTT parameters for the configuration portal. */
  WiFiManagerParameter custom_mqtt_server("server", "MQTT Server", MqttServer.c_str(), 40);
  WiFiManagerParameter custom_mqtt_clientid("clientid", "MQTT Client ID", MqttClientID.c_str(), 40);
  WiFiManagerParameter custom_mqtt_user("mqttuser", "MQTT User", MqttUser.c_str(), 40);
  WiFiManagerParameter custom_mqtt_pass("mqttpass", "MQTT Password", MqttPass.c_str(), 40);
  WiFiManagerParameter custom_publish_topic("pubtopic", "Publish Topic", PublishTopic.c_str(), 40);
  WiFiManagerParameter custom_subscribe_topic("subtopic", "Subscribe Topic", SubscribeTopic.c_str(), 40);

/** Add custom parameters to the WiFiManager. */
  wifiMqttManager.addParameter(&custom_mqtt_server);
  wifiMqttManager.addParameter(&custom_mqtt_clientid);
  wifiMqttManager.addParameter(&custom_mqtt_user);
  wifiMqttManager.addParameter(&custom_mqtt_pass);
  wifiMqttManager.addParameter(&custom_publish_topic);
  wifiMqttManager.addParameter(&custom_subscribe_topic);

/** Add a custom HTML head element to display the MQTT port. */
  wifiMqttManager.setCustomHeadElement("<p style='color:blue;text-align:center;'>MQTT Port is set to: 1883</p>");

/** Launch the configuration portal; blocks until connection is successful. */
  if (!wifiMqttManager.autoConnect(apSSID.c_str())) {
    Serial.println(F("Failed to connect and hit timeout"));
    ESP.restart();
  }

/** Save the received WiFi credentials. */
  WifiSSID = WiFi.SSID();
  WifiPass = WiFi.psk();

/** Save updated MQTT parameters. */
  MqttServer = String(custom_mqtt_server.getValue());
  MqttClientID = String(custom_mqtt_clientid.getValue());
  MqttUser = String(custom_mqtt_user.getValue());
  MqttPass = String(custom_mqtt_pass.getValue());
  PublishTopic = String(custom_publish_topic.getValue());
  SubscribeTopic = String(custom_subscribe_topic.getValue());

/** Save new configuration to SPIFFS. */
  saveWiFiMQTTConfig();

  Serial.print(F("Connected to WiFi with SSID: "));
  Serial.println(WifiSSID);
}

/**
 * @brief Initializes NTP time synchronization.
 *
 * Configures NTP with the provided UTC offsets. ESP32 system time is updated by SNTP.
 */
void initializeNTP() {
  if ((xEventGroupGetBits(displayEventGroup) & TIME_READY_BIT) == 0) {
    configTime(UTC_OFFSET, UTC_OFFSET_DST, NTP_SERVER);
    struct tm timeinfo;
    if (getLocalTime(&timeinfo)) {
      xEventGroupSetBits(displayEventGroup, TIME_READY_BIT | DISPLAY_UPDATE_BIT);
      Serial.println(F("NTP time initialized."));
    } else {
      Serial.println(F("Failed to initialize NTP time."));
    }
  }
}

/**
 * @brief Connects to the configured WiFi network.
 *
 * Attempts a connection using stored credentials and initializes NTP on success.
 */
void connectToWiFi() {
  Serial.print(F("Connecting to WiFi: "));
  Serial.println(WifiSSID);
  WiFi.begin(WifiSSID, WifiPass);
  for (int retryCount = 0; retryCount < 30; retryCount++) {
    if (WiFi.status() == WL_CONNECTED)
      break;
    Serial.print(F("."));
    vTaskDelay(pdMS_TO_TICKS(300)); /**< Wait for 300 ms before next attempt */
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("\nWiFi connected! IP: "));
    Serial.println(WiFi.localIP().toString());
    xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT); /**< Refresh connection status */
    initializeNTP(); /**< Initialize NTP after connection */
  } else {
    Serial.println(F("\nWiFi connection failed, retrying..."));
  }
}

/**
 * @brief Connects to the MQTT broker and subscribes to a topic.
 *
 * Attempts an MQTT connection using stored credentials and subscribes to the configured topic.
 */
void connectToMQTT() {
  Serial.print(F("Connecting to MQTT..."));
  if (client.connect(MqttServer.c_str(), MqttPort)) {
    Serial.println(F("Connected!"));
    xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT); /**< Refresh connection status */
    if (SubscribeTopic.length() > 0 && client.subscribe(SubscribeTopic.c_str())) {
      Serial.println(F("Subscribed to MQTT control topic."));
    }
  } else {
    Serial.print(F("MQTT connection failed, error code: "));
    Serial.println(client.connectError());
  }
}

/**
 * @brief Callback to handle incoming MQTT messages.
 *
 * Constructs the message from payload and toggles the onboard LED based on the received value.
 *
 * @param messageSize Length of the incoming MQTT message.
 */
void mqttCallback(int messageSize) {
  String topic = client.messageTopic();
/** Copy payload into a local buffer to avoid heap allocations */
  char msgbuf[128];
  size_t copyLen = 0;
  while (client.available()) {
    int value = client.read();
    if (value < 0) break;
    if (copyLen < sizeof(msgbuf) - 1) msgbuf[copyLen++] = static_cast<char>(value);
  }
  msgbuf[copyLen] = '\0';

  Serial.print(F("Message received ["));
  Serial.print(topic);
  Serial.print(F("]: "));
  Serial.println(msgbuf);

  if (messageSize >= 0 && SubscribeTopic.length() > 0 && topic == SubscribeTopic) {
    digitalWrite(LED_BUILTIN, (strcmp(msgbuf, "1") == 0) ? LOW : HIGH);
  }
}

/** ---------------------- FreeRTOS Tasks ---------------------- */

/** Exponential reconnect delay, capped at one minute. */
uint32_t reconnectDelayMs(uint8_t failureCount) {
  uint8_t shift = (failureCount > 0) ? failureCount - 1 : 0;
  if (shift > 6) shift = 6;
  uint32_t delayMs = RECONNECT_BASE_DELAY_MS << shift;
  return (delayMs > RECONNECT_MAX_DELAY_MS) ? RECONNECT_MAX_DELAY_MS : delayMs;
}

/**
 * @brief Task to maintain the WiFi connection.
 *
 * Checks connection status and, after a certain number of failures, restarts
 * the device in configuration mode.
 *
 * @param pvParameters Task parameters.
 */
void wifiTask(void *pvParameters) {
  uint8_t wifiFailCount = 0;
  bool wasConnected = false;
  WiFi.mode(WIFI_STA); /**< Set WiFi mode to Station */

  while (true) {
    if (WiFi.status() == WL_CONNECTED) {
      wifiFailCount = 0;
      if (!wasConnected) xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT);
      wasConnected = true;
    } else {
      if (wasConnected) {
        Serial.println(F("WiFi connection lost."));
        xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT);
      }
      wasConnected = false;
      connectToWiFi();

      if (WiFi.status() != WL_CONNECTED) {
        wifiFailCount++;
        Serial.printf("WiFi reconnect failed (%u/%u).\n", wifiFailCount, WIFI_FAIL_THRESHOLD);
        if (wifiFailCount >= WIFI_FAIL_THRESHOLD) {
          Serial.println(F("WiFi retry limit reached; opening the configuration portal."));
          deviceMode = CONFIG_MODE;
          saveDeviceModeConfig();
          ESP.restart();
        } else vTaskDelay(pdMS_TO_TICKS(reconnectDelayMs(wifiFailCount)));
      } else {
        wifiFailCount = 0;
        wasConnected = true;
        xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

/**
 * @brief Task to maintain the MQTT connection.
 *
 * Checks the MQTT connection and loops the client. On consecutive failures,
 * restarts the device in configuration mode.
 *
 * @param pvParameters Task parameters.
 */
void mqttTask(void *pvParameters) {
  uint8_t mqttFailCount = 0;
  bool wasConnected = false;
  while (true) {
    if (WiFi.status() != WL_CONNECTED) {
      mqttFailCount = 0;
      wasConnected = false;
      SensorData discardedData;
      while (xQueueReceive(sensorQueue, &discardedData, 0) == pdTRUE) {
      }
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    if (!client.connected()) {
      if (wasConnected) {
        Serial.println(F("MQTT connection lost."));
        xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT);
      }
      wasConnected = false;
      connectToMQTT();
      if (!client.connected()) {
        if (mqttFailCount < MQTT_FAIL_THRESHOLD) mqttFailCount++;
        Serial.printf("MQTT reconnect failed (%u/%u).\n", mqttFailCount, MQTT_FAIL_THRESHOLD);
        if (mqttFailCount >= MQTT_FAIL_THRESHOLD) {
          Serial.println(F("MQTT retry limit reached; opening the configuration portal."));
          deviceMode = CONFIG_MODE;
          saveDeviceModeConfig();
          ESP.restart();
        } else vTaskDelay(pdMS_TO_TICKS(reconnectDelayMs(mqttFailCount)));
        continue;
      } else {
        mqttFailCount = 0;
        wasConnected = true;
        xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT);
      }
    }
    client.poll();
    SensorData sensorData;
    bool hasLatestSample = false;
    while (xQueueReceive(sensorQueue, &sensorData, 0) == pdTRUE) {
      hasLatestSample = true;
    }
    if (hasLatestSample && client.connected()) {
      char payload[100];
      snprintf(payload, sizeof(payload), "field1=%.2f&field2=%.2f&field3=%.2f&status=MQTTPUBLISH",
               sensorData.humidity, sensorData.temperature, sensorData.heatIndex);
      size_t payloadLength = strlen(payload);
      if (client.beginMessage(PublishTopic.c_str(), payloadLength) &&
          client.write(reinterpret_cast<const uint8_t *>(payload), payloadLength) == payloadLength &&
          client.endMessage()) {
        Serial.println(String(F("Published: ")) + String(payload));
      } else {
        Serial.println(F("Publish failed!"));
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

/**
 * @brief Task to read sensor data from the DHT sensor.
 *
 * Reads sensor values and sends the data to the sensor and display queues.
 *
 * @param pvParameters Task parameters.
 */
void sensorTask(void *pvParameters) {
  SensorData sensorData;
  while (true) {
/** Read and validate raw sensor values before deriving or sharing data. */
    sensorData.humidity = dht.readHumidity();
    sensorData.temperature = dht.readTemperature();

    if (isfinite(sensorData.humidity) && isfinite(sensorData.temperature) &&
        sensorData.humidity >= 0.0f && sensorData.humidity <= 100.0f &&
        sensorData.temperature >= 0.0f && sensorData.temperature <= 50.0f) {
      sensorData.heatIndex = dht.computeHeatIndex(sensorData.temperature, sensorData.humidity, false);

      if (isfinite(sensorData.heatIndex)) {
        if (xQueueSend(sensorQueue, &sensorData, portMAX_DELAY) == pdTRUE) {
          Serial.println(F("Sensor data sent to sensorQueue"));
        } else {
          Serial.println(F("Failed to send sensor data to sensorQueue"));
        }

        if (xQueueOverwrite(displayQueue, &sensorData) == pdTRUE) {
          Serial.println(F("Sensor data sent to displayQueue"));
          xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT);
        } else {
          Serial.println(F("Failed to send sensor data to displayQueue"));
        }
      } else {
        Serial.println(F("DHT sensor returned an invalid heat index; sample discarded"));
      }
    } else {
      Serial.println(F("DHT sensor returned an invalid or out-of-range reading; sample discarded"));
/** Keep the last valid display sample; never enqueue invalid values for MQTT. */
    }
    vTaskDelay(pdMS_TO_TICKS(20000)); /**< Delay before the next reading */
  }
}

/**
 * @brief Task to publish sensor data over MQTT.
 *
 * Waits for sensor data from the sensorQueue and publishes it.
 *
 * @param pvParameters Task parameters.
 */
/**
 * @brief Task to update the display.
 *
 * Refreshes the display with the current date, time, connection status, and sensor data.
 *
 * @param pvParameters Task parameters.
 */
void displayTask(void *pvParameters) {
  SensorData sensorData;
#if SCREEN_SELECTION == SCREEN_SELECTION_PCD8544
  char formattedDate[20];
  char formattedTime[10];
#endif
  while (true) {
    const EventBits_t eventBits = xEventGroupWaitBits(displayEventGroup, DISPLAY_UPDATE_BIT, pdTRUE, pdFALSE, pdMS_TO_TICKS(200));
    if ((eventBits & DISPLAY_UPDATE_BIT) != 0) {
#if SCREEN_SELECTION == SCREEN_SELECTION_PCD8544
/** Update PCD8544 Display */
      display.fillRect(0, 0, 84, 16, WHITE);
      display.setCursor(0, 0);
      display.setTextSize(1);
      display.setTextColor(BLACK);
      if ((xEventGroupGetBits(displayEventGroup) & TIME_READY_BIT) != 0) {
        time_t displayTime = time(nullptr) + DISPLAY_TIME_OFFSET_SECONDS;
        struct tm displayTimeInfo;
        if (localtime_r(&displayTime, &displayTimeInfo) != nullptr) {
          snprintf(formattedDate, sizeof(formattedDate), "%02d-%02d-%04d", displayTimeInfo.tm_mday, displayTimeInfo.tm_mon + 1, displayTimeInfo.tm_year + 1900);
          snprintf(formattedTime, sizeof(formattedTime), "%02d:%02d:%02d", displayTimeInfo.tm_hour, displayTimeInfo.tm_min, displayTimeInfo.tm_sec);
          display.println(formattedDate);
          display.println(formattedTime);
        }
      }
/** Clear sensor information region */
      display.fillRect(0, 16, 84, 32, WHITE);
      display.setCursor(0, 16);
      display.print(WiFi.status() == WL_CONNECTED ? "WiFi:OK" : "WiFi:NO");
      display.print(" ");
      display.println(client.connected() ? "MQT:OK" : "MQT:NO");
      if (xQueuePeek(displayQueue, &sensorData, pdMS_TO_TICKS(200)) == pdTRUE) {
        char buf[24];
        snprintf(buf, sizeof(buf), "Hum:%.1f%%", sensorData.humidity);
        display.println(buf);
        snprintf(buf, sizeof(buf), "Temp:%.1fC", sensorData.temperature);
        display.println(buf);
        snprintf(buf, sizeof(buf), "Heat:%.1fC", sensorData.heatIndex);
        display.println(buf);
      }
      display.display();
#elif SCREEN_SELECTION == SCREEN_SELECTION_LCD
/** Update 16x2 LCD Display */
      lcd.clear();
      lcd.setCursor(0, 0);
      char status[32];
      snprintf(status, sizeof(status), "WiFi:%s MQTT:%s", WiFi.status() == WL_CONNECTED ? "OK" : "NO", client.connected() ? "OK" : "NO");
      lcd.print(status);
      lcd.setCursor(0, 1);
      if (xQueuePeek(displayQueue, &sensorData, pdMS_TO_TICKS(200)) == pdTRUE) {
        char line2[32];
        snprintf(line2, sizeof(line2), "T:%.1fC H:%.1f%%", sensorData.temperature, sensorData.humidity);
        lcd.print(line2);
      }
#endif

    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

/**
 * @brief Displays the opening screen during startup.
 */
void showOpeningScreen() {
#if SCREEN_SELECTION == SCREEN_SELECTION_PCD8544
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(BLACK);
  display.setCursor(0, 0);
  display.println("Welcome to");
  display.println("DHT Sensor App");
  display.println("Initializing...");
  display.display();
#elif SCREEN_SELECTION == SCREEN_SELECTION_LCD
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Welcome to");
  lcd.setCursor(0, 1);
  lcd.print("DHT Sensor App");
#endif
  delay(3000); /**< Show for 3 seconds */
}

/**
 * @brief Application setup.
 */
void setup() {
  Serial.begin(115200);
  Serial.println(F("DHT Sensor with MQTT, Display Selection, and FreeRTOS"));

/** Initialize SPIFFS early if needed */
  if (!SPIFFS.begin(true)) {
    Serial.println(F("Failed to mount SPIFFS in setup!"));
  }

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH); /**< Ensure LED is off initially */

#if SCREEN_SELECTION == SCREEN_SELECTION_LCD
/** Initialize LCD (adjust columns and rows as needed) */
  lcd.begin(16, 2);
#elif SCREEN_SELECTION == SCREEN_SELECTION_PCD8544
/** Initialize PCD8544 Display */
  display.begin();
  display.setContrast(75);
  display.display();
  delay(1);
  display.clearDisplay();
  display.display();
#endif

  showOpeningScreen(); /**< Display the opening screen */

  loadDeviceModeConfig();
  if (deviceMode == CONFIG_MODE) {
    beginWiFiMQTTConfig();
    deviceMode = NORMAL_MODE;
    saveDeviceModeConfig();
    ESP.restart();
  } else if (deviceMode == SLEEP_MODE) {
/** Implement sleep mode if necessary */
  }
  bool loaded = loadWiFiMQTTConfig();

  #ifdef USE_DEFAULT_CONFIG
/** Write default config to SPIFFS if not already present */
  if (!loaded) {
    saveWiFiMQTTConfig();
  }
  #endif /**< USE_DEFAULT_CONFIG */


  WiFi.mode(WIFI_STA);
  client.setId(MqttClientID);
  client.setUsernamePassword(MqttUser, MqttPass);
  client.onMessage(mqttCallback);
  dht.begin();

  sensorQueue = xQueueCreate(5, sizeof(SensorData));
  displayQueue = xQueueCreate(1, sizeof(SensorData));
  displayEventGroup = xEventGroupCreate();

  if (sensorQueue == NULL || displayQueue == NULL || displayEventGroup == NULL) {
    Serial.println(F("Failed to create FreeRTOS communication objects; restarting."));
    delay(1000);
    ESP.restart();
  }

/** Create FreeRTOS tasks */
  xTaskCreatePinnedToCore(wifiTask, "WiFiTask", 2048, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(mqttTask, "MQTTTask", 3072, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(sensorTask, "SensorTask", 2048, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(displayTask, "DisplayTask", 2048, NULL, 1, NULL, 1);
}

/**
 * @brief Main loop.
 *
 * The loop is left empty as FreeRTOS tasks handle the application logic.
 */
void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000)); /**< Idle delay for main loop */
}
