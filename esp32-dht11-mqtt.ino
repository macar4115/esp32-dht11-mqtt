/**
 * @file esp32-dht11-mqtt.ino
 * @brief ESP32 application reading DHT11 data, publishing via MQTT, and displaying info.
 *
 * Version: see FIRMWARE_VERSION.
 * Updated: see FIRMWARE_BUILD_DATE.
 *
 * Reads data from a DHT sensor, publishes the data over MQTT,
 * and displays sensor readings on a selected display.
 *
 * Hardware: ESP32, DHT11, Nokia 5110 LCD/PCD8544, optional DS1302 RTC.
 * Dependencies: ESP32 Arduino core (WiFi, FreeRTOS, SPIFFS, cJSON, WebServer, DNSServer, Update), ArduinoMqttClient, DHT Sensor Library, LiquidCrystal, Adafruit_GFX, Adafruit_PCD8544.
 */

/** ---------------------- Includes ---------------------- */

#define FIRMWARE_VERSION "1.3"
#define FIRMWARE_BUILD_DATE __DATE__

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
#include <WebServer.h>
#include <DNSServer.h>
#include <Update.h>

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

/** JSON support bundled with the Espressif ESP32 core */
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
/** Define WOKWI_SIMULATION when using Wokwi's DHT22 component. */
#ifdef WOKWI_SIMULATION
#define DHTTYPE DHT22 /**< Wokwi currently simulates DHT22, not DHT11 */
#else
#define DHTTYPE DHT11 /**< DHT sensor type */
#endif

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
volatile bool MqttEnabled = MQTT_ENABLED;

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

/** WiFi, MQTT, and device web server instances */
WiFiClient espClient; /**< WiFi client instance */
MqttClient client(espClient); /**< MQTT client using the WiFi client */
WebServer webServer(80);
DNSServer dnsServer;
bool configPortalActive = false;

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

portMUX_TYPE sensorDataMux = portMUX_INITIALIZER_UNLOCKED;
SensorData latestSensorData = {0.0f, 0.0f, 0.0f};
bool hasLatestSensorData = false;
uint32_t latestSensorSampleAtMs = 0;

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
      const cJSON *mqttEnabled = cJSON_GetObjectItemCaseSensitive(doc, "mqttEnabled");
      const cJSON *mqttClientID = cJSON_GetObjectItemCaseSensitive(doc, "mqttClientID");
      const cJSON *mqttUser = cJSON_GetObjectItemCaseSensitive(doc, "mqttUser");
      const cJSON *mqttPass = cJSON_GetObjectItemCaseSensitive(doc, "mqttPass");
      const cJSON *publishTopic = cJSON_GetObjectItemCaseSensitive(doc, "publishTopic");
      const cJSON *subscribeTopic = cJSON_GetObjectItemCaseSensitive(doc, "subscribeTopic");

      bool validConfig = cJSON_IsString(wifiSSID) && cJSON_IsString(wifiPass) &&
                         cJSON_IsString(mqttServer) && cJSON_IsString(mqttClientID) &&
                         cJSON_IsString(mqttUser) && cJSON_IsString(mqttPass) &&
                         cJSON_IsString(publishTopic) && cJSON_IsString(subscribeTopic) &&
                         (mqttPort == NULL || cJSON_IsNumber(mqttPort)) &&
                         (mqttEnabled == NULL || cJSON_IsBool(mqttEnabled));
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
        if (cJSON_IsBool(mqttEnabled)) MqttEnabled = cJSON_IsTrue(mqttEnabled);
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

bool wifiCredentialsConfigured() {
  return WifiSSID.length() > 0 && WifiSSID != "your_wifi_ssid";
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
                     cJSON_AddBoolToObject(doc, "mqttEnabled", MqttEnabled) != NULL &&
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

const char DEVICE_WEB_PAGE[] PROGMEM = R"rawliteral(
<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 DHT11 | Device Dashboard</title><style>
*{box-sizing:border-box}body{margin:0;background:#f4f7fb;color:#18212f;font:15px/1.5 system-ui, sans-serif}.wrap{max-width:900px;margin:30px auto;padding:0 16px}header,.card,nav{background:#fff;border:1px solid #e1e7ef;border-radius:14px}header{padding:18px 22px;margin-bottom:16px}h1{font-size:21px;margin:0}h2{font-size:18px;margin:0 0 5px}.muted{color:#687386;font-size:13px;margin:0 0 18px}.layout{display:grid;grid-template-columns:210px 1fr;gap:16px}nav{padding:8px;height:max-content}.tab{width:100%;text-align:left;padding:12px;border:0;border-radius:8px;background:transparent;color:#526075;font:inherit;cursor:pointer}.tab.active{background:#edf4ff;color:#1749a8;font-weight:650}.card{padding:22px;margin-bottom:15px}.panel{display:none}.panel.active{display:block}.grid{display:grid;grid-template-columns:1fr 1fr;gap:14px}label{display:block;font-size:13px;font-weight:600;margin-bottom:5px}input,select{width:100%;height:41px;padding:0 11px;border:1px solid #d5dde8;border-radius:8px;font:inherit;background:#fff}.btn{margin-top:18px;padding:11px 16px;border:0;border-radius:8px;background:#2563eb;color:white;font-weight:650;cursor:pointer}.scan-row{display:flex;gap:8px;align-items:center}.scan-row .btn{margin:0;white-space:nowrap}.filebox{padding:22px;border:1px dashed #b9c6d6;border-radius:10px;background:#f9fbfe}.filebox input{height:auto;margin-top:12px}.notice{padding:12px 14px;border-radius:9px;background:#fff7e5;color:#76520a;font-size:13px;margin-bottom:15px}@media(max-width:650px){.layout{grid-template-columns:1fr}nav{display:flex}.tab{text-align:center}.grid{grid-template-columns:1fr}.wrap{margin:16px auto}}
</style></head><body><div class="wrap"><header><h1>ESP32 DHT11</h1><div class="muted" style="margin:2px 0 0">Device configuration and firmware updates</div><div class="muted" style="margin:2px 0 0">Firmware version: {{FIRMWARE_VERSION}}</div><div class="muted" style="margin:2px 0 0">Firmware build date: {{FIRMWARE_BUILD_DATE}}</div></header>
<div class="notice">Changes are saved to the device. The ESP32 will restart after saving settings or completing an update.</div>
<div class="layout"><nav><button class="tab active" data-panel="live">Live monitor</button><button class="tab" data-panel="settings">Network &amp; MQTT</button><button class="tab" data-panel="ota">Firmware update</button></nav><main>
<section id="live" class="panel active"><div class="card"><h2>Live device status</h2><p class="muted">Measurements refresh automatically every 2 seconds.</p><div class="grid">
<div><label>Temperature</label><div id="temperature">--</div></div><div><label>Humidity</label><div id="humidity">--</div></div><div><label>Heat index</label><div id="heatIndex">--</div></div><div><label>Device time (UTC+3)</label><div id="deviceTime">Waiting for NTP…</div></div><div><label>Wi-Fi</label><div id="wifiStatus">Checking…</div></div><div><label>MQTT</label><div id="mqttStatus">Checking…</div></div><div><label>Last sample</label><div id="sampleAge">Waiting for sensor…</div></div>
</div></div></section>
<section id="settings" class="panel"><div class="card"><h2>Network and MQTT settings</h2><p class="muted">Enter the Wi-Fi and broker settings for this device.</p>
<form action="/save" method="post"><div class="grid">
<div style="grid-column:1/-1"><label style="display:flex;align-items:center;gap:9px"><input id="mqttEnabled" name="mqttEnabled" type="checkbox" value="true" style="width:auto;height:auto" {{MQTT_ENABLED_CHECKED}}>Enable MQTT connection</label><p class="muted" style="margin:4px 0 0">Turn this off to test Wi-Fi, sensor readings, display, and web monitoring without an MQTT broker.</p></div>
<div><label for="wifiNetworks">Nearby Wi-Fi networks</label><div class="scan-row"><select id="wifiNetworks"><option value="">Select a network…</option></select><button class="btn" id="scanWifi" type="button">Scan</button></div><p class="muted" id="scanMessage" style="margin:5px 0 0">Choose a network or enter its name below.</p></div>
<div><label for="ssid">Wi-Fi network name (SSID)</label><input id="ssid" name="ssid" value="{{WIFI_SSID}}" required></div>
<div><label for="wifiPass">Wi-Fi password</label><input id="wifiPass" name="wifiPass" type="password" value="{{WIFI_PASSWORD}}"></div>
<div><label for="mqttServer">MQTT server</label><input id="mqttServer" name="mqttServer" value="{{MQTT_SERVER}}" required></div>
<div><label for="mqttPort">MQTT port</label><input id="mqttPort" name="mqttPort" type="number" min="1" max="65535" value="{{MQTT_PORT}}" required></div>
<div><label for="mqttClientID">Client ID</label><input id="mqttClientID" name="mqttClientID" value="{{MQTT_CLIENT_ID}}" required></div>
<div><label for="mqttUser">MQTT username</label><input id="mqttUser" name="mqttUser" value="{{MQTT_USER}}"></div>
<div><label for="mqttPass">MQTT password</label><input id="mqttPass" name="mqttPass" type="password" value="{{MQTT_PASSWORD}}"></div>
<div><label for="publishTopic">Publish topic</label><input id="publishTopic" name="publishTopic" value="{{PUBLISH_TOPIC}}" required></div>
<div><label for="subscribeTopic">Subscribe topic</label><input id="subscribeTopic" name="subscribeTopic" value="{{SUBSCRIBE_TOPIC}}" required></div>
</div><button class="btn" type="submit">Save settings</button></form></div></section>
<section id="ota" class="panel"><div class="card"><h2>Firmware update</h2><p class="muted">Select a .bin firmware image compiled for this ESP32.</p>
<form action="/update" method="post" enctype="multipart/form-data"><div class="filebox"><label for="firmware">Firmware file</label><input id="firmware" name="firmware" type="file" accept=".bin,application/octet-stream" required></div><button class="btn" type="submit">Upload and install</button></form>
<p class="muted" style="margin:16px 0 0">Do not power off the device during an update. The device restarts when the upload succeeds.</p></div></section>
</main></div></div><script>
document.querySelectorAll('.tab').forEach(b=>b.addEventListener('click',()=>{document.querySelectorAll('.tab').forEach(t=>t.classList.toggle('active',t===b));document.querySelectorAll('.panel').forEach(p=>p.classList.toggle('active',p.id===b.dataset.panel))}));
document.getElementById('wifiNetworks').addEventListener('change',e=>{if(e.target.value)document.getElementById('ssid').value=e.target.value});
document.getElementById('scanWifi').addEventListener('click',async()=>{const b=document.getElementById('scanWifi'),s=document.getElementById('wifiNetworks'),m=document.getElementById('scanMessage');b.disabled=true;b.textContent='Scanning…';m.textContent='Searching for nearby networks…';try{const r=await fetch('/api/wifi-scan',{cache:'no-store'});if(!r.ok)throw new Error('scan');const d=await r.json();s.replaceChildren(new Option('Select a network…',''));d.networks.forEach(n=>s.add(new Option(`${n.ssid} (${n.rssi} dBm)${n.secure?' · secured':''}`,n.ssid)));m.textContent=d.networks.length?`${d.networks.length} network(s) found. Select one, then enter its password.`:'No networks found. You can enter the SSID manually.'}catch(e){m.textContent='Scan failed. Check the device connection and try again.'}finally{b.disabled=false;b.textContent='Scan'}});
const mqttEnabledToggle=document.getElementById('mqttEnabled');const mqttFieldIds=['mqttServer','mqttPort','mqttClientID','mqttUser','mqttPass','publishTopic','subscribeTopic'];function updateMqttFields(){mqttFieldIds.forEach(id=>{const field=document.getElementById(id);field.disabled=!mqttEnabledToggle.checked;field.required=mqttEnabledToggle.checked})}mqttEnabledToggle.addEventListener('change',updateMqttFields);updateMqttFields();
async function refreshLiveStatus(){try{const r=await fetch('/api/status',{cache:'no-store'});if(!r.ok)throw new Error('status');const s=await r.json();document.getElementById('temperature').textContent=s.valid?s.temperature.toFixed(1)+' °C':'No valid sample';document.getElementById('humidity').textContent=s.valid?s.humidity.toFixed(1)+' %':'No valid sample';document.getElementById('heatIndex').textContent=s.valid?s.heatIndex.toFixed(1)+' °C':'No valid sample';document.getElementById('deviceTime').textContent=s.timeSynced?s.deviceTime:'Waiting for NTP…';document.getElementById('wifiStatus').textContent=s.wifiConnected?'Connected':'Disconnected';document.getElementById('mqttStatus').textContent=s.mqttEnabled?(s.mqttConnected?'Connected':'Disconnected'):'Disabled';document.getElementById('sampleAge').textContent=s.valid?s.sampleAgeSeconds+' sec ago':'Waiting for sensor…'}catch(e){document.getElementById('wifiStatus').textContent='Status unavailable'}}
refreshLiveStatus();setInterval(refreshLiveStatus,2000);
</script></body></html>
)rawliteral";

String htmlEscapeAttribute(const String &value) {
  String escaped = value;
  escaped.replace("&", "&amp;");
  escaped.replace("\"", "&quot;");
  escaped.replace("<", "&lt;");
  escaped.replace(">", "&gt;");
  return escaped;
}

bool webAdminPasswordConfigured() {
  return strlen(WEB_ADMIN_PASSWORD) >= 12 &&
         strcmp(WEB_ADMIN_PASSWORD, "replace_with_a_long_random_password") != 0;
}

bool requireWebAuthentication() {
  if (!webAdminPasswordConfigured()) {
    if (configPortalActive) return true;
    webServer.send(503, "text/plain", "Set WEB_ADMIN_PASSWORD in the ignored local myconfig.h file, then recompile and upload.");
    return false;
  }
  if (!webServer.authenticate(WEB_ADMIN_USER, WEB_ADMIN_PASSWORD)) {
    webServer.requestAuthentication();
    return false;
  }
  return true;
}

void handleDeviceWebRoot() {
  if (!requireWebAuthentication()) return;
  String page = FPSTR(DEVICE_WEB_PAGE);
  page.replace("{{FIRMWARE_VERSION}}", FIRMWARE_VERSION);
  page.replace("{{FIRMWARE_BUILD_DATE}}", FIRMWARE_BUILD_DATE);
  page.replace("{{MQTT_ENABLED_CHECKED}}", MqttEnabled ? "checked" : "");
  page.replace("{{WIFI_SSID}}", htmlEscapeAttribute(WifiSSID));
  page.replace("{{WIFI_PASSWORD}}", htmlEscapeAttribute(WifiPass));
  page.replace("{{MQTT_SERVER}}", htmlEscapeAttribute(MqttServer));
  page.replace("{{MQTT_PORT}}", String(MqttPort));
  page.replace("{{MQTT_CLIENT_ID}}", htmlEscapeAttribute(MqttClientID));
  page.replace("{{MQTT_USER}}", htmlEscapeAttribute(MqttUser));
  page.replace("{{MQTT_PASSWORD}}", htmlEscapeAttribute(MqttPass));
  page.replace("{{PUBLISH_TOPIC}}", htmlEscapeAttribute(PublishTopic));
  page.replace("{{SUBSCRIBE_TOPIC}}", htmlEscapeAttribute(SubscribeTopic));
  webServer.send(200, "text/html", page);
}

void handleLiveStatus() {
  if (!requireWebAuthentication()) return;

  SensorData sample;
  bool sampleAvailable;
  uint32_t sampleAgeSeconds = 0;
  portENTER_CRITICAL(&sensorDataMux);
  sample = latestSensorData;
  sampleAvailable = hasLatestSensorData;
  if (sampleAvailable) sampleAgeSeconds = (millis() - latestSensorSampleAtMs) / 1000;
  portEXIT_CRITICAL(&sensorDataMux);

  char deviceTime[24] = "Not synchronized";
  time_t currentTime = time(nullptr);
  bool timeSynchronized = currentTime > 1700000000;
  if (timeSynchronized) {
    time_t displayTime = currentTime + DISPLAY_TIME_OFFSET_SECONDS;
    struct tm timeInfo;
    if (localtime_r(&displayTime, &timeInfo) != nullptr) {
      snprintf(deviceTime, sizeof(deviceTime), "%04d-%02d-%02d %02d:%02d:%02d",
               timeInfo.tm_year + 1900, timeInfo.tm_mon + 1, timeInfo.tm_mday,
               timeInfo.tm_hour, timeInfo.tm_min, timeInfo.tm_sec);
    } else {
      timeSynchronized = false;
    }
  }

  char json[300];
  snprintf(json, sizeof(json),
           "{\"valid\":%s,\"temperature\":%.1f,\"humidity\":%.1f,\"heatIndex\":%.1f,\"sampleAgeSeconds\":%lu,\"timeSynced\":%s,\"deviceTime\":\"%s\",\"wifiConnected\":%s,\"mqttEnabled\":%s,\"mqttConnected\":%s}",
           sampleAvailable ? "true" : "false", sample.temperature, sample.humidity,
           sample.heatIndex, (unsigned long)sampleAgeSeconds,
           timeSynchronized ? "true" : "false", deviceTime,
           WiFi.status() == WL_CONNECTED ? "true" : "false",
           MqttEnabled ? "true" : "false",
           client.connected() ? "true" : "false");
  webServer.sendHeader("Cache-Control", "no-store");
  webServer.send(200, "application/json", json);
}

void appendJsonEscapedString(String &json, const String &value) {
  for (size_t i = 0; i < value.length(); ++i) {
    uint8_t character = static_cast<uint8_t>(value[i]);
    if (character == '"' || character == '\\') {
      json += '\\';
      json += static_cast<char>(character);
    } else if (character == '\n') {
      json += F("\\n");
    } else if (character == '\r') {
      json += F("\\r");
    } else if (character == '\t') {
      json += F("\\t");
    } else if (character < 0x20) {
      char escapedCharacter[7];
      snprintf(escapedCharacter, sizeof(escapedCharacter), "\\u%04x", character);
      json += escapedCharacter;
    } else {
      json += static_cast<char>(character);
    }
  }
}

void handleWiFiScan() {
  if (!requireWebAuthentication()) return;

  int networkCount = WiFi.scanNetworks(false, false);
  if (networkCount < 0) {
    webServer.send(500, "application/json", "{\"error\":\"Wi-Fi scan failed\"}");
    return;
  }

  String json;
  json.reserve(static_cast<unsigned int>(networkCount) * 80 + 20);
  json = F("{\"networks\":[");
  for (int i = 0; i < networkCount; ++i) {
    if (i > 0) json += ',';
    json += F("{\"ssid\":\"");
    appendJsonEscapedString(json, WiFi.SSID(i));
    json += F("\",\"rssi\":");
    json += String(WiFi.RSSI(i));
    json += F(" ,\"secure\":");
    json += WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? F("false}") : F("true}");
  }
  json += F("]}");
  WiFi.scanDelete();
  webServer.sendHeader("Cache-Control", "no-store");
  webServer.send(200, "application/json", json);
}

void handleSaveWebConfig() {
  if (!requireWebAuthentication()) return;
  bool mqttEnabled = webServer.hasArg("mqttEnabled") && webServer.arg("mqttEnabled") == "true";
  if (!webServer.hasArg("ssid") ||
      (mqttEnabled && (!webServer.hasArg("mqttServer") || !webServer.hasArg("mqttPort") ||
                       !webServer.hasArg("mqttClientID") || !webServer.hasArg("publishTopic") ||
                       !webServer.hasArg("subscribeTopic")))) {
    webServer.send(400, "text/plain", "Required configuration fields are missing.");
    return;
  }

  long mqttPort = mqttEnabled ? webServer.arg("mqttPort").toInt() : MqttPort;
  if (webServer.arg("ssid").length() == 0 ||
      (mqttEnabled && (webServer.arg("mqttServer").length() == 0 || mqttPort < 1 || mqttPort > 65535))) {
    webServer.send(400, "text/plain", "SSID, MQTT server, or MQTT port is invalid.");
    return;
  }

  WifiSSID = webServer.arg("ssid");
  WifiPass = webServer.arg("wifiPass");
  if (mqttEnabled) {
    MqttServer = webServer.arg("mqttServer");
    MqttPort = static_cast<int>(mqttPort);
    MqttClientID = webServer.arg("mqttClientID");
    MqttUser = webServer.arg("mqttUser");
    MqttPass = webServer.arg("mqttPass");
    PublishTopic = webServer.arg("publishTopic");
    SubscribeTopic = webServer.arg("subscribeTopic");
  }
  MqttEnabled = mqttEnabled;
  saveWiFiMQTTConfig();
  deviceMode = NORMAL_MODE;
  saveDeviceModeConfig();
  webServer.send(200, "text/plain", "Settings saved. Restarting the device.");
  delay(500);
  ESP.restart();
}

void handleFirmwareUpload() {
  if (!requireWebAuthentication()) return;
  HTTPUpload &upload = webServer.upload();
  if (upload.status == UPLOAD_FILE_START) {
    Serial.printf("OTA upload started: %s\n", upload.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) Update.printError(Serial);
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      Serial.printf("OTA upload complete: %u bytes\n", upload.totalSize);
    } else {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    Serial.println(F("OTA upload aborted."));
  }
}

void handleFirmwareUpdateResult() {
  if (!requireWebAuthentication()) return;
  if (Update.hasError()) {
    webServer.send(500, "text/plain", "Firmware update failed. See the serial log.");
    return;
  }
  webServer.send(200, "text/plain", "Firmware update successful. Restarting the device.");
  delay(500);
  ESP.restart();
}

void configureDeviceWebRoutes() {
  webServer.on("/", HTTP_GET, handleDeviceWebRoot);
  webServer.on("/api/status", HTTP_GET, handleLiveStatus);
  webServer.on("/api/wifi-scan", HTTP_GET, handleWiFiScan);
  webServer.on("/save", HTTP_POST, handleSaveWebConfig);
  webServer.on("/update", HTTP_POST, handleFirmwareUpdateResult, handleFirmwareUpload);
  webServer.onNotFound(handleDeviceWebRoot);
}

/**
 * @brief Starts the protected WiFi/MQTT configuration and OTA portal.
 *
 * Starts a password-protected access point and services the captive portal until
 * settings are saved or a firmware image is installed.
 */
void beginWiFiMQTTConfig() {
  String chipId = getChipIdHex();
  String apSSID = "ESP_" + chipId;
  String apPassword = chipId;
  WiFi.mode(WIFI_AP_STA);
  if (!WiFi.softAP(apSSID.c_str(), apPassword.c_str())) {
    Serial.println(F("Failed to start the configuration access point."));
    ESP.restart();
  }

  configPortalActive = true;
  dnsServer.start(53, "*", WiFi.softAPIP());
  configureDeviceWebRoutes();
  webServer.begin();
  Serial.print(F("Configuration network: "));
  Serial.println(apSSID);
  Serial.print(F("Configuration network password: "));
  Serial.println(apPassword);
  Serial.print(F("Open http://"));
  Serial.println(WiFi.softAPIP());

  while (true) {
    dnsServer.processNextRequest();
    webServer.handleClient();
    delay(2);
  }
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
  Serial.println(F("Connecting to configured WiFi network."));
  WiFi.disconnect(false, false, 100);
  vTaskDelay(pdMS_TO_TICKS(100));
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
      if (!wasConnected) {
        xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT);
        Serial.print(F("Device web dashboard: http://"));
        Serial.println(WiFi.localIP());
      }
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
        Serial.print(F("Device web dashboard: http://"));
        Serial.println(WiFi.localIP());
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
    if (!MqttEnabled) {
      if (client.connected()) {
        client.stop();
        Serial.println(F("MQTT connection disabled."));
        xEventGroupSetBits(displayEventGroup, DISPLAY_UPDATE_BIT);
      }
      mqttFailCount = 0;
      wasConnected = false;
      SensorData discardedData;
      while (xQueueReceive(sensorQueue, &discardedData, 0) == pdTRUE) {
      }
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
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
      if (client.beginMessage(PublishTopic.c_str(), static_cast<unsigned long>(payloadLength)) &&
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
        portENTER_CRITICAL(&sensorDataMux);
        latestSensorData = sensorData;
        latestSensorSampleAtMs = millis();
        hasLatestSensorData = true;
        portEXIT_CRITICAL(&sensorDataMux);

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
      display.println(!MqttEnabled ? "MQT:OFF" : (client.connected() ? "MQT:OK" : "MQT:NO"));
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
      snprintf(status, sizeof(status), "WiFi:%s MQTT:%s", WiFi.status() == WL_CONNECTED ? "OK" : "NO", !MqttEnabled ? "OFF" : (client.connected() ? "OK" : "NO"));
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
  Serial.print(F("Firmware version: "));
  Serial.println(FIRMWARE_VERSION);
  Serial.print(F("Firmware build date: "));
  Serial.println(FIRMWARE_BUILD_DATE);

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
  bool loaded = loadWiFiMQTTConfig();
#ifdef USE_DEFAULT_CONFIG
  if (!loaded) saveWiFiMQTTConfig();
#endif /**< USE_DEFAULT_CONFIG */

  if (!wifiCredentialsConfigured()) {
    Serial.println(F("No WiFi credentials configured; starting setup access point."));
    deviceMode = CONFIG_MODE;
    saveDeviceModeConfig();
  }

  if (deviceMode == CONFIG_MODE) {
    beginWiFiMQTTConfig();
    deviceMode = NORMAL_MODE;
    saveDeviceModeConfig();
    ESP.restart();
  } else if (deviceMode == SLEEP_MODE) {
/** Implement sleep mode if necessary */
  }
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

  if (webAdminPasswordConfigured()) {
    configureDeviceWebRoutes();
    webServer.begin();
  } else {
    Serial.println(F("Web dashboard disabled: set WEB_ADMIN_PASSWORD in ignored myconfig.h."));
  }

/** Create FreeRTOS tasks */
  xTaskCreatePinnedToCore(wifiTask, "WiFiTask", 4096, NULL, 1, NULL, 0);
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
  webServer.handleClient();
  vTaskDelay(pdMS_TO_TICKS(10)); /**< Service HTTP requests while FreeRTOS handles device tasks */
}
