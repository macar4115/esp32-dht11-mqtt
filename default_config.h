#ifndef DEFAULT_CONFIG_H
#define DEFAULT_CONFIG_H

/** Public, non-secret fallbacks. Override these in the ignored myconfig.h. */
#ifndef WIFI_SSID
#define WIFI_SSID "your_wifi_ssid"
#endif
#ifndef WIFI_PASS
#define WIFI_PASS "your_wifi_password"
#endif

#ifndef MQTT_SERVER
#define MQTT_SERVER "your_mqtt_server"
#endif
#ifndef MQTT_ENABLED
#define MQTT_ENABLED true
#endif
#ifndef MQTT_PORT
#define MQTT_PORT 1883
#endif
#ifndef MQTT_CLIENT_ID
#define MQTT_CLIENT_ID "your_mqtt_client_id"
#endif
#ifndef MQTT_USER
#define MQTT_USER "your_mqtt_username"
#endif
#ifndef MQTT_PASS
#define MQTT_PASS "your_mqtt_password"
#endif
#ifndef PUBLISH_TOPIC
#define PUBLISH_TOPIC "your_publish_topic"
#endif
#ifndef SUBSCRIBE_TOPIC
#define SUBSCRIBE_TOPIC "your_subscribe_topic"
#endif
#ifndef WEB_ADMIN_USER
#define WEB_ADMIN_USER "admin"
#endif
#ifndef WEB_ADMIN_PASSWORD
#define WEB_ADMIN_PASSWORD "replace_with_a_long_random_password"
#endif

#endif /**< DEFAULT_CONFIG_H */
