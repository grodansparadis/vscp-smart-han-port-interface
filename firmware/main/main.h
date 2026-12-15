#include <esp_log.h>
#include <nvs.h>

/*
  VSCP Smart meter i/f (VSCP-SMP1)

  This file is part of the VSCP (https://www.vscp.org)

  The MIT License (MIT)
  Copyright (C) 2021-2026 Ake Hedman, the VSCP project <info@vscp.org>

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice and this permission notice shall be included in all
  copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
  SOFTWARE.
*/

#ifndef __VSCP_SMP1_H__
#define __VSCP_SMP1_H__

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

#include "vscp.h"

// LED and button pins, chosen by target
#include "sdkconfig.h"
#if CONFIG_IDF_TARGET_ESP32C3
// HAN P1 board (ESP32-C3-WROOM-02), rev C: two-colour LED on J3 with LED A on
// GPIO0 and LED B on GPIO1 (free on the C3: UART0 is GPIO20/21 and the 32 kHz
// crystal is not used). Button input is GPIO9, the Boot jumper J5 (pulled up
// by R10, shorted to GND = pressed).
#define LED_WIFI_GPIO   0
#define LED_STATUS_GPIO 1
#define BUTTON_GPIO     9
#else
// ESP32 development board: LEDs on GPIO2/GPIO4, button on GPIO0 (BOOT).
// GPIO0/GPIO1 can't be used for LEDs here: GPIO1 is UART0 TX (console).
#define LED_WIFI_GPIO   2
#define LED_STATUS_GPIO 4
#define BUTTON_GPIO     0
#endif

#define GPIO_OUTPUT_PIN_SEL    ((1ULL << LED_WIFI_GPIO) | (1ULL << LED_STATUS_GPIO))

#define DEV_BUFFER_LENGTH 64

// nvs macros

/*
NVS_GET_OR_SET_DEFAULT(
    u16, nvs_get_u16, nvs_set_u16,
    g_nvsHandle, "mqttPort", g_persistent.mqttPort, 1883, TAG, "%d"
);
*/
#define NVS_GET_OR_SET_DEFAULT(type, nvs_get_fn, nvs_set_fn, handle, key, var, defval, logtag, valfmt)                 \
  do {                                                                                                                 \
    esp_err_t _rv = nvs_get_fn((handle), (key), &(var));                                                               \
    switch (_rv) {                                                                                                     \
      case ESP_OK:                                                                                                     \
        ESP_LOGI((logtag), key ": " valfmt, (var));                                                                    \
        break;                                                                                                         \
      case ESP_ERR_NVS_NOT_FOUND:                                                                                      \
        ESP_LOGI((logtag), key " not found in nvs, writing default");                                                  \
        (var) = (defval);                                                                                              \
        nvs_set_fn((handle), (key), (defval));                                                                         \
        break;                                                                                                         \
      default:                                                                                                         \
        ESP_LOGI((logtag), "Error (%s) reading " key " from nvs!", esp_err_to_name(_rv));                              \
        break;                                                                                                         \
    }                                                                                                                  \
  } while (0)

/*
NVS_GET_OR_SET_DEFAULT_STR(g_nvsHandle, "webUser", g_persistent.webUser, "vscp", TAG);
*/
// Keys whose values must not be written to the log
#define nvs_key_is_secret(key)                                                                                         \
  ((NULL != strstr((key), "Pass")) || (NULL != strstr((key), "pass")) || (NULL != strstr((key), "Pw")) ||              \
   (NULL != strstr((key), "Key")) || (NULL != strstr((key), "key")) || (NULL != strstr((key), "Secret")))

#define NVS_GET_OR_SET_DEFAULT_STR(handle, key, var, defval, logtag)                                                   \
  do {                                                                                                                 \
    size_t _len   = sizeof(var);                                                                                       \
    esp_err_t _rv = nvs_get_str((handle), (key), (var), &_len);                                                        \
    switch (_rv) {                                                                                                     \
      case ESP_OK:                                                                                                     \
        ESP_LOGI((logtag), key ": %s", nvs_key_is_secret(key) ? "********" : (var));                                   \
        break;                                                                                                         \
      case ESP_ERR_NVS_NOT_FOUND:                                                                                      \
        ESP_LOGI((logtag), key " not found in nvs, writing default");                                                  \
        strncpy((var), (defval), sizeof(var));                                                                         \
        nvs_set_str((handle), (key), (defval));                                                                        \
        break;                                                                                                         \
      default:                                                                                                         \
        ESP_LOGI((logtag), "Error (%s) reading " key " from nvs!", esp_err_to_name(_rv));                              \
        break;                                                                                                         \
    }                                                                                                                  \
  } while (0)

// Defaults

typedef enum {
  CH_LINK = 0, // tcp/ip link protocol
  CH_WS,       // websocket I & II
  CH_UDP,      // UDP
  CH_MULTI,    // Multicast
  CH_MQTT,     // MQTT
  CH_BLE,      // BLE
  CH_UART,     // UART
  CH_LINK_CLIENT // tcp/ip link protocol client (remote server)
} dev_channel_t;

// All transports use this structure for state

typedef struct {
  union {
    struct {
      uint32_t active : 1;    /**< Transport active if set to one */
      uint32_t open : 1;      /**< Transport open if set to one */
      uint32_t reserved : 30; /**< Reserved bits */
    };
    uint32_t flags; /**< Don't use */
  };
  QueueHandle_t event_queue; /**< Outgoing events for the transport (holds vscp_event_t pointers) */
  uint32_t overruns;         /**< Queue overrun counter */

} transport_t;

/*!
  Default values stored in non volatile memory
  on start up.
*/

#define DEFAULT_KEY_LEN 32 // AES256
#define DEFAULT_GUID    "" // Empty constructs from MAC, "-" all nills, "xx:yy:..." set GUID

// BLE
#define DEFAULT_BLE_ENABLE       true
#define DEFAULT_ADVERTISE_ENABLE true

// SMTP
#define DEFAULT_SMTP_ENABLE false

// OTA
#define DEFAULT_APP_OTA_URL_MAX_SIZE 128
// Time server used for the wall clock (hourly energy history)
#define DEFAULT_SNTP_SERVER "pool.ntp.org"

// Local time zone (POSIX TZ). Months and years in the energy history start at
// local midnight. Default: Sweden (CET/CEST).
#define DEFAULT_TIMEZONE "CET-1CEST,M3.5.0,M10.5.0/3"

#define DEFAULT_APP_OTA_URL          "http://vscp.org/firmware/vscp-smart-p1/firmware.bin"

#define DEFAULT_TCPIP_VER 4 // Ipv6 = 6 or Ipv4 = 4
#define TCPSRV_WELCOME_MSG                                                                                             \
  "Welcome to the VSCP Smart meter i/f\r\n"                                                                            \
  "Copyright (C) 2000-2026 Grodans Paradis AB\r\n"                                                                     \
  "https://www.grodansparadis.com\r\n"                                                                                 \
  "+OK\r\n"

// Log types
#define LOG_TYPE_NONE 0
#define LOG_TYPE_STD  1
#define LOG_TYPE_UDP  2
#define LOG_TYPE_TCP  3
#define LOG_TYPE_HTTP 4
#define LOG_TYPE_MQTT 5
#define LOG_TYPE_VSCP 6

// Log levels
#define LOG_LEVEL_NONE    0 // No logging
#define LOG_LEVEL_ERROR   1 // Errors only
#define LOG_LEVEL_WARNING 2 // Warnings
#define LOG_LEVEL_INFO    3 // Information
#define LOG_LEVEL_DEBUG   4 // Debugging
#define LOG_LEVEL_VERBOSE 5 // Verbose debugging

// System defaults

#define DEFAULT_NODE_NAME        "VSCP Smart meter i/f"
#define DEFAULT_ENCRYPTION_LEVEL VSCP_ENCRYPTION_AES128 // 0 = none, 1 = AES128, 2 = AES192, 3 = AES256
#define DEFAULT_MODULE_ZONE      0  // VSCP zone for module
#define DEFAULT_MODULE_SUBZONE   0  // VSCP subzone for module

#define DEFAULT_LOG_URL  " "
#define DEFAULT_LOG_PORT 514

#define DEFAULT_LOG_TYPE         LOG_TYPE_STD
#define DEFAULT_LOG_LEVEL        0
#define DEFAULT_LOG_RETRIES      3

#define DEFAULT_WEBSERVER_PORT     80
#define DEFAULT_WEBSERVER_USER     "vscp"
#define DEFAULT_WEBSERVER_PASSWORD "secret"

#define DEFAULT_VSCP_LINK_ENABLE   true
#define DEFAULT_VSCP_LINK_PORT     9598
#define DEFAULT_VSCP_LINK_USER     "vscp"
#define DEFAULT_VSCP_LINK_PASSWORD "secret"
#define DEFAULT_VSCP_LINK_TLS      false // Off so existing plain-text clients keep working

#define DEFAULT_LINKCLI_ENABLE   false
#define DEFAULT_LINKCLI_HOST     ""
#define DEFAULT_LINKCLI_PORT     9598
#define DEFAULT_LINKCLI_USER     "admin"
#define DEFAULT_LINKCLI_PASSWORD "secret"
#define DEFAULT_LINKCLI_RX       false
#define DEFAULT_LINKCLI_TLS      false
#define DEFAULT_LINKCLI_CHECK    LINKCLI_CHECK_FINGERPRINT

// TLS server certificate check for the link client (linkCliCheck)
#define LINKCLI_CHECK_FINGERPRINT 0 // The certificate's SHA-256 must match linkCliFp
#define LINKCLI_CHECK_CA          1 // Signed by a public CA (built-in bundle), name must match the host
#define LINKCLI_CHECK_NONE        2 // Encrypted, but the server is not checked
#define LINKCLI_FP_MAX            96 // "AA:BB:..." 32 bytes + terminator

#define DEFAULT_MQTT_ENABLE            false
#define DEFAULT_MQTT_LOGGING_ENABLE    false
#define DEFAULT_MQTT_TLS_ENABLE        false
#define DEFAULT_MQTT_URL               "mqtt://"
#define DEFAULT_MQTT_PORT              1883
#define DEFAULT_MQTT_USER              ""
#define DEFAULT_MQTT_PASSWORD          ""
#define DEFAULT_MQTT_PUBLISH           "vscp/{{guid}}/{{class}}/{{type}}/{{sindex}}"
#define DEFAULT_MQTT_SUBSCRIBE         "vscp-smp1/{{guid}}"
#define DEFAULT_MQTT_LOG_PUBLISH_TOPIC "vscp-smp1/{{guid}}/log"
#define DEFAULT_MQTT_CLIENT_ID         "vscp-smp1"
#define DEFAULT_MQTT_CA_CERT           ""
#define DEFAULT_MQTT_CLIENT_CERT       ""
#define DEFAULT_MQTT_CLIENT_KEY        ""
#define DEFAULT_MQTT_QOS               0
#define DEFAULT_MQTT_RETAIN            false
#define DEFAULT_MQTT_FORMAT            MQTT_FORMAT_JSON

#define DEFAULT_MULTICAST_ENABLE     false
#define DEFAULT_MULTICAST_URL        "224.0.23.158"
#define DEFAULT_MULTICAST_PORT       9598
#define DEFAULT_MULTICAST_TTL        10
#define DEFAULT_MULTICAST_ENCRYPTION true // AES-128 with the module key
// Node heartbeat (CLASS1.INFORMATION, Type=9) every minute, per transport.
// Multicast always sends it (on port 9598) when multicast is enabled.
#define DEFAULT_LINK_HEARTBEAT     true // VSCP link server clients
#define DEFAULT_LINKCLI_HEARTBEAT  true // VSCP link client
#define DEFAULT_MQTT_HEARTBEAT     true
#define DEFAULT_UDP_HEARTBEAT      true
#define DEFAULT_WEBSOCK_HEARTBEAT  true
#define DEFAULT_MULTICAST_HMAC       false // Receivers must support authenticated frames

#define DEFAULT_UDP_RX_ENABLE  false
#define DEFAULT_UDP_TX_ENABLE  false
#define DEFAULT_UDP_URL        "255.255.255.255" // Broadcast
#define DEFAULT_UDP_PORT       33333
#define DEFAULT_UDP_ENCRYPTION true // AES-128 with the module key
#define DEFAULT_UDP_HMAC       false // Receivers must support authenticated frames

#define DEFAULT_WEBSOCKETS_ENABLE   false
#define DEFAULT_WEBSOCKETS_PORT     8884
#define DEFAULT_WEBSOCKETS_USER     "vscp"
#define DEFAULT_WEBSOCKETS_PASSWORD "secret"

// Open box alert (Hall sensor, see openbox.h)
#define DEFAULT_OB_ENABLE false
#if CONFIG_IDF_TARGET_ESP32C3
#define DEFAULT_OB_GPIO 3 // Board rev D: U3 on GPIO3 (ADC1_CH3)
#else
#define DEFAULT_OB_GPIO 34 // ESP32 development board: an input-only ADC1 pin
#endif
#define DEFAULT_OB_NULL_MV      1250 // SS49E at 5 V, halved by R13/R14
#define DEFAULT_OB_THRESHOLD_MV 100  // Open when closer than this to the no-magnet level
#define DEFAULT_OB_ALARM_BYTE   100
#define DEFAULT_OB_ZONE         0
#define DEFAULT_OB_SUBZONE      0

#define DEFAULT_WIFI_STATIC_ENABLE  0
#define DEFAULT_WIFI_STATIC_IP      ""
#define DEFAULT_WIFI_STATIC_NETMASK ""
#define DEFAULT_WIFI_STATIC_GATEWAY ""
#define DEFAULT_WIFI_STATIC_DNS     ""

typedef struct {

  // Module
  char nodeName[32];  // User name for node
  uint8_t nodeZone;   // VSCP zone for node
  uint8_t nodeSubzone; // VSCP subzone for node
  uint8_t guid[16];   // GUID for node (default: Constructed from MAC address)
  uint8_t encryptLvl; // Encryption for UDP and multicast (0 = none, 1 = AES128, 2 = AES192, 3 = AES256)
  uint8_t pmk[32];    // System security key: 16 (AES128), 24 (AES192) or 32 (AES256) bytes used
  uint8_t pmkLen;     // Length of the key in pmk: 16, 24 or 32
  uint8_t hmacKey[32]; // HMAC-SHA-256 key for authenticated UDP/multicast frames (random at first start)
  uint32_t bootCnt;   // Number of restarts (not editable)

  // Statistics
  uint32_t nSent;     // Number of sent events (not editable)
  uint32_t nRecv;     // Number of received events (not editable)
  uint32_t nErr;      // Number of errors (not editable)
  uint32_t lastError; // Last error code (not editable)

  // Log
  uint8_t logType;         // Log type
  uint8_t logLevel;        // Log level
  uint8_t logRetries;      // Number of retries for log message send
  uint16_t logPort;        // Log server port
  char logUrl[80];         // Log server address
  char logMqttTopic[128];  // MQTT topic for log messages
  uint8_t enableMqttLog;   // Enable MQTT logging

  // WiFi configuration
  char wifiPrimarySsid[33];       // Primary WiFi SSID
  char wifiPrimaryPassword[65];   // Primary WiFi Password
  char wifiSecondarySsid[33];     // Secondary WiFi SSID (fallback)
  char wifiSecondaryPassword[65]; // Secondary WiFi Password (fallback)
  uint8_t wifiStaticEnable;       // Enable static IPv4 configuration
  char wifiStaticIp[16];          // Static IPv4 address
  char wifiStaticNetmask[16];     // Static IPv4 netmask
  char wifiStaticGateway[16];     // Static IPv4 gateway
  char wifiStaticDns[16];         // Static IPv4 DNS server
  uint8_t wifiTxPower;            // Maximum WiFi transmit power in dBm (2-20), P1 supply limit
  uint16_t radioDelay;            // Wait (ms) before the radio starts after power-up, 0-5000

  // web server
  uint16_t webPort;     // Web server port
  char webUser[32];     // Web server user
  char webPassword[32]; // Web server password

  // VSCP link protocol
  uint8_t enableVscpLink; // Enable VSCP link protocol
  uint16_t vscplinkPort;  // VSCP link protocol port
  uint8_t vscplinkTls;    // Link server uses TLS (self-signed certificate)
  char vscplinkUser[32];  // VSCP link protocol user
  char vscplinkPw[32];    // VSCP link protocol password

  // VSCP link protocol client (connects to a remote VSCP server)
  uint8_t enableLinkCli; // Enable the client
  char linkCliHost[64];  // Server host name or IP address
  uint16_t linkCliPort;  // Server port
  char linkCliUser[32];  // User name (empty = no login)
  char linkCliPw[32];    // Password
  uint8_t linkCliRx;     // Also fetch events from the server
  uint8_t linkCliTls;    // Connect with TLS
  uint8_t linkCliCheck;  // TLS server check: LINKCLI_CHECK_FINGERPRINT, _CA or _NONE
  char linkCliFp[LINKCLI_FP_MAX]; // Pinned SHA-256 fingerprint of the server certificate ("AA:BB:...")

  // MQTT
  uint8_t enableMqtt;        // Enable MQTT
  uint8_t enableMqttTls;     // Enable MQTT TLS
  char mqttUrl[80];          // MQTT URL
  uint16_t mqttPort;         // MQTT port
  char mqttUser[32];         // MQTT username
  char mqttPw[32];           // MQTT password
  char mqttPubTopic[128];    // MQTT publish topic
  char mqttSubTopic[128];    // MQTT subscribe topic
  char mqttPubLogTopic[128]; // MQTT topic for log messages
  char mqttClientId[32];     // MQTT client ID
  char mqttCaCert[1024];     // MQTT CA Certificate (PEM format)
  char mqttClientCert[1024]; // MQTT Client Certificate (PEM format)
  char mqttClientKey[1024];  // MQTT Client Private Key (PEM format)
  uint8_t mqttQos;           // MQTT Quality of Service (0, 1, or 2)
  uint8_t mqttRetain;        // MQTT retain flag for published messages
  uint8_t mqttFormat;        // MQTT message format: JSON (default), XML, string, or binary

  // Multicast interface
  uint8_t enableMulticast; // Enable multicast
  char multicastUrl[20];   // Multicast IP address
  uint16_t multicastPort;  // Multicast port
  uint8_t multicastTtl;    // Multicast TTL
  uint8_t bMcastEncrypt;   // Enable encryption for multicast messages
  uint8_t bMcastHmac;      // Authenticated frames only (AES + HMAC-SHA-256), send and receive
  // Node heartbeat on/off per transport (multicast always sends it)
  uint8_t bLinkHbeat;    // VSCP link server clients
  uint8_t bLinkCliHbeat; // VSCP link client
  uint8_t bMqttHbeat;    // MQTT
  uint8_t bUdpHbeat;     // UDP
  uint8_t bWsHbeat;      // Websockets

  // UDP interface
  uint8_t enableUdpRx; // Enable UDP receive
  uint8_t enableUdpTx; // Enable UDP transmit
  char udpUrl[32];     // UDP IP address
  uint16_t udpPort;    // UDP port
  uint8_t bUdpEncrypt; // Enable encryption for UDP messages
  uint8_t bUdpHmac;    // Authenticated frames only (AES + HMAC-SHA-256), send and receive

  // Websocket server protocol
  uint8_t enableWebsock; // Enable Websocket server protocol
  uint16_t websockPort;  // Websocket server protocol port
  char websockUser[32];  // Websocket server protocol user
  char websockPw[32];    // Websocket server protocol password

  // Open box alert (openbox.c)
  uint8_t obEnable;       // Read the Hall sensor and send alarms
  uint8_t obGpio;         // ADC1 pin the sensor is on
  uint16_t obNullMv;      // Sensor's no-magnet level, mV at the ADC
  uint16_t obThresholdMv; // Open when the reading is closer than this to obNullMv
  uint8_t obAlarmByte;    // Alarm event data byte 0
  uint8_t obZone;         // Alarm event zone
  uint8_t obSubzone;      // Alarm event subzone

} node_persistent_config_t;

/**
 * @fn getMilliSeconds
 * @brief Get system time in Milliseconds
 *
 * @return Systemtime in milliseconds
 */
uint32_t
getMilliSeconds(void);

/**
 * @fn validate_user
 * @brief Validate user
 *
 * @param user Username to check
 * @param password Password to check
 * @return True if user is valid, False if not.
 */
bool
validate_user(const char *user, const char *password);

/**
 * @fn node_guid_default
 * @brief Build the default node GUID: FF:FF:FF:FF:FF:FF:FF:FE, the 6-byte WiFi
 *        MAC address and 00:00.
 *
 * @param guid Receives 16 bytes
 */
void
node_guid_default(uint8_t *guid);

/**
 * @fn node_guid_check
 * @brief Check that a GUID can be used as the node GUID. The two least
 *        significant bytes must be 0 (the node uses them for its own sub
 *        addresses, e.g. the guid-lsb of each P1 item) and the GUID must not
 *        be all zero.
 *
 * @param guid 16 bytes
 * @return NULL if the GUID is valid, else a description of the problem
 */
const char *
node_guid_check(const uint8_t *guid);

/**
 * @fn node_guid_parse
 * @brief Parse a GUID written as 16 hex bytes, with ':' between the bytes
 *        (FF:FF:...:00) or without separators (32 hex digits).
 *
 * @param guid Receives 16 bytes
 * @param str String to parse (leading/trailing blanks allowed)
 * @return true if the string is a complete GUID
 */
bool
node_guid_parse(uint8_t *guid, const char *str);

#define NODE_SETUP_CODE_LEN 8 // WiFi setup code (proof of possession), characters

/**
 * @fn node_setup_code
 * @brief The node's WiFi setup code (proof of possession for provisioning)
 *
 * Eight characters, made with the hardware random number generator on the
 * first start and kept in NVS namespace "prov". Factory defaults keep it;
 * erasing the flash makes a new one.
 *
 * @param code Receives the code, null terminated
 * @param size Size of code, at least NODE_SETUP_CODE_LEN + 1
 * @return ESP_OK, or an NVS error
 */
esp_err_t
node_setup_code(char *code, size_t size);

/**
 * @fn node_key_len
 * @brief Key length an encryption level needs
 *
 * @param level VSCP_ENCRYPTION_AES128, _AES192 or _AES256
 * @return 16, 24 or 32, or 0 for any other level
 */
size_t
node_key_len(uint8_t level);

/**
 * @fn node_key_encryption
 * @brief AES variant that fits the security key's length
 *
 * Used for the websocket login, which is always encrypted.
 *
 * @return VSCP_ENCRYPTION_AES128, _AES192 or _AES256 for a 16, 24 or 32 byte key
 */
uint8_t
node_key_encryption(void);

/**
 * @fn node_frame_encryption
 * @brief Encryption to use for a UDP or multicast frame
 *
 * The level from the Module page, when the transport has encryption on and
 * the level is not None.
 *
 * @param enabled The transport's "Enable Encryption" setting
 * @return VSCP_ENCRYPTION_NONE, _AES128, _AES192 or _AES256, or -1 if the
 *         security key does not have the length the level needs (the frame
 *         must then not be sent)
 */
int
node_frame_encryption(bool enabled);

/**
 * @fn validate_ws_user
 * @brief Validate websocket (ws1) user against the configured websocket credentials
 *
 * @param user Username to check
 * @param password Password to check
 * @return True if user is valid, False if not.
 */
bool
validate_ws_user(const char *user, const char *password);

/**
 * @fn secure_str_equal
 * @brief Constant-time comparison of two null terminated strings
 *
 * @param stored Reference string
 * @param supplied String to compare with the reference
 * @param maxlen Size of the buffers. Strings not terminated within maxlen never match.
 * @return True if the strings are equal, False if not.
 */
bool
secure_str_equal(const char *stored, const char *supplied, size_t maxlen);

/**
 * @fn secure_zero
 * @brief Clear a buffer in a way the compiler will not optimise away
 *
 * @param buf Buffer to clear
 * @param len Number of bytes to clear
 */
void
secure_zero(void *buf, size_t len);

esp_err_t
smp1_reconfigure_wifi_sta(void);

/**
 * @fn smp1_reconfigure_wifi_sta_later
 * @brief Run smp1_reconfigure_wifi_sta() after delay_ms, so that a web page
 *        can send its reply before the connection drops.
 */
esp_err_t
smp1_reconfigure_wifi_sta_later(uint32_t delay_ms);

/**
 * @fn smp1_wifi_apply_tx_power
 * @brief Set the maximum WiFi transmit power from g_persistent.wifiTxPower.
 *        WiFi must be started.
 */
void
smp1_wifi_apply_tx_power(void);

/**
 * @fn dispatch_event_to_transports
 * @brief Send an event produced by this node to all active transports
 *
 * A private copy of the event is queued on the event queue of each enabled
 * transport (VSCP link clients, MQTT, multicast, UDP, websockets). The
 * transport task that receives the copy owns it and must delete it with
 * vscp_fwhlp_deleteEvent when done.
 *
 * @param pev Event to send. Not modified and still owned by the caller.
 * @return VSCP_ERROR_SUCCESS on success, else error code.
 */
int
dispatch_event_to_transports(const vscp_event_t *pev);

/**
 * @fn handle_incoming_event
 * @brief Handle an event received from a remote client on one of the transports
 *
 * @param pev Event received. Not modified and still owned by the caller.
 * @param channel Transport the event was received on.
 * @return VSCP_ERROR_SUCCESS on success, else error code.
 */
int
handle_incoming_event(const vscp_event_t *pev, dev_channel_t channel);

/**
 * @fn transport_flush_queue
 * @brief Remove and delete all events waiting in a transport event queue
 *
 * @param queue Event queue holding vscp_event_t pointers.
 */
void
transport_flush_queue(QueueHandle_t queue);


#endif