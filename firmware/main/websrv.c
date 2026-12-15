/*
  Web Server

  This file is part of the VSCP (https://www.vscp.org)

  The MIT License (MIT)
  Copyright (C) 2022-2026 Ake Hedman, the VSCP project <info@vscp.org>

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

#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <stdarg.h>
#include <sys/param.h>
#include <sys/unistd.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <dirent.h>

#include <esp_system.h>
#include <esp_chip_info.h>
#include <esp_flash_spi_init.h>
#include <esp_flash.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <esp_ota_ops.h>
#include <esp_timer.h>
#include <esp_err.h>
#include <esp_log.h>
#include <nvs_flash.h>
#include <esp_http_server.h>

#include <esp_event_base.h>
#include <esp_tls_crypto.h>
#include <esp_vfs.h>
#include <esp_spiffs.h>
#include <network_provisioning/manager.h>
#include <cJSON.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <vscp.h>
#include <vscp-class.h>
#include <vscp-type.h>
#include <vscp-firmware-helper.h>

#include "urldecode.h"

#include "mqtt.h"
#include <soc/soc_caps.h>
#include "openbox.h"
#include "tcpsrv_tls.h"
#include "main.h"
#include "vscp-ws1.h"
#include "websocksrv.h"
#include "websrv.h"
#include "udpsrv.h"
#include "powerdata.h"
#include "energyhist.h"
#include "han.h"
#include "linkclient.h"
#include "powersense.h"
#include "txfilter_store.h"
#ifndef BUILD_COUNTER // Normally set by CMakeLists.txt for this file
#include "build/build_counter.h"
#endif

#if !CONFIG_HTTPD_WS_SUPPORT
#error This code cannot be used unless HTTPD_WS_SUPPORT is enabled in esp-http-server component configuration
#endif

#ifdef CONFIG_EXAMPLE_PROV_TRANSPORT_BLE
#include <network_provisioning/scheme_ble.h>
#endif /* PROV_EXAMPLE_TRANSPORT_BLE */

#ifdef CONFIG_EXAMPLE_PROV_TRANSPORT_SOFTAP
#include <network_provisioning/scheme_softap.h>
#endif /* PROV_EXAMPLE_TRANSPORT_SOFTAP */

// #define MIN(a, b) (((a) < (b)) ? (a) : (b))
// #define MAX(a, b) (((a) > (b)) ? (a) : (b))

// From app_main
void
startOTA(void);
int
app_initiate_firmware_upload(const char *url);

// External from main
extern nvs_handle_t g_nvsHandle;
extern node_persistent_config_t g_persistent;
extern vprintf_like_t g_stdLogFunc;
extern transport_t tr_websockets;

// Extern from webnsocksrv
extern httpd_handle_t g_websocket_srv;

#define TAG __func__

static const char *
web_ui_version(const esp_app_desc_t *appDescr)
{
  static char s_ui_ver[64];
  const char *base = "0.0.0";

  if ((NULL != appDescr) && ('\0' != appDescr->version[0])) {
    base = appDescr->version;
  }

  snprintf(s_ui_ver, sizeof(s_ui_ver), "%s+b%d", base, BUILD_COUNTER);
  return s_ui_ver;
}

// Keep a short in-memory rolling log for the web UI.
#define WEB_LOG_RING_SIZE 200
#define WEB_LOG_LINE_MAX  192

typedef struct {
  uint32_t seq;
  char line[WEB_LOG_LINE_MAX];
} web_log_item_t;

// Allocated from heap at startup to keep static DRAM usage down.
static web_log_item_t *g_web_log_ring = NULL;
static uint32_t g_web_log_seq = 0;
vprintf_like_t g_stdLogFunc   = NULL;
static SemaphoreHandle_t g_web_log_mutex = NULL;
static volatile bool s_web_log_route_in_progress = false;

static int web_log_vprintf(const char *fmt, va_list args);
static void web_log_capture_line(const char *line);
static esp_err_t logs_get_handler(httpd_req_t *req);
static esp_err_t logstream_get_handler(httpd_req_t *req);
static esp_err_t power_get_handler(httpd_req_t *req);
static esp_err_t power_json_get_handler(httpd_req_t *req);
static esp_err_t power_hourly_get_handler(httpd_req_t *req);
static esp_err_t power_months_get_handler(httpd_req_t *req);

// Body of the power page (main/web/power-body.html, embedded by CMake)
extern const char power_body_html_start[] asm("_binary_power_body_html_start");

// Body of the HAN/P1 parser page (main/web/p1-body.html, embedded by CMake)
extern const char p1_body_html_start[] asm("_binary_p1_body_html_start");
static esp_err_t p1_get_handler(httpd_req_t *req);
static esp_err_t p1_json_get_handler(httpd_req_t *req, char *json);
static esp_err_t do_p1_post_handler(httpd_req_t *req);
static esp_err_t do_p1_reset_post_handler(httpd_req_t *req);

// Body of the power sensing page (main/web/psense-body.html, embedded by CMake)
extern const char psense_body_html_start[] asm("_binary_psense_body_html_start");
extern const char txfilter_body_html_start[] asm("_binary_txfilter_body_html_start");
static esp_err_t psense_get_handler(httpd_req_t *req);
static void web_log_hook_init(void);

// Max length a file path can have on storage
#define FILE_PATH_MAX (ESP_VFS_PATH_MAX + CONFIG_SPIFFS_OBJ_NAME_LEN)

// Chunk buffer size
#define CHUNK_BUFSIZE 8192

#define IS_FILE_EXT(filename, ext) (strcasecmp(&filename[strlen(filename) - sizeof(ext) + 1], ext) == 0)

// Prototypes

///////////////////////////////////////////////////////////////////////////////
// web_log_capture_line
//

static void
web_log_capture_line(const char *line)
{
  if ((NULL == line) || ('\0' == *line) || (NULL == g_web_log_mutex) || (NULL == g_web_log_ring)) {
    return;
  }

  if (pdTRUE != xSemaphoreTake(g_web_log_mutex, pdMS_TO_TICKS(5))) {
    return;
  }

  uint32_t seq = ++g_web_log_seq;
  size_t idx   = (size_t) ((seq - 1U) % WEB_LOG_RING_SIZE);
  g_web_log_ring[idx].seq = seq;

  size_t j = 0;
  for (size_t i = 0; (line[i] != '\0') && (j < (WEB_LOG_LINE_MAX - 1)); ++i) {
    char c = line[i];
    if (('\r' == c) || ('\n' == c)) {
      if ((j > 0) && (' ' != g_web_log_ring[idx].line[j - 1])) {
        g_web_log_ring[idx].line[j++] = ' ';
      }
      continue;
    }
    g_web_log_ring[idx].line[j++] = c;
  }
  g_web_log_ring[idx].line[j] = '\0';

  xSemaphoreGive(g_web_log_mutex);
}

///////////////////////////////////////////////////////////////////////////////
// web_log_route_message
//
// Route log message to configured destination based on logType setting
//

static void
web_log_route_message(const char *message)
{
  if (NULL == message || '\0' == message[0]) {
    return;
  }

  // Route based on configured log type
  switch (g_persistent.logType) {
    
    case LOG_TYPE_UDP:
      // Send log message via configured logging destination.
      udpsrv_broadcast_message((const uint8_t *) message,
                               strlen(message),
                               g_persistent.logUrl,
                               g_persistent.logPort);
      break;

    case LOG_TYPE_MQTT:
      // Send log message via MQTT (if enabled)
      if (g_persistent.enableMqtt && strlen(g_persistent.logMqttTopic)) {
        mqtt_log((char *) message);
      }
      break;

    case LOG_TYPE_STD:
    case LOG_TYPE_TCP:
    case LOG_TYPE_HTTP:
    case LOG_TYPE_VSCP:
    case LOG_TYPE_NONE:
    default:
      // These are handled by the default logging mechanism or not used for syslog
      break;
  }
}

///////////////////////////////////////////////////////////////////////////////
// web_log_vprintf
//

static int
web_log_vprintf(const char *fmt, va_list args)
{
  if (NULL != fmt) {
    char line[WEB_LOG_LINE_MAX] = { 0 };
    va_list copy;
    va_copy(copy, args);
    int n = vsnprintf(line, sizeof(line), fmt, copy);
    va_end(copy);

    if (n > 0) {
      web_log_capture_line(line);

      // Prevent recursive routing when transport code itself logs.
      if (!s_web_log_route_in_progress) {
        s_web_log_route_in_progress = true;
        web_log_route_message(line);
        s_web_log_route_in_progress = false;
      }
    }
  }

  if (NULL != g_stdLogFunc) {
    return g_stdLogFunc(fmt, args);
  }

  return vprintf(fmt, args);
}

///////////////////////////////////////////////////////////////////////////////
// web_log_hook_init
//

static void
web_log_hook_init(void)
{
  if (NULL == g_web_log_ring) {
    g_web_log_ring = (web_log_item_t *) calloc(WEB_LOG_RING_SIZE, sizeof(web_log_item_t));
    if (NULL == g_web_log_ring) {
      ESP_LOGW(TAG, "Failed to allocate web log ring (%u bytes)",
               (unsigned) (WEB_LOG_RING_SIZE * sizeof(web_log_item_t)));
    }
  }

  if (NULL == g_web_log_mutex) {
    g_web_log_mutex = xSemaphoreCreateMutex();
  }

  if ((NULL != g_web_log_mutex) && (NULL == g_stdLogFunc)) {
    g_stdLogFunc = esp_log_set_vprintf(web_log_vprintf);
    ESP_LOGI(TAG, "Web log capture enabled");
  }
}

///////////////////////////////////////////////////////////////////////////////
// backup_add_hex_field
//

static void
backup_add_hex_field(cJSON *obj, const char *name, const uint8_t *data, size_t len)
{
  if ((NULL == obj) || (NULL == name) || (NULL == data) || (0 == len)) {
    return;
  }

  char *hex = (char *) calloc((len * 2) + 1, 1);
  if (NULL == hex) {
    return;
  }

  for (size_t i = 0; i < len; i++) {
    sprintf(hex + (i * 2), "%02X", data[i]);
  }

  cJSON_AddStringToObject(obj, name, hex);
  free(hex);
}

static uint32_t
backup_secret_seed(const char *field_name)
{
  uint32_t seed     = 2166136261u;
  const char *fixed = "VSCP-CFG-BACKUP-V1";

  for (size_t i = 0; fixed[i] != '\0'; i++) {
    seed ^= (uint8_t) fixed[i];
    seed *= 16777619u;
  }

  if (NULL != field_name) {
    for (size_t i = 0; field_name[i] != '\0'; i++) {
      seed ^= (uint8_t) field_name[i];
      seed *= 16777619u;
    }
  }

  if (0 == seed) {
    seed = 0x1A2B3C4Du;
  }

  return seed;
}

static uint32_t
backup_secret_next(uint32_t *state)
{
  *state ^= (*state << 13);
  *state ^= (*state >> 17);
  *state ^= (*state << 5);
  return *state;
}

static bool
backup_encrypt_to_hex(const char *field_name, const uint8_t *in, size_t in_len, char *out, size_t out_len)
{
  if ((NULL == in) || (NULL == out)) {
    return false;
  }

  if (out_len < ((in_len * 2) + 5)) {
    return false;
  }

  memcpy(out, "enc:", 4);
  uint32_t st = backup_secret_seed(field_name);

  for (size_t i = 0; i < in_len; i++) {
    uint8_t b = in[i] ^ (uint8_t) (backup_secret_next(&st) & 0xFF);
    sprintf(out + 4 + (i * 2), "%02X", b);
  }

  out[4 + (in_len * 2)] = '\0';
  return true;
}

static bool
backup_decrypt_from_hex(const char *field_name, const char *in, uint8_t *out, size_t out_len, size_t *written)
{
  if ((NULL == field_name) || (NULL == in) || (NULL == out)) {
    return false;
  }

  if (0 != strncmp(in, "enc:", 4)) {
    return false;
  }

  const char *hex = in + 4;
  size_t hex_len  = strlen(hex);
  if ((0 == hex_len) || (0 != (hex_len % 2))) {
    return false;
  }

  size_t need = hex_len / 2;
  if (need > out_len) {
    return false;
  }

  uint32_t st = backup_secret_seed(field_name);
  for (size_t i = 0; i < need; i++) {
    char h1 = hex[i * 2];
    char h2 = hex[(i * 2) + 1];
    if (!isxdigit((unsigned char) h1) || !isxdigit((unsigned char) h2)) {
      return false;
    }

    uint8_t hi = (uint8_t) ((h1 <= '9') ? (h1 - '0') : (10 + (tolower((unsigned char) h1) - 'a')));
    uint8_t lo = (uint8_t) ((h2 <= '9') ? (h2 - '0') : (10 + (tolower((unsigned char) h2) - 'a')));
    uint8_t b  = (uint8_t) ((hi << 4) | lo);
    out[i]     = b ^ (uint8_t) (backup_secret_next(&st) & 0xFF);
  }

  if (NULL != written) {
    *written = need;
  }

  return true;
}

static void
backup_add_encrypted_str_field(cJSON *obj, const char *name, const char *plain)
{
  if ((NULL == obj) || (NULL == name) || (NULL == plain)) {
    return;
  }

  size_t plain_len = strlen(plain);
  if (0 == plain_len) {
    cJSON_AddStringToObject(obj, name, "");
    return;
  }

  size_t out_len = (plain_len * 2) + 5;
  char *enc      = (char *) calloc(out_len, 1);
  if (NULL == enc) {
    cJSON_AddStringToObject(obj, name, "");
    return;
  }

  if (backup_encrypt_to_hex(name, (const uint8_t *) plain, plain_len, enc, out_len)) {
    cJSON_AddStringToObject(obj, name, enc);
  }
  else {
    cJSON_AddStringToObject(obj, name, "");
  }

  free(enc);
}

static void
backup_add_encrypted_blob_field(cJSON *obj, const char *name, const uint8_t *data, size_t data_len)
{
  if ((NULL == obj) || (NULL == name) || (NULL == data)) {
    return;
  }

  size_t out_len = (data_len * 2) + 5;
  char *enc      = (char *) calloc(out_len, 1);
  if (NULL == enc) {
    return;
  }

  if (backup_encrypt_to_hex(name, data, data_len, enc, out_len)) {
    cJSON_AddStringToObject(obj, name, enc);
  }

  free(enc);
}

//-----------------------------------------------------------------------------
//                               Start Basic Auth
//-----------------------------------------------------------------------------

///////////////////////////////////////////////////////////////////////////////
// http_auth_basic
//

static char *
http_auth_basic(const char *username, const char *password)
{
  int out;
  char *user_info = NULL;
  char *digest    = NULL;
  size_t n        = 0;
  asprintf(&user_info, "%s:%s", username, password);
  if (!user_info) {
    ESP_LOGE(TAG, "No enough memory for user information");
    return NULL;
  }
  esp_crypto_base64_encode(NULL, 0, &n, (const unsigned char *) user_info, strlen(user_info));

  /* 6: The length of the "Basic " string
   * n: Number of bytes for a base64 encode format
   * 1: Number of bytes for a reserved which be used to fill zero
   */
  digest = calloc(6 + n + 1, 1);
  if (digest) {
    strcpy(digest, "Basic ");
    esp_crypto_base64_encode((unsigned char *) digest + 6,
                             n,
                             (size_t *) &out,
                             (const unsigned char *) user_info,
                             strlen(user_info));
  }
  free(user_info);
  return digest;
}

///////////////////////////////////////////////////////////////////////////////
// info_get_handler
//
// HTTP GET handler for info page
//

static esp_err_t
info_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  char *temp;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  temp = (char *) calloc(80, 1);
  if (NULL == temp) {
    return ESP_ERR_NO_MEM;
  }

  esp_chip_info_t chip_info;
  esp_chip_info(&chip_info);

  const esp_app_desc_t *appDescr = esp_app_get_description();

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Technical Node Info");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<table style='width:100%%;margin-left: auto; margin-right: auto;'>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // * * * system * * *);
  sprintf(buf, "<tr><td class='infoheader'>System</td><td></td></tr>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<tr style='padding: 25px;'><td class=\"name\">Chip type:</td>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  switch (chip_info.model) {

    case CHIP_ESP32:
      // printf("ESP32\n");
      sprintf(buf, "<td class=\"prop\">ESP32</td></tr>");
      break;

    case CHIP_ESP32S2:
      // printf("ESP32-S2\n");
      sprintf(buf, "<td class=\"prop\">ESP32-S2</td></tr>");
      break;

    case CHIP_ESP32S3:
      // printf("ESP32-S3\n");
      sprintf(buf, "<td class=\"prop\">ESP32-S3</td></tr>");
      break;

    case CHIP_ESP32C3:
      // printf("ESP32-C3\n");
      sprintf(buf, "<td class=\"prop\">ESP32-C3</td></tr>");
      break;

    case CHIP_ESP32H2:
      // printf("ESP32-H2\n");
      sprintf(buf, "<td class=\"prop\">ESP32-H2</td></tr>");
      break;

    case CHIP_ESP32C2:
      // printf("ESP32-C2\n");
      sprintf(buf, "<td class=\"prop\">ESP32-C2</td></tr>");
      break;

    default:
      // printf("Unknown\n");
      sprintf(buf, "<td class=\"prop\">Unknown</td></tr>");
      break;
  }
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<tr><td class=\"name\">Number of cores:</td><td class=\"prop\">%d</td></tr>", chip_info.cores);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // printf("Number of cores: %d \n", chip_info.cores);

  // Chip comm features
  sprintf(temp,
          "%s%s%s%s",
          (chip_info.features & CHIP_FEATURE_WIFI_BGN) ? "WiFi " : "",
          (chip_info.features & CHIP_FEATURE_BT) ? "BT " : "",
          (chip_info.features & CHIP_FEATURE_BLE) ? "BLE " : "",
          (chip_info.features & CHIP_FEATURE_IEEE802154) ? "802.15.4 " : "");
  sprintf(buf, "<tr><td class=\"name\">Chip comm features:</td><td class=\"prop\">%s</td></tr>", temp);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  wifi_country_t country;
  esp_wifi_get_country(&country);
  // printf("Wifi country code: %c%c%c\n", country.cc[0],country.cc[1],country.cc[2]);
  sprintf(buf,
          "<tr><td class=\"name\">Wifi country code:</td><td class=\"prop\">%c%c%c</td></tr>",
          country.cc[0],
          country.cc[1],
          country.cc[2]);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(temp, "%s", (chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "Yes" : "No");
  sprintf(buf, "<tr><td class=\"name\">Embedded flash:</td><td class=\"prop\">%s</td></tr>", temp);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(temp, "%s", (chip_info.features & CHIP_FEATURE_EMB_PSRAM) ? "Yes" : "No");
  sprintf(buf, "<tr><td class=\"name\">Embedded psram:</td><td class=\"prop\">%s</td></tr>", temp);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // sprintf(temp, "%d", chip_info.revision);
  sprintf(buf, "<tr><td class=\"name\">Silicon revision:</td><td class=\"prop\">%d</td></tr>", chip_info.revision);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  uint32_t chipId;
  esp_flash_read_id(NULL, &chipId);
  // printf("Flash chip id: %04lX\n", chipId);
  sprintf(buf, "<tr><td class=\"name\">Flash chip id:</td><td class=\"prop\">%04lX</td></tr>", chipId);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  uint64_t uniqueId;
  esp_flash_read_unique_chip_id(NULL, &uniqueId);
  // printf("Unique flash chip id: %08llX\n", uniqueId);
  sprintf(buf, "<tr><td class=\"name\">Unique flash chip id:</td><td class=\"prop\">%08llX</td></tr>", uniqueId);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  uint32_t sizeFlash;
  esp_flash_get_size(NULL, &sizeFlash);
  sprintf(temp, "%s", (chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "(embedded)" : "(external)");
  // printf("%luMB %s flash\n",
  //        sizeFlash / (1024 * 1024),
  //        (chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "embedded" : "external");
  sprintf(buf,
          "<tr><td class=\"name\">Flash size:</td><td class=\"prop\">%s %lu MB</td></tr>",
          temp,
          sizeFlash / (1024 * 1024));
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // get chip id
  // chipId = String((uint32_t) ESP.getEfuseMac(), HEX);
  // chipId.toUpperCase();
  // printf("Chip id: %s\n", chipId.c_str());

  // printf("esp-idf version: %s\n", esp_get_idf_version());
  sprintf(buf, "<tr><td class=\"name\">esp-idf version:</td><td class=\"prop\">%s</td></tr>", esp_get_idf_version());
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // printf("Free heap size: %lu\n", esp_get_free_heap_size());
  sprintf(buf,
          "<tr><td class=\"name\">Free heap size:</td><td class=\"prop\">%lu kB (%lu)</td></tr>",
          esp_get_free_heap_size() / 1024,
          esp_get_free_heap_size());
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // printf("Min free heap size: %lu\n", esp_get_minimum_free_heap_size());
  sprintf(buf,
          "<tr><td class=\"name\">Min free heap size:</td><td class=\"prop\">%lu kB (%lu)</td></tr>",
          esp_get_minimum_free_heap_size() / 1024,
          esp_get_minimum_free_heap_size());
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // printf("Last reset reson: ");
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:
      sprintf(temp, "Reset due to power-on event.\n");
      break;
    case ESP_RST_EXT:
      sprintf(temp, "Reset by external pin (not applicable for ESP32.\n");
      break;
    case ESP_RST_SW:
      sprintf(temp, "Software reset via esp_restart.\n");
      break;
    case ESP_RST_PANIC:
      sprintf(temp, "Software reset due to exception/panic.\n");
      break;
    case ESP_RST_INT_WDT:
      sprintf(temp, "Reset (software or hardware) due to interrupt watchdog.\n");
      break;
    case ESP_RST_TASK_WDT:
      sprintf(temp, "Reset due to task watchdog.\n");
      break;
    case ESP_RST_WDT:
      sprintf(temp, "Reset due to other watchdogs.\n");
      break;
    case ESP_RST_DEEPSLEEP:
      sprintf(temp, "Reset after exiting deep sleep mode.\n");
      break;
    case ESP_RST_BROWNOUT:
      sprintf(temp, "Brownout reset (software or hardware.\n");
      break;
    case ESP_RST_SDIO:
      sprintf(temp, "Reset over SDIO.\n");
      break;
    case ESP_RST_UNKNOWN:
    default:
      sprintf(temp, "Reset reason can not be determined.\n");
      break;
  }
  sprintf(buf, "<tr><td class=\"name\">Last reset reason:</td><td class=\"prop\">%s</td></tr>", temp);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<tr><td class=\"name\">Number of reboots:</td><td class=\"prop\">%lu</td></tr>", g_persistent.bootCnt);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  char *bufguid = (char *) calloc(50, 1);
  if (NULL != bufguid) {
    vscp_fwhlp_writeGuidToString(bufguid, g_persistent.guid);
    sprintf(buf, "<tr><td class=\"name\">GUID:</td><td class=\"prop\">%s</td></tr>", bufguid);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    free(bufguid);
  }

  // WiFi setup code, so it can be written on a label for a later setup
  char setup_code[NODE_SETUP_CODE_LEN + 1];
  if (ESP_OK == node_setup_code(setup_code, sizeof(setup_code))) {
    sprintf(buf, "<tr><td class=\"name\">WiFi setup code:</td><td class=\"prop\">%s</td></tr>", setup_code);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }

  // Open box alert
  if (g_persistent.obEnable) {
    int ob_mv = -1;
    sprintf(buf,
            "<tr><td class=\"name\">Box:</td><td class=\"prop\">%s</td></tr>",
            openbox_state_str(openbox_status(&ob_mv, NULL, 0)));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }

  // -------------------------------------------------------------------------

  // * * *  Application * * *
  // sprintf(buf, "<tr><td>Application</td><td></td></tr>");
  sprintf(buf, "<tr><td class='infoheader'>Application</td><td></td></tr>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  int64_t time = esp_timer_get_time();
  int64_t seconds = time / 1000000;
  sprintf(buf,
          "<tr><td class=\"name\">Uptime:</td><td class=\"prop\">%lldT%02lld:%02lld:%02lld</td></tr>",
          seconds / (3600 * 24),
          (seconds % (3600 * 24)) / 3600,
          (seconds % 3600) / 60,
          seconds % 60);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  if (NULL != appDescr) {
    // sprintf(temp,"%s",appDescr->project_name);
    sprintf(buf, "<tr><td class=\"name\">Application:</td><td class=\"prop\">%s</td></tr>", appDescr->project_name);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    // sprintf(temp,"Application ver: %s\n",appDescr->version);
        sprintf(buf,
          "<tr><td class=\"name\">Application ver:</td><td class=\"prop\">%s</td></tr>",
          web_ui_version(appDescr));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    // sprintf(temp,"Application ver: %s %s\n",appDescr->date,appDescr->time);
    sprintf(buf,
            "<tr><td class=\"name\">Compile time:</td><td class=\"prop\">%s %s</td></tr>",
            appDescr->date,
            appDescr->time);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    // sprintf(temp,"idf ver: %s\n",appDescr->idf_ver);
    sprintf(buf, "<tr><td class=\"name\">Compiled w/ idf ver:</td><td class=\"prop\">%s</td></tr>", appDescr->idf_ver);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }

  // * * *  Events * * *
  sprintf(buf, "<tr><td class='infoheader'>Events</td><td></td></tr>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Messages Sent
  sprintf(buf,
          "<tr><td class=\"name\">Messages Sent:</td><td class=\"prop\">%u</td></tr>",
          (unsigned int) g_persistent.nSent);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Messages Received
  sprintf(buf,
          "<tr><td class=\"name\">Messages Received:</td><td class=\"prop\">%u</td></tr>",
          (unsigned int) g_persistent.nRecv);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Total Errors
  sprintf(buf,
          "<tr><td class=\"name\">Total Errors:</td><td class=\"prop\">%u</td></tr>",
          (unsigned int) g_persistent.nErr);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Last Error Code
  sprintf(buf,
          "<tr><td class=\"name\">Last Error Code:</td><td class=\"prop\">0x%08X</td></tr>",
          (unsigned int) g_persistent.lastError);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // * * *  Connection * * *
  sprintf(buf, "<tr><td class='infoheader'>Connection</td><td></td></tr>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  wifi_mode_t mode;
  esp_wifi_get_mode(&mode);
  switch (mode) {

    case WIFI_MODE_STA:
      sprintf(temp, "STA\n");
      break;

    case WIFI_MODE_AP:
      sprintf(temp, "AP\n");
      break;

    case WIFI_MODE_APSTA:
      sprintf(temp, "APSTA\n");
      break;

    case WIFI_MODE_NULL:
    default:
      sprintf(temp, "unknown\n");
      break;
  };
  // sprintf(temp,"Wifi mode: ");
  sprintf(buf, "<tr><td class=\"name\">Wifi mode:</td><td class=\"prop\">%s</td></tr>", temp);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  wifi_sta_list_t sta;
  esp_wifi_ap_get_sta_list(&sta);
  // printf("Stations: %d\n",sta.num);
  sprintf(buf, "<tr><td class=\"name\">Stations:</td><td class=\"prop\">%d</td></tr>", sta.num);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  wifi_ap_record_t ap_info;
  esp_wifi_sta_get_ap_info(&ap_info);
  // printf("bssid: " MACSTR "\n", MAC2STR(ap_info.bssid));
  sprintf(buf, "<tr><td class=\"name\">bssid:</td><td class=\"prop\">" MACSTR "</td></tr>", MAC2STR(ap_info.bssid));
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // printf("ssid: %s\n", ap_info.ssid);
  sprintf(buf, "<tr><td class=\"name\">ssid:</td><td class=\"prop\">%s</td></tr>", ap_info.ssid);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // printf("channel: %d (%d)\n", ap_info.primary, ap_info.second);
  sprintf(buf,
          "<tr><td class=\"name\">channel:</td><td class=\"prop\">%d (%d)</td></tr>",
          ap_info.primary,
          ap_info.second);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // printf("signal strength: %d\n", ap_info.rssi);
  if (ap_info.rssi > -30) {
    sprintf(temp, "Perfect");
  }
  else if (ap_info.rssi > -50) {
    sprintf(temp, "Excellent");
  }
  else if (ap_info.rssi > -60) {
    sprintf(temp, "Good");
  }
  else if (ap_info.rssi > -67) {
    sprintf(temp, "Limited");
  }
  else if (ap_info.rssi > -70) {
    sprintf(temp, "Poor");
  }
  else if (ap_info.rssi > -80) {
    sprintf(temp, "Unstable");
  }
  else {
    sprintf(temp, "Unusable");
  }

  sprintf(buf,
          "<tr><td class=\"name\">signal strength:</td><td class=\"prop\">%d dBm ( %d%% = %s)</td></tr>",
          ap_info.rssi,
          (2 * (ap_info.rssi + 100)),
          temp);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // printf("Mode: 11%s%s%s %s %s",
  //           ap_info.phy_11b ? "b" : "",
  //           ap_info.phy_11g ? "g" : "",
  //           ap_info.phy_11n ? "n" : "",
  //           ap_info.phy_lr ? "lr" : "",
  //           ap_info.wps ? "wps" : "");
  // printf("\nAuth mode of AP: ");
  switch (ap_info.authmode) {

    case WIFI_AUTH_OPEN:
      sprintf(temp, "open\n");
      break;

    case WIFI_AUTH_WEP:
      sprintf(temp, "wep\n");
      break;

    case WIFI_AUTH_WPA_PSK:
      sprintf(temp, "wpa-psk\n");
      break;

    case WIFI_AUTH_WPA2_PSK:
      sprintf(temp, "wpa2-psk\n");
      break;

    case WIFI_AUTH_WPA_WPA2_PSK:
      sprintf(temp, "wpa-wpa2-psk\n");
      break;

    case WIFI_AUTH_WPA2_ENTERPRISE:
      sprintf(temp, "wpa2-enterprise\n");
      break;

    case WIFI_AUTH_WPA3_PSK:
      sprintf(temp, "wpa3-psk\n");
      break;

    case WIFI_AUTH_WPA2_WPA3_PSK:
      sprintf(temp, "wpa2-wpa3-psk\n");
      break;

    case WIFI_AUTH_WAPI_PSK:
      sprintf(temp, "wpa2-wapi-psk\n");
      break;

    case WIFI_AUTH_OWE:
      sprintf(temp, "wpa2-wapi-psk\n");
      break;

    default:
      sprintf(temp, "unknown\n");
      break;
  }

  sprintf(buf, "<tr><td class=\"name\">Auth mode of AP:</td><td class=\"prop\">%s</td></tr>", temp);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  uint8_t mac[6];
  esp_wifi_get_mac(ESP_MAC_WIFI_STA, mac);
  // printf("Wifi STA MAC address: " MACSTR "\n", MAC2STR(mac));
  sprintf(buf,
          "<tr><td class=\"name\">Wifi STA MAC address:</td><td class=\"prop\">" MACSTR "</td></tr>",
          MAC2STR(mac));
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  esp_wifi_get_mac(ESP_MAC_WIFI_SOFTAP, mac);
  // printf("Wifi SOFTAP MAC address: " MACSTR "\n", MAC2STR(mac));
  sprintf(buf,
          "<tr><td class=\"name\">Wifi SOFTAP MAC address:</td><td class=\"prop\">" MACSTR "</td></tr>",
          MAC2STR(mac));
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  esp_netif_t *netif = NULL;
  netif              = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
  esp_netif_ip_info_t ifinfo;
  if (NULL != netif) {
    esp_netif_get_ip_info(netif, &ifinfo);
    // printf("IP address (wifi): " IPSTR "\n", IP2STR(&ifinfo.ip));
    sprintf(buf,
            "<tr><td class=\"name\">IP address (wifi):</td><td class=\"prop\">" IPSTR "</td></tr>",
            IP2STR(&ifinfo.ip));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    // printf("Subnet Mask: " IPSTR "\n", IP2STR(&ifinfo.netmask));
    sprintf(buf,
            "<tr><td class=\"name\">Subnet Mask:</td><td class=\"prop\">" IPSTR "</td></tr>",
            IP2STR(&ifinfo.netmask));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    // printf("Gateway: " IPSTR "\n", IP2STR(&ifinfo.gw));
    sprintf(buf, "<tr><td class=\"name\">Gateway:</td><td class=\"prop\">" IPSTR "</td></tr>", IP2STR(&ifinfo.gw));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    esp_netif_dns_info_t dns;
    esp_netif_get_dns_info(netif, ESP_NETIF_DNS_MAIN, &dns);
    // printf("DNS DNS Server1: " IPSTR "\n", IP2STR(&dns.ip.u_addr.ip4));
    sprintf(buf,
            "<tr><td class=\"name\">DNS Server1:</td><td class=\"prop\">" IPSTR "</td></tr>",
            IP2STR(&dns.ip.u_addr.ip4));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    esp_netif_get_dns_info(netif, ESP_NETIF_DNS_BACKUP, &dns);

    // printf("DNS Server2: " IPSTR "\n", IP2STR(&dns.ip.u_addr.ip4));
    sprintf(buf,
            "<tr><td class=\"name\">DNS Server2:</td><td class=\"prop\">" IPSTR "</td></tr>",
            IP2STR(&dns.ip.u_addr.ip4));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }

  sprintf(buf, "</table>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);
  free(temp);

  return ESP_OK;
}

// URI handler for getting uploaded files
httpd_uri_t info = { .uri = "/info", .method = HTTP_GET, .handler = info_get_handler, .user_ctx = NULL };

///////////////////////////////////////////////////////////////////////////////
// reset_get_handler
//
// HTTP GET handler for reset of machine
//

static esp_err_t
reset_get_handler(httpd_req_t *req)
{
  const char *resp_str = "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"2;url=index.html\" "
                         "/></head><body><h1>The system is restarting...</h1></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  // Let content render
  vTaskDelay(2000 / portTICK_PERIOD_MS);

  // esp_wifi_disconnect();
  // vTaskDelay(2000 / portTICK_PERIOD_MS);
  esp_restart();
  return ESP_OK;
}

httpd_uri_t reset = { .uri = "/reset", .method = HTTP_GET, .handler = reset_get_handler, .user_ctx = NULL };

///////////////////////////////////////////////////////////////////////////////
// upgrade_get_handler
//
// HTTP GET handler for update of firmware
//

static esp_err_t
send_restart_info_page(httpd_req_t *req, const char *message)
{
  httpd_resp_sendstr_chunk(req, "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"2;url=index.html\" /><style>");
  httpd_resp_sendstr_chunk(req, WEBPAGE_STYLE_CSS);
  httpd_resp_sendstr_chunk(req,
                           "</style></head><body><div style='text-align:left;display:inline-block;color:#eaeaea;min-width:340px;max-width:600px;'>"
                           "<div style='text-align:center;color:#eaeaea;'><h3>");
  httpd_resp_sendstr_chunk(req, g_persistent.nodeName);
  httpd_resp_sendstr_chunk(req,
                           "</h3></div><div style='text-align:center;color:#f7f1a6;'><h4>");
  httpd_resp_sendstr_chunk(req, message);
  httpd_resp_sendstr_chunk(
    req,
    "</h4></div><p class=\"prop\" style='text-align:center;'>The page will reconnect automatically after the restart.</p></div></body></html>");

  return httpd_resp_sendstr_chunk(req, NULL);
}
// - Server upgrade
// - Local upgrade
//

static esp_err_t
upgrade_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  char *temp;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  temp = (char *) calloc(80, 1);
  if (NULL == temp) {
    return ESP_ERR_NO_MEM;
  }

  esp_chip_info_t chip_info;
  esp_chip_info(&chip_info);

  const esp_app_desc_t *appDescr = esp_app_get_description();

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Upgrade firmware");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<h3>Upgrade from web server</h3>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/upgrdsrv' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "OTA URL:<input type=\"text\"  id=\"url\" name=\"url\" value=\"%s\" >", DEFAULT_APP_OTA_URL);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\" >Start Upgrade</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // ----- Local -----

  sprintf(buf,
          "<h3>Upgrade from local file</h3><div> <span style=\"color:red;font-family:verdana;font-size:300%%;\" "
          "id=\"progress\" /></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><fform id=but3 class=\"button\" action='/upgrdlocal' method='post'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<label for=\"otafile\">OTA firmware file:</label><input type=\"file\" id=\"otafile\" name=\"otafile\" />");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<button class=\"bgrn bgrn:hover\" id=\"upload\" onclick=\"startUpload();\">Start "
          "Upgrade</button></fieldset></fform></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);
  free(temp);

  return ESP_OK;
}

// httpd_uri_t upgrade = { .uri = "/upgrade", .method = HTTP_GET, .handler = upgrade_get_handler, .user_ctx = NULL };

///////////////////////////////////////////////////////////////////////////////
// upgrdsrv_get_handler
//

static esp_err_t
upgrdsrv_get_handler(httpd_req_t *req)
{
  esp_err_t ret;
  char *buf = NULL;
  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_url_query_len(req) + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    if (httpd_req_get_url_query_str(req, req_buf, req_buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", req_buf);
      char *param = (char *) malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        free(req_buf);
        free(buf);
        return ESP_ERR_NO_MEM;
      }

      // URL
      if (ESP_OK == (ret = httpd_query_key_value(req_buf, "url", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => url=%s", param);
      }
      else {
        ESP_LOGE(TAG, "Error getting url => rv=%d", ret);
      }

      free(param);
    }

    free(req_buf);
  }

  free(buf);

  const char *resp_str = "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"10;url=index.html\" "
                         "/></head><body><h1>Firmware upgrade in progress...</h1></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  // Let content render
  vTaskDelay(2000 / portTICK_PERIOD_MS);

  printf("Start OTA\n");

  // Start the OTA task
  startOTA();

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// upgrdlocal_post_handler
//
// Handle OTA file upload
// https://github.com/Jeija/esp32-softap-ota
//

esp_err_t
upgrdlocal_post_handler(httpd_req_t *req)
{
  char buf[1000];
  esp_ota_handle_t ota_handle;
  int remaining = req->content_len;

  const esp_partition_t *ota_partition = esp_ota_get_next_update_partition(NULL);
  ESP_ERROR_CHECK(esp_ota_begin(ota_partition, OTA_SIZE_UNKNOWN, &ota_handle));

  while (remaining > 0) {

    ESP_LOGD(TAG, "OTA remaining %d", remaining);

    int recv_len = httpd_req_recv(req, buf, MIN(remaining, sizeof(buf)));

    // Timeout Error: Just retry
    if (recv_len == HTTPD_SOCK_ERR_TIMEOUT) {
      continue;
    }
    else if (recv_len <= 0) {
      // Serious Error: Abort OTA
      ESP_LOGE(TAG, "OTA aborted due to protocol error");
      httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Protocol Error");
      return ESP_FAIL;
    }

    // Successful Upload: Flash firmware chunk
    if (esp_ota_write(ota_handle, (const void *) buf, recv_len) != ESP_OK) {
      ESP_LOGE(TAG, "OTA aborted due to flash error");
      httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Flash Error");
      return ESP_FAIL;
    }

    remaining -= recv_len;
  }

  // Validate and switch to new OTA image and reboot
  if (esp_ota_end(ota_handle) != ESP_OK || esp_ota_set_boot_partition(ota_partition) != ESP_OK) {
    ESP_LOGE(TAG, "OTA failed due to image activation error");
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Validation / Activation Error");
    return ESP_FAIL;
  }

  ESP_LOGD(TAG, "OTA finished");

  // httpd_resp_sendstr(req, "Firmware update complete, rebooting now!\n");
  const char *resp_str = "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"2;url=index.html\" "
                         "/></head><body><h1>Firmware update complete, rebooting now!...</h1></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  // Let content render
  vTaskDelay(500 / portTICK_PERIOD_MS);
  esp_restart();

  return ESP_OK;
}

static const httpd_uri_t upgrdlocal = { .uri      = "/upgrdlocal",
                                        .method   = HTTP_POST,
                                        .handler  = upgrdlocal_post_handler,
                                        .user_ctx = NULL };

///////////////////////////////////////////////////////////////////////////////
// upgrdsibling_get_handler
//
static esp_err_t
upgrdsibling_get_handler(httpd_req_t *req)
{
  esp_err_t ret;
  char *buf = NULL;
  char *req_buf;
  size_t req_buf_len;
  char url[DEFAULT_APP_OTA_URL_MAX_SIZE];

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_url_query_len(req) + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    if (httpd_req_get_url_query_str(req, req_buf, req_buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", req_buf);
      char *param = (char *) malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        free(req_buf);
        free(buf);
        return ESP_ERR_NO_MEM;
      }

      // URL
      if (ESP_OK == (ret = httpd_query_key_value(req_buf, "url", param, WEBPAGE_PARAM_SIZE))) {

        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(req_buf);
          free(buf);
          return ESP_ERR_NO_MEM;
        }

        memset(url, 0, DEFAULT_APP_OTA_URL_MAX_SIZE);
        strncpy(url, pdecoded, MIN(strlen(pdecoded), (DEFAULT_APP_OTA_URL_MAX_SIZE - 1)));

        ESP_LOGD(TAG, "Found query parameter => url=%s", url);

        free(pdecoded);
      }
      else {
        ESP_LOGE(TAG, "Error getting url => rv=%d", ret);
      }

      free(param);
    }

    free(req_buf);
  }

  free(buf);

  const char *resp_str = "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"10;url=index.html\" "
                         "/></head><body><h1>Firmware upgrade of sibling in progress...</h1></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  // Let content render
  vTaskDelay(2000 / portTICK_PERIOD_MS);

  printf("Start OTA update of beta/gamma node(s)  url=%s\n", url);

  // Start the OTA task

  ret = app_initiate_firmware_upload(url);
  if (ESP_OK != ret) {
    ESP_LOGE(TAG, "Initiation of sibling firmware upload failed ret=%x", ret);
    return ret;
  }

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// upgrdlocal_post_handler
//
// Handle OTA file upload
// https://github.com/Jeija/esp32-softap-ota
//

esp_err_t
upgrdSiblingslocal_post_handler(httpd_req_t *req)
{
  char buf[1000];
  uint8_t sha_256[32] = { 0 };
  esp_ota_handle_t ota_handle;
  int remaining = req->content_len;

  const esp_partition_t *ota_partition = esp_ota_get_next_update_partition(NULL);
  ESP_ERROR_CHECK(esp_ota_begin(ota_partition, OTA_SIZE_UNKNOWN, &ota_handle));

  while (remaining > 0) {

    ESP_LOGD(TAG, "OTA remaining %d", remaining);

    taskYIELD();

    int recv_len = httpd_req_recv(req, buf, MIN(remaining, sizeof(buf)));

    // Timeout Error: Just retry
    if (recv_len == HTTPD_SOCK_ERR_TIMEOUT) {
      continue;
    }
    else if (recv_len <= 0) {
      // Serious Error: Abort OTA
      ESP_LOGE(TAG, "OTA aborted due to protocol error");
      httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Protocol Error");
      return ESP_FAIL;
    }

    // Successful Upload: Flash firmware chunk
    if (esp_ota_write(ota_handle, (const void *) buf, recv_len) != ESP_OK) {
      ESP_LOGE(TAG, "OTA aborted due to flash error");
      httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Flash Error");
      return ESP_FAIL;
    }

    remaining -= recv_len;
  }

  // Validate and switch to new OTA image and reboot
  if (esp_ota_end(ota_handle) != ESP_OK /*|| esp_ota_set_boot_partition(ota_partition) != ESP_OK*/) {
    ESP_LOGE(TAG, "OTA failed due to image activation error");
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Validation / Activation Error");
    return ESP_FAIL;
  }

  ESP_LOGD(TAG, "Send OTA to sibling(s)");

  esp_partition_get_sha256(ota_partition, sha_256);

  // Send new firmware to clients
  // app_firmware_send(req->content_len, sha_256);

  ESP_LOGD(TAG, "Images sent to sibling(s)");

  // httpd_resp_sendstr(req, "Firmware update complete, rebooting now!\n");
  const char *resp_str = "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"2;url=index.html\" "
                         "/></head><body><h1>Firmware update complete, rebooting now!...</h1></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

static const httpd_uri_t upgrdsiblinglocal = { .uri      = "/upgrdSiblingLocal",
                                               .method   = HTTP_POST,
                                               .handler  = upgrdSiblingslocal_post_handler,
                                               .user_ctx = NULL };

///////////////////////////////////////////////////////////////////////////////
// hello_get_handler
//
// Copies the full path into destination buffer and returns
// pointer to path (skipping the preceding base path)
//

static const char *
get_path_from_uri(char *dest, const char *base_path, const char *uri, size_t destsize)
{
  const size_t base_pathlen = strlen(base_path);
  size_t pathlen            = strlen(uri);

  const char *quest = strchr(uri, '?');
  if (quest) {
    pathlen = MIN(pathlen, quest - uri);
  }
  const char *hash = strchr(uri, '#');
  if (hash) {
    pathlen = MIN(pathlen, hash - uri);
  }

  if (base_pathlen + pathlen + 1 > destsize) {
    // Full path string won't fit into destination buffer
    return NULL;
  }

  // Construct full path (base + path)
  strcpy(dest, base_path);
  strlcpy(dest + base_pathlen, uri, pathlen + 1);

  // Return pointer to path, skipping the base
  return dest + base_pathlen;
}

///////////////////////////////////////////////////////////////////////////////
// hello_get_handler
//
// An HTTP GET handler
//

static esp_err_t
hello_get_handler(httpd_req_t *req)
{
  char *buf;
  size_t buf_len;

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", buf, buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", buf);
    }
    free(buf);
  }

  buf_len = httpd_req_get_hdr_value_len(req, "Test-Header-2") + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    if (NULL == buf) {
      return ESP_ERR_NO_MEM;
    }
    if (httpd_req_get_hdr_value_str(req, "Test-Header-2", buf, buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Test-Header-2: %s", buf);
    }
    free(buf);
  }

  buf_len = httpd_req_get_hdr_value_len(req, "Test-Header-1") + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    if (httpd_req_get_hdr_value_str(req, "Test-Header-1", buf, buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Test-Header-1: %s", buf);
    }
    free(buf);
  }

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    if (NULL == buf) {
      return ESP_ERR_NO_MEM;
    }
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char param[32];
      // Get value of expected key from query string
      if (httpd_query_key_value(buf, "query1", param, sizeof(param)) == ESP_OK) {
        ESP_LOGD(TAG, "Found URL query parameter => query1=%s", param);
      }
      if (httpd_query_key_value(buf, "query3", param, sizeof(param)) == ESP_OK) {
        ESP_LOGD(TAG, "Found URL query parameter => query3=%s", param);
      }
      if (httpd_query_key_value(buf, "query2", param, sizeof(param)) == ESP_OK) {
        ESP_LOGD(TAG, "Found URL query parameter => query2=%s", param);
      }
    }
    free(buf);
  }

  // Set some custom headers
  httpd_resp_set_hdr(req, "Custom-Header-1", "Custom-Value-1");
  httpd_resp_set_hdr(req, "Custom-Header-2", "Custom-Value-2");

  // Send response with custom headers and body set as the
  // string passed in user context
  const char *resp_str = "Be Hungry - Stay Foolish!"; //(const char *) req->user_ctx;
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  // After sending the HTTP response the old HTTP request
  // headers are lost. Check if HTTP request headers can be read now.
  if (httpd_req_get_hdr_value_len(req, "Host") == 0) {
    ESP_LOGD(TAG, "Request headers lost");
  }

  return ESP_OK;
}

static const httpd_uri_t hello = { .uri     = "/hello",
                                   .method  = HTTP_GET,
                                   .handler = hello_get_handler,
                                   // Let's pass response string in user
                                   // context to demonstrate it's usage
                                   .user_ctx = "Be Hungry - Stay Foolish!" };

///////////////////////////////////////////////////////////////////////////////
// mainpg_get_handler
//
// Mainpage for web interface
//

static esp_err_t
mainpg_get_handler(httpd_req_t *req)
{
  char *buf;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Main Page");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but1 class=\"button\" action='config' method='get'><button>Configuration</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but1p class=\"button\" action='/power' method='get'><button class=\"bgrn\">Power "
          "Meter</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but2 class=\"button\" action='info' method='get'><button>Node Information</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    sprintf(buf,
        "<p><form id=but2b class=\"button\" action='/logs' method='get'><button>Live Logs</button></form></p>");
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but3 class=\"button\" action='upgrade' method='get'><button>Firmware "
          "Upgrade</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but5 class=\"button\" action='reset' method='get'><button name='rst' class='button "
          "bred'>Restart</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_END_TEMPLATE_NO_RETURN, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// logs_get_handler
//
// Web page that displays device logs in near real-time.
//

static esp_err_t
logs_get_handler(httpd_req_t *req)
{
  char *buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  const esp_app_desc_t *appDescr = esp_app_get_description();

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Live Log Console");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p style='font-size:0.95rem;color:#ddd;'>"
          "Streaming firmware log output from this node in real time."
          "</p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<fieldset><legend>Log Stream</legend>"
          "<div style='display:flex;gap:8px;margin-bottom:8px'>"
          "<button id='btnPause' type='button'>Pause</button>"
          "<button id='btnClear' type='button'>Clear</button>"
          "</div>"
          "<div id='logbox' style='height:360px;overflow:auto;background:#101110;color:#8df186;"
          "font-family:monospace;padding:6px;white-space:pre-wrap;border:1px solid #2f3a2f'></div>"
          "</fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<script>"
          "(function(){"
          "var since=0;var paused=false;"
          "function el(id){return document.getElementById(id);}"
          "function addLine(s){var t=el('logbox');if(!t)return;"
          "var d=document.createElement('div');d.textContent=s;t.appendChild(d);"
          "while(t.childNodes.length>800){t.removeChild(t.firstChild);}"
          "t.scrollTop=t.scrollHeight;}"
          "el('btnPause').onclick=function(){paused=!paused;this.textContent=paused?'Resume':'Pause';};"
          "el('btnClear').onclick=function(){var t=el('logbox');if(t){t.textContent='';}};"
          "function poll(){"
          "if(paused){setTimeout(poll,400);return;}"
          "fetch('/logstream?since='+since,{method:'GET'})"
          ".then(function(r){return r.text();})"
          ".then(function(txt){"
          "if(!txt){setTimeout(poll,350);return;}"
          "var lines=txt.split('\\n');"
          "for(var i=0;i<lines.length;i++){"
          "if(lines[i].indexOf('NEXT ')==0){since=parseInt(lines[i].substring(5),10)||since;}"
          "else if(lines[i].length){addLine(lines[i]);}"
          "}"
          "setTimeout(poll,120);"
          "})"
          ".catch(function(e){addLine('logstream error: '+e);setTimeout(poll,700);});"
          "}"
          "poll();"
          "})();"
          "</script>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);
  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// logstream_get_handler
//

static esp_err_t
logstream_get_handler(httpd_req_t *req)
{
  char qbuf[64] = { 0 };
  char sval[20] = { 0 };
  uint32_t since = 0;

  if ((httpd_req_get_url_query_len(req) > 0) &&
      (ESP_OK == httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf))) &&
      (ESP_OK == httpd_query_key_value(qbuf, "since", sval, sizeof(sval)))) {
    since = (uint32_t) strtoul(sval, NULL, 10);
  }

  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  httpd_resp_set_hdr(req, "Pragma", "no-cache");

  if ((NULL == g_web_log_mutex) || (NULL == g_web_log_ring)) {
    httpd_resp_sendstr(req, "NEXT 0\n");
    return ESP_OK;
  }

  if (pdTRUE != xSemaphoreTake(g_web_log_mutex, pdMS_TO_TICKS(50))) {
    httpd_resp_sendstr(req, "NEXT 0\n");
    return ESP_OK;
  }

  uint32_t cur = g_web_log_seq;
  uint32_t first_available = (cur > WEB_LOG_RING_SIZE) ? (cur - WEB_LOG_RING_SIZE + 1U) : 1U;
  uint32_t start = since + 1U;
  if (start < first_available) {
    start = first_available;
  }

  char hdr[32] = { 0 };
  snprintf(hdr, sizeof(hdr), "NEXT %lu\n", (unsigned long) cur);
  httpd_resp_send_chunk(req, hdr, HTTPD_RESP_USE_STRLEN);

  for (uint32_t seq = start; seq <= cur; ++seq) {
    size_t idx = (size_t) ((seq - 1U) % WEB_LOG_RING_SIZE);
    if (g_web_log_ring[idx].seq != seq) {
      continue;
    }

    if ('\0' == g_web_log_ring[idx].line[0]) {
      continue;
    }

    httpd_resp_send_chunk(req, g_web_log_ring[idx].line, HTTPD_RESP_USE_STRLEN);
    httpd_resp_send_chunk(req, "\n", 1);
  }

  xSemaphoreGive(g_web_log_mutex);

  httpd_resp_send_chunk(req, NULL, 0);
  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// power_get_handler
//
// Power meter page. Readings are fetched by the page from /power.json.
//

static esp_err_t
power_get_handler(httpd_req_t *req)
{
  char *buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  const esp_app_desc_t *appDescr = esp_app_get_description();

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Power Meter");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Embedded text file is nul terminated
  httpd_resp_send_chunk(req, power_body_html_start, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);
  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// power_json_get_handler
//
// Latest meter readings as JSON, see power_data_to_json() in powerdata.h
//

static esp_err_t
power_json_get_handler(httpd_req_t *req)
{
  char buf[1024];

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");

  if (power_data_to_json(buf, sizeof(buf)) < 0) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Power data does not fit buffer");
    return ESP_FAIL;
  }

  return httpd_resp_sendstr(req, buf);
}

///////////////////////////////////////////////////////////////////////////////
// power_hourly_get_handler
//
// Hourly import energy history as JSON, see power_hourly_to_json() in powerdata.h
//

static esp_err_t
power_hourly_get_handler(httpd_req_t *req)
{
  char *buf = (char *) malloc(2048);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");

  esp_err_t rv;
  if (power_hourly_to_json(buf, 2048) < 0) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Hourly data does not fit buffer");
    rv = ESP_FAIL;
  }
  else {
    rv = httpd_resp_sendstr(req, buf);
  }

  free(buf);
  return rv;
}

///////////////////////////////////////////////////////////////////////////////
// power_months_get_handler
//
// Monthly import energy as JSON, see energy_hist_to_json() in energyhist.h
//

#define POWER_MONTHS_BUFSIZE ENERGY_HIST_JSON_SIZE

static esp_err_t
power_months_get_handler(httpd_req_t *req)
{
  char *buf = (char *) malloc(POWER_MONTHS_BUFSIZE);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");

  esp_err_t rv;
  if (energy_hist_to_json(buf, POWER_MONTHS_BUFSIZE) < 0) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Monthly data does not fit buffer");
    rv = ESP_FAIL;
  }
  else {
    rv = httpd_resp_sendstr(req, buf);
  }

  free(buf);
  return rv;
}

///////////////////////////////////////////////////////////////////////////////
// p1_get_handler
//
// HAN/P1 parser status and configuration page
//

static esp_err_t
p1_get_handler(httpd_req_t *req)
{
  char *buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  const esp_app_desc_t *appDescr = esp_app_get_description();

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "HAN P1 Parser");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, p1_body_html_start, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);
  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// p1_json_get_handler
//
// Send a JSON text. Takes ownership of json (freed here) unless it is the
// static default configuration.
//

static esp_err_t
p1_json_get_handler(httpd_req_t *req, char *json)
{
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");

  if (NULL == json) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    return ESP_FAIL;
  }

  esp_err_t rv = httpd_resp_sendstr(req, json);
  if (json != han_get_default_config()) {
    free(json);
  }
  return rv;
}

// Send {"ok":true} or {"ok":false,"error":"..."}
static esp_err_t
p1_send_result(httpd_req_t *req, const char *error)
{
  httpd_resp_set_type(req, "application/json");
  cJSON *root = cJSON_CreateObject();
  cJSON_AddBoolToObject(root, "ok", (NULL == error));
  if (NULL != error) {
    httpd_resp_set_status(req, HTTPD_400);
    cJSON_AddStringToObject(root, "error", error);
  }
  char *json   = cJSON_PrintUnformatted(root);
  esp_err_t rv = httpd_resp_sendstr(req, (NULL != json) ? json : "{\"ok\":false}");
  free(json);
  cJSON_Delete(root);
  return rv;
}

///////////////////////////////////////////////////////////////////////////////
// do_p1_post_handler
//
// Save a new parser configuration (JSON body)
//

static esp_err_t
do_p1_post_handler(httpd_req_t *req)
{
  if ((req->content_len <= 0) || (req->content_len > HAN_CONFIG_MAX)) {
    return p1_send_result(req, "Configuration is empty or too large");
  }

  char *json = (char *) calloc(req->content_len + 1, 1);
  if (NULL == json) {
    return p1_send_result(req, "Out of memory");
  }

  int remaining = req->content_len;
  int offset    = 0;
  while (remaining > 0) {
    int recv_len = httpd_req_recv(req, json + offset, MIN(remaining, 1024));
    if (HTTPD_SOCK_ERR_TIMEOUT == recv_len) {
      continue;
    }
    if (recv_len <= 0) {
      free(json);
      return p1_send_result(req, "Failed to receive configuration");
    }
    remaining -= recv_len;
    offset += recv_len;
  }
  json[offset] = '\0';

  char err[160];
  esp_err_t rv = han_set_config(json, err, sizeof(err));
  free(json);
  return p1_send_result(req, (ESP_OK == rv) ? NULL : err);
}

///////////////////////////////////////////////////////////////////////////////
// do_p1_reset_post_handler
//
// Remove the stored parser configuration (built in default is used)
//

static esp_err_t
do_p1_reset_post_handler(httpd_req_t *req)
{
  char discard[64];
  int remaining = req->content_len;
  while (remaining > 0) {
    int n = httpd_req_recv(req, discard, MIN(remaining, (int) sizeof(discard)));
    if (n <= 0) {
      break;
    }
    remaining -= n;
  }
  return p1_send_result(req, (ESP_OK == han_reset_config()) ? NULL : "Failed to load the defaults");
}

static const httpd_uri_t p1post = { .uri      = "/docfgp1",
                                    .method   = HTTP_POST,
                                    .handler  = do_p1_post_handler,
                                    .user_ctx = NULL };

static const httpd_uri_t p1resetpost = { .uri      = "/docfgp1reset",
                                         .method   = HTTP_POST,
                                         .handler  = do_p1_reset_post_handler,
                                         .user_ctx = NULL };

///////////////////////////////////////////////////////////////////////////////
// Power sensing
//

// Check basic authentication on a POST request (the GET pages are checked in
// default_get_handler). Sends 401 and returns false if not authorized.
static bool
psense_authorized(httpd_req_t *req)
{
  bool ok    = false;
  size_t len = httpd_req_get_hdr_value_len(req, "Authorization") + 1;
  if (len > 1) {
    char *hdr  = (char *) calloc(len, 1);
    char *cred = http_auth_basic(g_persistent.webUser, g_persistent.webPassword);
    if ((NULL != hdr) && (NULL != cred) && (ESP_OK == httpd_req_get_hdr_value_str(req, "Authorization", hdr, len))) {
      ok = secure_str_equal(cred, hdr, len);
    }
    free(hdr);
    free(cred);
  }
  if (!ok) {
    httpd_resp_set_status(req, HTTPD_401);
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"Alpha\"");
    httpd_resp_send(req, NULL, 0);
  }
  return ok;
}

// Receive a JSON request body of at most max bytes. Caller frees. NULL on error
// (error text in err).
static char *
psense_recv_body(httpd_req_t *req, size_t max, const char **err)
{
  if ((req->content_len <= 0) || (req->content_len > max)) {
    *err = "Request is empty or too large";
    return NULL;
  }
  char *body = (char *) calloc(req->content_len + 1, 1);
  if (NULL == body) {
    *err = "Out of memory";
    return NULL;
  }
  size_t offset = 0;
  while (offset < req->content_len) {
    int n = httpd_req_recv(req, body + offset, MIN(req->content_len - offset, 1024));
    if (HTTPD_SOCK_ERR_TIMEOUT == n) {
      continue;
    }
    if (n <= 0) {
      free(body);
      *err = "Failed to receive the request";
      return NULL;
    }
    offset += (size_t) n;
  }
  return body;
}

static esp_err_t
psense_get_handler(httpd_req_t *req)
{
  char *buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  const esp_app_desc_t *appDescr = esp_app_get_description();

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Power Sensing");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, psense_body_html_start, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);
  return ESP_OK;
}

// Save a new power sensing configuration (JSON body)
static esp_err_t
do_psense_post_handler(httpd_req_t *req)
{
  if (!psense_authorized(req)) {
    return ESP_OK;
  }
  const char *rerr = NULL;
  char *json       = psense_recv_body(req, PSENSE_CONFIG_MAX, &rerr);
  if (NULL == json) {
    return p1_send_result(req, rerr);
  }
  char err[160];
  esp_err_t rv = psense_set_config(json, err, sizeof(err));
  free(json);
  return p1_send_result(req, (ESP_OK == rv) ? NULL : err);
}

// Test a Modbus write:
// {"host","port","unit","multiple":false,"type":"holding"|"coil","register","value"}
static esp_err_t
do_psense_test_post_handler(httpd_req_t *req)
{
  if (!psense_authorized(req)) {
    return ESP_OK;
  }
  const char *rerr = NULL;
  char *body       = psense_recv_body(req, 512, &rerr);
  if (NULL == body) {
    return p1_send_result(req, rerr);
  }
  cJSON *root = cJSON_Parse(body);
  free(body);
  if (NULL == root) {
    return p1_send_result(req, "Not valid JSON");
  }

  const cJSON *host     = cJSON_GetObjectItemCaseSensitive(root, "host");
  const cJSON *type     = cJSON_GetObjectItemCaseSensitive(root, "type");
  const cJSON *multiple = cJSON_GetObjectItemCaseSensitive(root, "multiple");
  const char *keys[4]   = { "port", "unit", "register", "value" };
  int v[4];
  const char *bad = NULL;
  if (!cJSON_IsString(host) || !cJSON_IsString(type)) {
    bad = "\"host\" and \"type\" must be strings";
  }
  else if ((0 != strcmp(type->valuestring, "holding")) && (0 != strcmp(type->valuestring, "coil"))) {
    bad = "\"type\" must be \"holding\" or \"coil\"";
  }
  else if ((NULL != multiple) && !cJSON_IsBool(multiple)) {
    bad = "\"multiple\" must be true or false";
  }
  for (int i = 0; (NULL == bad) && (i < 4); i++) {
    const cJSON *j = cJSON_GetObjectItemCaseSensitive(root, keys[i]);
    if (!cJSON_IsNumber(j)) {
      bad = "port, unit, register and value must be numbers";
    }
    else {
      v[i] = j->valueint;
    }
  }
  struct in_addr addr;
  if ((NULL == bad) && (1 != inet_pton(AF_INET, host->valuestring, &addr))) {
    bad = "\"host\" must be an IPv4 address";
  }

  char err[64] = "";
  if (NULL == bad) {
    psense_reg_type_t t = (0 == strcmp(type->valuestring, "coil")) ? PSENSE_REG_COIL : PSENSE_REG_HOLDING;
    if (ESP_OK != psense_modbus_write(host->valuestring, v[0], v[1], t, cJSON_IsTrue(multiple), v[2], v[3], err,
                                      sizeof(err))) {
      bad = err;
    }
  }
  esp_err_t rv = p1_send_result(req, bad);
  cJSON_Delete(root);
  return rv;
}

static const httpd_uri_t psensepost = { .uri      = "/docfgpsense",
                                        .method   = HTTP_POST,
                                        .handler  = do_psense_post_handler,
                                        .user_ctx = NULL };

static const httpd_uri_t psensetestpost = { .uri      = "/docfgpsensetest",
                                            .method   = HTTP_POST,
                                            .handler  = do_psense_test_post_handler,
                                            .user_ctx = NULL };

static esp_err_t
txfilter_page_get_handler(httpd_req_t *req)
{
  char *buf = calloc(CHUNK_BUFSIZE, 1);
  if (!buf) {
    return ESP_ERR_NO_MEM;
  }
  const esp_app_desc_t *app = esp_app_get_description();
  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Outgoing event filters");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, txfilter_body_html_start, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(app), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, NULL, 0);
  free(buf);
  return ESP_OK;
}

static esp_err_t
txfilter_json_get_handler(httpd_req_t *req)
{
  char *json = NULL;
  esp_err_t rv = txfilter_get_json(&json);
  if (rv != ESP_OK) {
    ESP_LOGE(TAG, "Failed to read outgoing filters: %s", esp_err_to_name(rv));
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to read outgoing filters");
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  rv = httpd_resp_sendstr(req, json);
  free(json);
  return rv;
}

static esp_err_t
txfilter_post_handler(httpd_req_t *req)
{
  if (!psense_authorized(req)) {
    return ESP_OK;
  }
  const char *receive_error = NULL;
  char *json = psense_recv_body(req, TXFILTER_JSON_MAX, &receive_error);
  if (!json) {
    return p1_send_result(req, receive_error);
  }
  char error[160];
  esp_err_t rv = txfilter_save(json, error, sizeof(error));
  free(json);
  return p1_send_result(req, rv == ESP_OK ? NULL : error);
}

static const httpd_uri_t txfilterpost = { .uri = "/docfgtxfilters",
                                          .method = HTTP_POST,
                                          .handler = txfilter_post_handler,
                                          .user_ctx = NULL };

// static const httpd_uri_t mainpg = { .uri     = "/index.html",
//                                    .method  = HTTP_GET,
//                                    .handler = mainpg_get_handler,
//                                    .user_ctx = NULL };

///////////////////////////////////////////////////////////////////////////////
// config_get_handler
//

static esp_err_t
config_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  // char *temp;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<p><form id=but1 class=\"button\" action='cfgmodule' method='get'><button>Module</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<p><form id=but1p class=\"button\" action='cfgp1' method='get'><button>HAN P1 Parser</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but1s class=\"button\" action='cfgpsense' method='get'><button>Power Sensing</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<p><form id=but2 class=\"button\" action='cfgwifi' method='get'><button>WiFi</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but3 class=\"button\" action='cfgweb' method='get'><button>Web interface</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(
    buf,
    "<p><form id=but3 class=\"button\" action='cfgvscplink' method='get'><button>VSCP Link Srv</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but3 class=\"button\" action='cfglinkcli' method='get'><button>VSCP Link Client</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but3 class=\"button\" action='cfgopenbox' method='get'><button>Open box alert</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<p><form id=but3 class=\"button\" action='cfgmqtt' method='get'><button>MQTT</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form id=but3 class=\"button\" action='cfgmulticast' method='get'><button>Multicast</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<p><form id=but3 class=\"button\" action='cfgudp' method='get'><button>UDP</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(
    buf,
    "<p><form id=but3 class=\"button\" action='cfgwebsockets' method='get'><button>Websockets</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<p><form class=\"button\" action='cfgtxfilters' method='get'><button>Outgoing event filters</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<p><form id=but3 class=\"button\" action='cfglog' method='get'><button>Logging</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(
    buf,
    "<hr /><p><form id=but4 class=\"button\" action='cfgfactorydefaults' method='get'><button name='rst' class='button "
    "bred'>Set factory defaults</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf,
          "<p><form id=but3 class=\"button\" action='cfgbackup' method='get'><button class='button "
          "bgrn'>Backup</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf,
          "<p><form id=but3 class=\"button\" action='cfgrestore' method='get'><button class='button "
          "bgrn'>Restore</button></form></p>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// config_backup_get_handler
//

static esp_err_t
config_backup_get_handler(httpd_req_t *req)
{
  cJSON *root = cJSON_CreateObject();
  if (NULL == root) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to create backup JSON");
    return ESP_FAIL;
  }

  cJSON *persistent = cJSON_AddObjectToObject(root, "persistent");
  if (NULL == persistent) {
    cJSON_Delete(root);
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to create backup object");
    return ESP_FAIL;
  }

  cJSON_AddStringToObject(persistent, "nodeName", g_persistent.nodeName);
  cJSON_AddNumberToObject(persistent, "nodeZone", g_persistent.nodeZone);
  cJSON_AddNumberToObject(persistent, "nodeSubzone", g_persistent.nodeSubzone);
  cJSON_AddNumberToObject(persistent, "bLinkHbeat", g_persistent.bLinkHbeat);
  cJSON_AddNumberToObject(persistent, "bLinkCliHbeat", g_persistent.bLinkCliHbeat);
  cJSON_AddNumberToObject(persistent, "bMqttHbeat", g_persistent.bMqttHbeat);
  cJSON_AddNumberToObject(persistent, "bUdpHbeat", g_persistent.bUdpHbeat);
  cJSON_AddNumberToObject(persistent, "bWsHbeat", g_persistent.bWsHbeat);
  backup_add_hex_field(persistent, "guid", g_persistent.guid, sizeof(g_persistent.guid));
  cJSON_AddNumberToObject(persistent, "encryptLvl", g_persistent.encryptLvl);
  backup_add_encrypted_blob_field(persistent, "pmk", g_persistent.pmk, g_persistent.pmkLen);
  cJSON_AddNumberToObject(persistent, "pmkLen", g_persistent.pmkLen);
  backup_add_encrypted_blob_field(persistent, "hmacKey", g_persistent.hmacKey, sizeof(g_persistent.hmacKey));
  cJSON_AddNumberToObject(persistent, "bootCnt", g_persistent.bootCnt);

  cJSON_AddNumberToObject(persistent, "nSent", g_persistent.nSent);
  cJSON_AddNumberToObject(persistent, "nRecv", g_persistent.nRecv);
  cJSON_AddNumberToObject(persistent, "nErr", g_persistent.nErr);
  cJSON_AddNumberToObject(persistent, "lastError", g_persistent.lastError);

  cJSON_AddNumberToObject(persistent, "logType", g_persistent.logType);
  cJSON_AddNumberToObject(persistent, "logLevel", g_persistent.logLevel);
  cJSON_AddNumberToObject(persistent, "logRetries", g_persistent.logRetries);
  cJSON_AddNumberToObject(persistent, "logPort", g_persistent.logPort);
  cJSON_AddStringToObject(persistent, "logUrl", g_persistent.logUrl);
  cJSON_AddStringToObject(persistent, "logMqttTopic", g_persistent.logMqttTopic);
  cJSON_AddNumberToObject(persistent, "enableMqttLog", g_persistent.enableMqttLog);

  cJSON_AddStringToObject(persistent, "wifiPrimarySsid", g_persistent.wifiPrimarySsid);
  backup_add_encrypted_str_field(persistent, "wifiPrimaryPassword", g_persistent.wifiPrimaryPassword);
  cJSON_AddStringToObject(persistent, "wifiSecondarySsid", g_persistent.wifiSecondarySsid);
  backup_add_encrypted_str_field(persistent, "wifiSecondaryPassword", g_persistent.wifiSecondaryPassword);
  cJSON_AddNumberToObject(persistent, "wifiStaticEnable", g_persistent.wifiStaticEnable);
  cJSON_AddStringToObject(persistent, "wifiStaticIp", g_persistent.wifiStaticIp);
  cJSON_AddStringToObject(persistent, "wifiStaticNetmask", g_persistent.wifiStaticNetmask);
  cJSON_AddStringToObject(persistent, "wifiStaticGateway", g_persistent.wifiStaticGateway);
  cJSON_AddStringToObject(persistent, "wifiStaticDns", g_persistent.wifiStaticDns);
  cJSON_AddNumberToObject(persistent, "wifiTxPower", g_persistent.wifiTxPower);
  cJSON_AddNumberToObject(persistent, "radioDelay", g_persistent.radioDelay);

  cJSON_AddNumberToObject(persistent, "webPort", g_persistent.webPort);
  cJSON_AddStringToObject(persistent, "webUser", g_persistent.webUser);
  backup_add_encrypted_str_field(persistent, "webPassword", g_persistent.webPassword);

  cJSON_AddNumberToObject(persistent, "enableVscpLink", g_persistent.enableVscpLink);
  cJSON_AddNumberToObject(persistent, "vscplinkPort", g_persistent.vscplinkPort);
  cJSON_AddNumberToObject(persistent, "vscplinkTls", g_persistent.vscplinkTls);
  cJSON_AddStringToObject(persistent, "vscplinkUser", g_persistent.vscplinkUser);
  backup_add_encrypted_str_field(persistent, "vscplinkPw", g_persistent.vscplinkPw);

  cJSON_AddNumberToObject(persistent, "enableLinkCli", g_persistent.enableLinkCli);
  cJSON_AddStringToObject(persistent, "linkCliHost", g_persistent.linkCliHost);
  cJSON_AddNumberToObject(persistent, "linkCliPort", g_persistent.linkCliPort);
  cJSON_AddStringToObject(persistent, "linkCliUser", g_persistent.linkCliUser);
  backup_add_encrypted_str_field(persistent, "linkCliPw", g_persistent.linkCliPw);
  cJSON_AddNumberToObject(persistent, "linkCliRx", g_persistent.linkCliRx);
  cJSON_AddNumberToObject(persistent, "linkCliTls", g_persistent.linkCliTls);
  cJSON_AddNumberToObject(persistent, "linkCliCheck", g_persistent.linkCliCheck);
  cJSON_AddStringToObject(persistent, "linkCliFp", g_persistent.linkCliFp);

  cJSON_AddNumberToObject(persistent, "enableMqtt", g_persistent.enableMqtt);
  cJSON_AddNumberToObject(persistent, "enableMqttTls", g_persistent.enableMqttTls);
  cJSON_AddStringToObject(persistent, "mqttUrl", g_persistent.mqttUrl);
  cJSON_AddNumberToObject(persistent, "mqttPort", g_persistent.mqttPort);
  cJSON_AddStringToObject(persistent, "mqttUser", g_persistent.mqttUser);
  backup_add_encrypted_str_field(persistent, "mqttPw", g_persistent.mqttPw);
  cJSON_AddStringToObject(persistent, "mqttPubTopic", g_persistent.mqttPubTopic);
  cJSON_AddStringToObject(persistent, "mqttSubTopic", g_persistent.mqttSubTopic);
  cJSON_AddStringToObject(persistent, "mqttPubLogTopic", g_persistent.mqttPubLogTopic);
  cJSON_AddStringToObject(persistent, "mqttClientId", g_persistent.mqttClientId);
  backup_add_encrypted_str_field(persistent, "mqttCaCert", g_persistent.mqttCaCert);
  backup_add_encrypted_str_field(persistent, "mqttClientCert", g_persistent.mqttClientCert);
  backup_add_encrypted_str_field(persistent, "mqttClientKey", g_persistent.mqttClientKey);
  cJSON_AddNumberToObject(persistent, "mqttQos", g_persistent.mqttQos);
  cJSON_AddNumberToObject(persistent, "mqttRetain", g_persistent.mqttRetain);
  cJSON_AddNumberToObject(persistent, "mqttFormat", g_persistent.mqttFormat);

  cJSON_AddNumberToObject(persistent, "enableMulticast", g_persistent.enableMulticast);
  cJSON_AddStringToObject(persistent, "multicastUrl", g_persistent.multicastUrl);
  cJSON_AddNumberToObject(persistent, "multicastPort", g_persistent.multicastPort);
  cJSON_AddNumberToObject(persistent, "multicastTtl", g_persistent.multicastTtl);
  cJSON_AddNumberToObject(persistent, "bMcastEncrypt", g_persistent.bMcastEncrypt);
  cJSON_AddNumberToObject(persistent, "bMcastHmac", g_persistent.bMcastHmac);

  cJSON_AddNumberToObject(persistent, "enableUdpRx", g_persistent.enableUdpRx);
  cJSON_AddNumberToObject(persistent, "enableUdpTx", g_persistent.enableUdpTx);
  cJSON_AddStringToObject(persistent, "udpUrl", g_persistent.udpUrl);
  cJSON_AddNumberToObject(persistent, "udpPort", g_persistent.udpPort);
  cJSON_AddNumberToObject(persistent, "bUdpEncrypt", g_persistent.bUdpEncrypt);
  cJSON_AddNumberToObject(persistent, "bUdpHmac", g_persistent.bUdpHmac);

  cJSON_AddNumberToObject(persistent, "enableWebsock", g_persistent.enableWebsock);
  cJSON_AddNumberToObject(persistent, "websockPort", g_persistent.websockPort);
  cJSON_AddNumberToObject(persistent, "obEnable", g_persistent.obEnable);
  cJSON_AddNumberToObject(persistent, "obGpio", g_persistent.obGpio);
  cJSON_AddNumberToObject(persistent, "obNullMv", g_persistent.obNullMv);
  cJSON_AddNumberToObject(persistent, "obThresholdMv", g_persistent.obThresholdMv);
  cJSON_AddNumberToObject(persistent, "obAlarmByte", g_persistent.obAlarmByte);
  cJSON_AddNumberToObject(persistent, "obZone", g_persistent.obZone);
  cJSON_AddNumberToObject(persistent, "obSubzone", g_persistent.obSubzone);
  cJSON_AddStringToObject(persistent, "websockUser", g_persistent.websockUser);
  backup_add_encrypted_str_field(persistent, "websockPw", g_persistent.websockPw);

  char *filters = NULL;
  esp_err_t filter_rv = txfilter_get_json(&filters);
  if ((filter_rv != ESP_OK) || !cJSON_AddStringToObject(persistent, "txFilters", filters)) {
    free(filters);
    cJSON_Delete(root);
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to back up outgoing filters");
    return ESP_FAIL;
  }
  free(filters);

  char *json = cJSON_Print(root);
  cJSON_Delete(root);

  if (NULL == json) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Unable to serialize backup JSON");
    return ESP_FAIL;
  }

  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"vscp-persistent-backup.json\"");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t rv = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);

  cJSON_free(json);
  return rv;
}

///////////////////////////////////////////////////////////////////////////////
// backup_parse_hex_field
//

static bool
backup_parse_hex_field(const char *str, uint8_t *out, size_t out_len)
{
  if ((NULL == str) || (NULL == out) || (0 == out_len)) {
    return false;
  }

  size_t hex_count = 0;
  for (size_t i = 0; str[i] != '\0'; i++) {
    if (isxdigit((unsigned char) str[i])) {
      hex_count++;
    }
  }

  if (hex_count != (out_len * 2)) {
    return false;
  }

  size_t idx = 0;
  int hi     = -1;
  for (size_t i = 0; str[i] != '\0'; i++) {
    if (!isxdigit((unsigned char) str[i])) {
      continue;
    }

    int nibble = 0;
    if ((str[i] >= '0') && (str[i] <= '9')) {
      nibble = str[i] - '0';
    }
    else if ((str[i] >= 'a') && (str[i] <= 'f')) {
      nibble = 10 + (str[i] - 'a');
    }
    else {
      nibble = 10 + (str[i] - 'A');
    }

    if (hi < 0) {
      hi = nibble;
    }
    else {
      if (idx >= out_len) {
        return false;
      }
      out[idx++] = (uint8_t) ((hi << 4) | nibble);
      hi         = -1;
    }
  }

  return (idx == out_len);
}

static void backup_json_get_u8(const cJSON *obj, const char *name, uint8_t *target)
{
  const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, name);
  if ((NULL != item) && cJSON_IsNumber(item) && (NULL != target)) {
    *target = (uint8_t) item->valueint;
  }
}

static void backup_json_get_u16(const cJSON *obj, const char *name, uint16_t *target)
{
  const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, name);
  if ((NULL != item) && cJSON_IsNumber(item) && (NULL != target)) {
    *target = (uint16_t) item->valueint;
  }
}

static void backup_json_get_u32(const cJSON *obj, const char *name, uint32_t *target)
{
  const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, name);
  if ((NULL != item) && cJSON_IsNumber(item) && (NULL != target)) {
    *target = (uint32_t) item->valuedouble;
  }
}

static void backup_json_get_str(const cJSON *obj, const char *name, char *target, size_t target_len)
{
  const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, name);
  if ((NULL != item) && cJSON_IsString(item) && (NULL != item->valuestring) && (NULL != target) && (target_len > 0)) {
    strncpy(target, item->valuestring, target_len - 1);
    target[target_len - 1] = '\0';
  }
}

static void
backup_json_get_secret_str(const cJSON *obj, const char *name, char *target, size_t target_len)
{
  const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, name);
  if ((NULL == item) || !cJSON_IsString(item) || (NULL == item->valuestring) || (NULL == target) || (target_len < 2)) {
    return;
  }

  size_t written = 0;
  if (backup_decrypt_from_hex(name, item->valuestring, (uint8_t *) target, target_len - 1, &written)) {
    target[written] = '\0';
    return;
  }

  strncpy(target, item->valuestring, target_len - 1);
  target[target_len - 1] = '\0';
}

static void
backup_json_get_secret_blob(const cJSON *obj, const char *name, uint8_t *target, size_t target_len)
{
  const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, name);
  if ((NULL == item) || !cJSON_IsString(item) || (NULL == item->valuestring) || (NULL == target) || (0 == target_len)) {
    return;
  }

  size_t written = 0;
  if (backup_decrypt_from_hex(name, item->valuestring, target, target_len, &written)) {
    return;
  }

  // Backward compatibility: old backup used plain hex for PMK.
  backup_parse_hex_field(item->valuestring, target, target_len);
}

static esp_err_t save_persistent_to_nvs(void)
{
  esp_err_t rv = ESP_OK;

  rv |= nvs_set_str(g_nvsHandle, "nodeName", g_persistent.nodeName);
  rv |= nvs_set_blob(g_nvsHandle, "guid", g_persistent.guid, sizeof(g_persistent.guid));
  rv |= nvs_set_blob(g_nvsHandle, "pmk", g_persistent.pmk, g_persistent.pmkLen);
  rv |= nvs_set_blob(g_nvsHandle, "hmacKey", g_persistent.hmacKey, sizeof(g_persistent.hmacKey));
  rv |= nvs_set_u8(g_nvsHandle, "encryptLvl", g_persistent.encryptLvl);
  rv |= nvs_set_u8(g_nvsHandle, "zone", g_persistent.nodeZone);
  rv |= nvs_set_u8(g_nvsHandle, "subzone", g_persistent.nodeSubzone);
  rv |= nvs_set_u8(g_nvsHandle, "nodeZone", g_persistent.nodeZone);
  rv |= nvs_set_u8(g_nvsHandle, "nodeSubZone", g_persistent.nodeSubzone);
  rv |= nvs_set_u8(g_nvsHandle, "bLinkHbeat", g_persistent.bLinkHbeat);
  rv |= nvs_set_u8(g_nvsHandle, "bLcliHbeat", g_persistent.bLinkCliHbeat);
  rv |= nvs_set_u8(g_nvsHandle, "bMqttHbeat", g_persistent.bMqttHbeat);
  rv |= nvs_set_u8(g_nvsHandle, "bUdpHbeat", g_persistent.bUdpHbeat);
  rv |= nvs_set_u8(g_nvsHandle, "bWsHbeat", g_persistent.bWsHbeat);

  rv |= nvs_set_u8(g_nvsHandle, "logType", g_persistent.logType);
  rv |= nvs_set_u8(g_nvsHandle, "logRetries", g_persistent.logRetries);
  rv |= nvs_set_u8(g_nvsHandle, "logLevel", g_persistent.logLevel);
  rv |= nvs_set_u8(g_nvsHandle, "log_level", g_persistent.logLevel);
  rv |= nvs_set_u16(g_nvsHandle, "logPort", g_persistent.logPort);
  rv |= nvs_set_str(g_nvsHandle, "logUrl", g_persistent.logUrl);
  rv |= nvs_set_str(g_nvsHandle, "log_url", g_persistent.logUrl);
  rv |= nvs_set_str(g_nvsHandle, "logMqttTopic", g_persistent.logMqttTopic);
  rv |= nvs_set_u8(g_nvsHandle, "enableMqttLog", g_persistent.enableMqttLog);

  rv |= nvs_set_str(g_nvsHandle, "wifiPriSsid", g_persistent.wifiPrimarySsid);
  rv |= nvs_set_str(g_nvsHandle, "wifiPriPass", g_persistent.wifiPrimaryPassword);
  rv |= nvs_set_str(g_nvsHandle, "wifiSecSsid", g_persistent.wifiSecondarySsid);
  rv |= nvs_set_str(g_nvsHandle, "wifiSecPass", g_persistent.wifiSecondaryPassword);
  rv |= nvs_set_u8(g_nvsHandle, "wifiStaIpEn", g_persistent.wifiStaticEnable);
  rv |= nvs_set_str(g_nvsHandle, "wifiStaIp", g_persistent.wifiStaticIp);
  rv |= nvs_set_str(g_nvsHandle, "wifiStaMask", g_persistent.wifiStaticNetmask);
  rv |= nvs_set_str(g_nvsHandle, "wifiStaGw", g_persistent.wifiStaticGateway);
  rv |= nvs_set_str(g_nvsHandle, "wifiStaDns", g_persistent.wifiStaticDns);
  rv |= nvs_set_u8(g_nvsHandle, "wifiTxPower", g_persistent.wifiTxPower);
  rv |= nvs_set_u16(g_nvsHandle, "radioDelay", g_persistent.radioDelay);

  rv |= nvs_set_u16(g_nvsHandle, "webPort", g_persistent.webPort);
  rv |= nvs_set_str(g_nvsHandle, "webUser", g_persistent.webUser);
  rv |= nvs_set_str(g_nvsHandle, "webPassword", g_persistent.webPassword);

  rv |= nvs_set_u8(g_nvsHandle, "enableVscpLink", g_persistent.enableVscpLink);
  rv |= nvs_set_u16(g_nvsHandle, "vscplinkPort", g_persistent.vscplinkPort);
  rv |= nvs_set_u8(g_nvsHandle, "vscplinkTls", g_persistent.vscplinkTls);
  rv |= nvs_set_str(g_nvsHandle, "vscplinkUser", g_persistent.vscplinkUser);
  rv |= nvs_set_str(g_nvsHandle, "vscplinkPw", g_persistent.vscplinkPw);

  rv |= nvs_set_u8(g_nvsHandle, "enableLinkCli", g_persistent.enableLinkCli);
  rv |= nvs_set_str(g_nvsHandle, "linkCliHost", g_persistent.linkCliHost);
  rv |= nvs_set_u16(g_nvsHandle, "linkCliPort", g_persistent.linkCliPort);
  rv |= nvs_set_str(g_nvsHandle, "linkCliUser", g_persistent.linkCliUser);
  rv |= nvs_set_str(g_nvsHandle, "linkCliPw", g_persistent.linkCliPw);
  rv |= nvs_set_u8(g_nvsHandle, "linkCliRx", g_persistent.linkCliRx);
  rv |= nvs_set_u8(g_nvsHandle, "linkCliTls", g_persistent.linkCliTls);
  rv |= nvs_set_u8(g_nvsHandle, "linkCliCheck", g_persistent.linkCliCheck);
  rv |= nvs_set_str(g_nvsHandle, "linkCliFp", g_persistent.linkCliFp);

  rv |= nvs_set_u8(g_nvsHandle, "enableMqtt", g_persistent.enableMqtt);
  rv |= nvs_set_u8(g_nvsHandle, "enableMqttTls", g_persistent.enableMqttTls);
  rv |= nvs_set_str(g_nvsHandle, "mqttUrl", g_persistent.mqttUrl);
  rv |= nvs_set_u16(g_nvsHandle, "mqttPort", g_persistent.mqttPort);
  rv |= nvs_set_str(g_nvsHandle, "mqttUser", g_persistent.mqttUser);
  rv |= nvs_set_str(g_nvsHandle, "mqttPw", g_persistent.mqttPw);
  rv |= nvs_set_str(g_nvsHandle, "mqttPubTopic", g_persistent.mqttPubTopic);
  rv |= nvs_set_str(g_nvsHandle, "mqttSubTopic", g_persistent.mqttSubTopic);
  rv |= nvs_set_str(g_nvsHandle, "mqttPubLogTopic", g_persistent.mqttPubLogTopic);
  rv |= nvs_set_str(g_nvsHandle, "mqttClientId", g_persistent.mqttClientId);
  rv |= nvs_set_str(g_nvsHandle, "mqttCaCert", g_persistent.mqttCaCert);
  rv |= nvs_set_str(g_nvsHandle, "mqttClientCert", g_persistent.mqttClientCert);
  rv |= nvs_set_str(g_nvsHandle, "mqttClientKey", g_persistent.mqttClientKey);
  rv |= nvs_set_u8(g_nvsHandle, "mqttQos", g_persistent.mqttQos);
  rv |= nvs_set_u8(g_nvsHandle, "mqttRetain", g_persistent.mqttRetain);
  rv |= nvs_set_u8(g_nvsHandle, "mqttFormat", g_persistent.mqttFormat);

  rv |= nvs_set_u8(g_nvsHandle, "enableMulticast", g_persistent.enableMulticast);
  rv |= nvs_set_str(g_nvsHandle, "multicastUrl", g_persistent.multicastUrl);
  rv |= nvs_set_u16(g_nvsHandle, "multicastPort", g_persistent.multicastPort);
  rv |= nvs_set_u8(g_nvsHandle, "multicastTtl", g_persistent.multicastTtl);
  rv |= nvs_set_u8(g_nvsHandle, "bMcastEncrypt", g_persistent.bMcastEncrypt);
  rv |= nvs_set_u8(g_nvsHandle, "bMcastHmac", g_persistent.bMcastHmac);

  rv |= nvs_set_u8(g_nvsHandle, "enableUdpRx", g_persistent.enableUdpRx);
  rv |= nvs_set_u8(g_nvsHandle, "enableUdpTx", g_persistent.enableUdpTx);
  rv |= nvs_set_str(g_nvsHandle, "udpUrl", g_persistent.udpUrl);
  rv |= nvs_set_u16(g_nvsHandle, "udpPort", g_persistent.udpPort);
  rv |= nvs_set_u8(g_nvsHandle, "bUdpEncrypt", g_persistent.bUdpEncrypt);
  rv |= nvs_set_u8(g_nvsHandle, "bUdpHmac", g_persistent.bUdpHmac);

  rv |= nvs_set_u8(g_nvsHandle, "enableWebsock", g_persistent.enableWebsock);
  rv |= nvs_set_u16(g_nvsHandle, "websockPort", g_persistent.websockPort);
  rv |= nvs_set_u8(g_nvsHandle, "obEnable", g_persistent.obEnable);
  rv |= nvs_set_u8(g_nvsHandle, "obGpio", g_persistent.obGpio);
  rv |= nvs_set_u16(g_nvsHandle, "obNullMv", g_persistent.obNullMv);
  rv |= nvs_set_u16(g_nvsHandle, "obThreshMv", g_persistent.obThresholdMv);
  rv |= nvs_set_u8(g_nvsHandle, "obAlarmByte", g_persistent.obAlarmByte);
  rv |= nvs_set_u8(g_nvsHandle, "obZone", g_persistent.obZone);
  rv |= nvs_set_u8(g_nvsHandle, "obSubzone", g_persistent.obSubzone);
  rv |= nvs_set_str(g_nvsHandle, "websockUser", g_persistent.websockUser);
  rv |= nvs_set_str(g_nvsHandle, "websockPw", g_persistent.websockPw);

  if (ESP_OK != rv) {
    return rv;
  }

  return nvs_commit(g_nvsHandle);
}

static esp_err_t
config_restore_get_handler(httpd_req_t *req)
{
  char *buf;
  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  const esp_app_desc_t *appDescr = esp_app_get_description();

  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Restore Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<div><form id=restoreForm class=\"button\" onsubmit=\"return false;\"><fieldset>"
          "<label for=\"restorefile\">Backup JSON file:</label>"
          "<input type=\"file\" id=\"restorefile\" accept=\"application/json,.json\" />"
          "<button id=\"restorebtn\" class=\"bgrn\" onclick=\"startRestore()\">Restore and Restart</button>"
          "<p id=\"restorestatus\" class=\"prop\"></p>"
          "</fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<script>"
          "function startRestore(){"
          "var f=document.getElementById('restorefile').files;"
          "var st=document.getElementById('restorestatus');"
          "if(!f||!f.length){alert('Please select a backup JSON file.');return;}"
          "document.getElementById('restorebtn').disabled=true;"
          "st.textContent='Uploading backup...';"
          "var xhr=new XMLHttpRequest();"
          "xhr.onreadystatechange=function(){"
          "if(xhr.readyState===4){"
          "if(xhr.status===200){"
          "document.open();"
          "document.write(xhr.responseText);"
          "document.close();"
          "}else{"
          "st.textContent='Restore failed: '+xhr.status;"
          "document.getElementById('restorebtn').disabled=false;"
          "}"
          "}"
          "};"
          "xhr.open('POST','/docfgrestore',true);"
          "xhr.setRequestHeader('Content-Type','application/json');"
          "xhr.send(f[0]);"
          "}"
          "</script>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, NULL, 0);
  free(buf);

  return ESP_OK;
}

static esp_err_t
do_config_restore_post_handler(httpd_req_t *req)
{
  if ((req->content_len <= 0) || (req->content_len > 32768)) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid backup size");
    return ESP_FAIL;
  }

  char *json_buf = (char *) calloc(req->content_len + 1, 1);
  if (NULL == json_buf) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    return ESP_FAIL;
  }

  int remaining = req->content_len;
  int offset    = 0;
  while (remaining > 0) {
    int recv_len = httpd_req_recv(req, json_buf + offset, MIN(remaining, 1024));
    if (recv_len <= 0) {
      free(json_buf);
      httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Failed to receive backup data");
      return ESP_FAIL;
    }
    remaining -= recv_len;
    offset += recv_len;
  }
  json_buf[offset] = '\0';

  cJSON *root = cJSON_Parse(json_buf);
  free(json_buf);
  if (NULL == root) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON backup file");
    return ESP_FAIL;
  }

  const cJSON *persistent = cJSON_GetObjectItemCaseSensitive(root, "persistent");
  if ((NULL == persistent) || !cJSON_IsObject(persistent)) {
    persistent = root;
  }

  const cJSON *filters = cJSON_GetObjectItemCaseSensitive(persistent, "txFilters");
  if (filters) {
    txfilter_config_t *candidate = malloc(sizeof(*candidate));
    if (!candidate) {
      cJSON_Delete(root);
      httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
      return ESP_FAIL;
    }
    char error[160];
    bool valid = cJSON_IsString(filters) && filters->valuestring &&
                 strlen(filters->valuestring) <= TXFILTER_JSON_MAX &&
                 txfilter_parse(filters->valuestring, candidate, error, sizeof(error));
    free(candidate);
    if (!valid) {
      cJSON_Delete(root);
      httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid outgoing filters in backup");
      return ESP_FAIL;
    }
  }

  backup_json_get_str(persistent, "nodeName", g_persistent.nodeName, sizeof(g_persistent.nodeName));
  backup_json_get_u8(persistent, "nodeZone", &g_persistent.nodeZone);
  backup_json_get_u8(persistent, "nodeSubzone", &g_persistent.nodeSubzone);
  backup_json_get_u8(persistent, "nodeSubZone", &g_persistent.nodeSubzone);
  backup_json_get_u8(persistent, "bLinkHbeat", &g_persistent.bLinkHbeat);
  backup_json_get_u8(persistent, "bLinkCliHbeat", &g_persistent.bLinkCliHbeat);
  backup_json_get_u8(persistent, "bMqttHbeat", &g_persistent.bMqttHbeat);
  backup_json_get_u8(persistent, "bUdpHbeat", &g_persistent.bUdpHbeat);
  backup_json_get_u8(persistent, "bWsHbeat", &g_persistent.bWsHbeat);

  const cJSON *guid = cJSON_GetObjectItemCaseSensitive(persistent, "guid");
  if ((NULL != guid) && cJSON_IsString(guid) && (NULL != guid->valuestring)) {
    uint8_t newguid[16];
    memcpy(newguid, g_persistent.guid, sizeof(newguid));
    backup_parse_hex_field(guid->valuestring, newguid, sizeof(newguid));
    const char *problem = node_guid_check(newguid);
    if (NULL == problem) {
      memcpy(g_persistent.guid, newguid, sizeof(newguid));
    }
    else {
      ESP_LOGW(TAG, "Backup GUID not restored (%s), keeping the current GUID", problem);
    }
  }

  backup_json_get_u8(persistent, "encryptLvl", &g_persistent.encryptLvl);

  // Security key: 16, 24 or 32 bytes. Its length is the length of the stored
  // value; older backups hold 16 bytes, some of them as plain hex.
  {
    const cJSON *jk = cJSON_GetObjectItemCaseSensitive(persistent, "pmk");
    if (cJSON_IsString(jk) && (NULL != jk->valuestring)) {
      uint8_t key[sizeof(g_persistent.pmk)] = { 0 };
      size_t keylen                         = 0;
      if (!backup_decrypt_from_hex("pmk", jk->valuestring, key, sizeof(key), &keylen)) {
        keylen = 0;
        for (size_t n = 16; n <= sizeof(key); n += 8) {
          if (backup_parse_hex_field(jk->valuestring, key, n)) {
            keylen = n;
            break;
          }
        }
      }
      if ((16 == keylen) || (24 == keylen) || (32 == keylen)) {
        memcpy(g_persistent.pmk, key, sizeof(g_persistent.pmk));
        g_persistent.pmkLen = (uint8_t) keylen;
      }
      else {
        ESP_LOGW(TAG, "Backup security key not restored (bad length), keeping the current key");
      }
    }
  }
  // HMAC key: 32 bytes, missing in backups from before it existed
  {
    const cJSON *jh = cJSON_GetObjectItemCaseSensitive(persistent, "hmacKey");
    if (cJSON_IsString(jh) && (NULL != jh->valuestring)) {
      uint8_t key[sizeof(g_persistent.hmacKey)] = { 0 };
      size_t keylen                             = 0;
      if (backup_decrypt_from_hex("hmacKey", jh->valuestring, key, sizeof(key), &keylen) &&
          (sizeof(key) == keylen)) {
        memcpy(g_persistent.hmacKey, key, sizeof(g_persistent.hmacKey));
      }
      else {
        ESP_LOGW(TAG, "Backup HMAC key not restored, keeping the current key");
      }
    }
  }
  backup_json_get_u32(persistent, "bootCnt", &g_persistent.bootCnt);
  backup_json_get_u8(persistent, "logType", &g_persistent.logType);
  backup_json_get_u8(persistent, "logLevel", &g_persistent.logLevel);
  backup_json_get_u8(persistent, "logRetries", &g_persistent.logRetries);
  backup_json_get_u16(persistent, "logPort", &g_persistent.logPort);
  backup_json_get_str(persistent, "logUrl", g_persistent.logUrl, sizeof(g_persistent.logUrl));
  backup_json_get_str(persistent, "logMqttTopic", g_persistent.logMqttTopic, sizeof(g_persistent.logMqttTopic));
  backup_json_get_u8(persistent, "enableMqttLog", &g_persistent.enableMqttLog);
  backup_json_get_str(persistent, "wifiPrimarySsid", g_persistent.wifiPrimarySsid, sizeof(g_persistent.wifiPrimarySsid));
  backup_json_get_secret_str(
    persistent, "wifiPrimaryPassword", g_persistent.wifiPrimaryPassword, sizeof(g_persistent.wifiPrimaryPassword));
  backup_json_get_str(persistent, "wifiSecondarySsid", g_persistent.wifiSecondarySsid, sizeof(g_persistent.wifiSecondarySsid));
  backup_json_get_secret_str(persistent,
                             "wifiSecondaryPassword",
                             g_persistent.wifiSecondaryPassword,
                             sizeof(g_persistent.wifiSecondaryPassword));
  backup_json_get_u8(persistent, "wifiStaticEnable", &g_persistent.wifiStaticEnable);
  backup_json_get_str(persistent, "wifiStaticIp", g_persistent.wifiStaticIp, sizeof(g_persistent.wifiStaticIp));
  backup_json_get_str(persistent, "wifiStaticNetmask", g_persistent.wifiStaticNetmask, sizeof(g_persistent.wifiStaticNetmask));
  backup_json_get_str(persistent, "wifiStaticGateway", g_persistent.wifiStaticGateway, sizeof(g_persistent.wifiStaticGateway));
  backup_json_get_str(persistent, "wifiStaticDns", g_persistent.wifiStaticDns, sizeof(g_persistent.wifiStaticDns));
  backup_json_get_u8(persistent, "wifiTxPower", &g_persistent.wifiTxPower);
  if ((g_persistent.wifiTxPower < 2) || (g_persistent.wifiTxPower > 20)) {
    g_persistent.wifiTxPower = CONFIG_SMP1_WIFI_MAX_TX_POWER_DBM;
  }
  backup_json_get_u16(persistent, "radioDelay", &g_persistent.radioDelay);
  if (g_persistent.radioDelay > 5000) {
    g_persistent.radioDelay = 5000;
  }
  backup_json_get_u16(persistent, "webPort", &g_persistent.webPort);
  backup_json_get_str(persistent, "webUser", g_persistent.webUser, sizeof(g_persistent.webUser));
  backup_json_get_secret_str(persistent, "webPassword", g_persistent.webPassword, sizeof(g_persistent.webPassword));
  backup_json_get_u8(persistent, "enableVscpLink", &g_persistent.enableVscpLink);
  backup_json_get_u16(persistent, "vscplinkPort", &g_persistent.vscplinkPort);
  backup_json_get_u8(persistent, "vscplinkTls", &g_persistent.vscplinkTls);
  backup_json_get_str(persistent, "vscplinkUser", g_persistent.vscplinkUser, sizeof(g_persistent.vscplinkUser));
  backup_json_get_secret_str(persistent, "vscplinkPw", g_persistent.vscplinkPw, sizeof(g_persistent.vscplinkPw));
  backup_json_get_u8(persistent, "enableLinkCli", &g_persistent.enableLinkCli);
  backup_json_get_str(persistent, "linkCliHost", g_persistent.linkCliHost, sizeof(g_persistent.linkCliHost));
  backup_json_get_u16(persistent, "linkCliPort", &g_persistent.linkCliPort);
  backup_json_get_str(persistent, "linkCliUser", g_persistent.linkCliUser, sizeof(g_persistent.linkCliUser));
  backup_json_get_secret_str(persistent, "linkCliPw", g_persistent.linkCliPw, sizeof(g_persistent.linkCliPw));
  backup_json_get_u8(persistent, "linkCliRx", &g_persistent.linkCliRx);
  backup_json_get_u8(persistent, "linkCliTls", &g_persistent.linkCliTls);
  backup_json_get_u8(persistent, "linkCliCheck", &g_persistent.linkCliCheck);
  if (g_persistent.linkCliCheck > LINKCLI_CHECK_NONE) {
    g_persistent.linkCliCheck = LINKCLI_CHECK_FINGERPRINT;
  }
  backup_json_get_str(persistent, "linkCliFp", g_persistent.linkCliFp, sizeof(g_persistent.linkCliFp));
  backup_json_get_u8(persistent, "enableMqtt", &g_persistent.enableMqtt);
  backup_json_get_u8(persistent, "enableMqttTls", &g_persistent.enableMqttTls);
  backup_json_get_str(persistent, "mqttUrl", g_persistent.mqttUrl, sizeof(g_persistent.mqttUrl));
  backup_json_get_u16(persistent, "mqttPort", &g_persistent.mqttPort);
  backup_json_get_str(persistent, "mqttUser", g_persistent.mqttUser, sizeof(g_persistent.mqttUser));
  backup_json_get_secret_str(persistent, "mqttPw", g_persistent.mqttPw, sizeof(g_persistent.mqttPw));
  backup_json_get_str(persistent, "mqttPubTopic", g_persistent.mqttPubTopic, sizeof(g_persistent.mqttPubTopic));
  backup_json_get_str(persistent, "mqttSubTopic", g_persistent.mqttSubTopic, sizeof(g_persistent.mqttSubTopic));
  backup_json_get_str(persistent, "mqttPubLogTopic", g_persistent.mqttPubLogTopic, sizeof(g_persistent.mqttPubLogTopic));
  backup_json_get_str(persistent, "mqttClientId", g_persistent.mqttClientId, sizeof(g_persistent.mqttClientId));
  backup_json_get_secret_str(persistent, "mqttCaCert", g_persistent.mqttCaCert, sizeof(g_persistent.mqttCaCert));
  backup_json_get_secret_str(
    persistent, "mqttClientCert", g_persistent.mqttClientCert, sizeof(g_persistent.mqttClientCert));
  backup_json_get_secret_str(
    persistent, "mqttClientKey", g_persistent.mqttClientKey, sizeof(g_persistent.mqttClientKey));
  backup_json_get_u8(persistent, "mqttQos", &g_persistent.mqttQos);
  backup_json_get_u8(persistent, "mqttRetain", &g_persistent.mqttRetain);
  backup_json_get_u8(persistent, "mqttFormat", &g_persistent.mqttFormat);
  backup_json_get_u8(persistent, "enableMulticast", &g_persistent.enableMulticast);
  backup_json_get_str(persistent, "multicastUrl", g_persistent.multicastUrl, sizeof(g_persistent.multicastUrl));
  backup_json_get_u16(persistent, "multicastPort", &g_persistent.multicastPort);
  backup_json_get_u8(persistent, "multicastTtl", &g_persistent.multicastTtl);
  backup_json_get_u8(persistent, "bMcastEncrypt", &g_persistent.bMcastEncrypt);
  backup_json_get_u8(persistent, "bMcastHmac", &g_persistent.bMcastHmac);
  backup_json_get_u8(persistent, "enableUdpRx", &g_persistent.enableUdpRx);
  backup_json_get_u8(persistent, "enableUdpTx", &g_persistent.enableUdpTx);
  backup_json_get_str(persistent, "udpUrl", g_persistent.udpUrl, sizeof(g_persistent.udpUrl));
  backup_json_get_u16(persistent, "udpPort", &g_persistent.udpPort);
  backup_json_get_u8(persistent, "bUdpEncrypt", &g_persistent.bUdpEncrypt);
  backup_json_get_u8(persistent, "bUdpHmac", &g_persistent.bUdpHmac);
  backup_json_get_u8(persistent, "enableWebsock", &g_persistent.enableWebsock);
  backup_json_get_u16(persistent, "websockPort", &g_persistent.websockPort);
  backup_json_get_u8(persistent, "obEnable", &g_persistent.obEnable);
  backup_json_get_u8(persistent, "obGpio", &g_persistent.obGpio);
  backup_json_get_u16(persistent, "obNullMv", &g_persistent.obNullMv);
  backup_json_get_u16(persistent, "obThresholdMv", &g_persistent.obThresholdMv);
  backup_json_get_u8(persistent, "obAlarmByte", &g_persistent.obAlarmByte);
  backup_json_get_u8(persistent, "obZone", &g_persistent.obZone);
  backup_json_get_u8(persistent, "obSubzone", &g_persistent.obSubzone);
  backup_json_get_str(persistent, "websockUser", g_persistent.websockUser, sizeof(g_persistent.websockUser));
  backup_json_get_secret_str(persistent, "websockPw", g_persistent.websockPw, sizeof(g_persistent.websockPw));

  if (filters) {
    char error[160];
    if (ESP_OK != txfilter_save(filters->valuestring, error, sizeof(error))) {
      ESP_LOGE(TAG, "Failed to restore outgoing filters: %s", error);
      cJSON_Delete(root);
      httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to restore outgoing filters");
      return ESP_FAIL;
    }
  }
  cJSON_Delete(root);

  esp_err_t rv = save_persistent_to_nvs();
  if (ESP_OK != rv) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to save restored configuration");
    return ESP_FAIL;
  }

  send_restart_info_page(req, "Restore complete. The device is restarting...");
  vTaskDelay(pdMS_TO_TICKS(800));
  esp_restart();
  return ESP_OK;
}

// static const httpd_uri_t config = { .uri     = "/config",
//                                    .method  = HTTP_GET,
//                                    .handler = config_get_handler,
//                                    .user_ctx = NULL };

///////////////////////////////////////////////////////////////////////////////
// config_module_get_handler
//

static esp_err_t
config_module_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  // char *temp;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Module Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfgmodule' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "Module name:<input type=\"text\" name=\"node_name\" maxlength=\"32\" size=\"20\" value=\"%s\" >",
          g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Node GUID
  {
    char strguid[48], strdefault[48];
    uint8_t defguid[16];
    node_guid_default(defguid);
    vscp_fwhlp_writeGuidToString(strguid, g_persistent.guid);
    vscp_fwhlp_writeGuidToString(strdefault, defguid);
    const char *problem = node_guid_check(g_persistent.guid);
    sprintf(buf,
            "GUID:<input type=\"text\" name=\"guid\" maxlength=\"47\" value=\"%s\" placeholder=\"%s\" "
            "spellcheck=\"false\" style=\"font-family:monospace\" "
            "pattern=\"\\s*([0-9A-Fa-f]{2}:){14}00:00\\s*|\\s*[0-9A-Fa-f]{28}0000\\s*|\\s*\" "
            "title=\"16 hex bytes separated by colons, ending in 00:00\">"
            "%s%s%s"
            "<small class=\"prop\" style=\"margin:-8px 0 14px\">The node's global VSCP GUID, 16 bytes in hex. "
            "<b>The two least significant bytes (the last two) must be 00:00</b>: the node uses them for "
            "its own sources. P1 measurement and alarm events are sent with the last byte replaced by the "
            "item's <code>guid-lsb</code> (see HAN P1 Parser), so a node with GUID <code>&hellip;:00:00</code> "
            "sends item 4 as <code>&hellip;:00:04</code>. Power sensing events and the multicast heartbeat use "
            "the GUID as it is. Leave the field empty to use the default built from the WiFi MAC address, "
            "<code>%s</code>. MQTT topics with <code>{{guid}}</code> follow a change after a restart.</small>",
            strguid,
            strdefault,
            (NULL != problem) ? "<small style=\"margin:-8px 0 10px;color:#f2a39b\"><b>The stored GUID is not valid: " : "",
            (NULL != problem) ? problem : "",
            (NULL != problem) ? ".</b></small>" : "",
            strdefault);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }

  // TODO
  // char *pmkstr = (char *)malloc(65);
  // for (int i = 0; i < sizeof(g_persistent.pmk); i++) {
  //   sprintf(pmkstr + 2 * i, "%02X", g_persistent.pmk[i]);
  // }
  // sprintf(buf,
  //         "Primay key (32 bytes hex):<input type=\"password\" name=\"key\" maxlength=\"64\" size=\"20\" value=\"%s\"
  //         >",
  //         >", pmkstr);
  // httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  // free(pmkstr);

  // sprintf(buf,
  //         "Startup delay:<input type=\"text\" name=\"strtdly\" value=\"%d\" maxlength=\"2\" size=\"4\">",
  //         g_persistent.startDelay);
  // httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Encryption level
  sprintf(buf, "<br>Encryption level:<select name=\"encryptlvl\">");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<option value=\"0\" %s>None</option>",
          (g_persistent.encryptLvl == VSCP_ENCRYPTION_NONE) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<option value=\"1\" %s>AES-128</option>",
          (g_persistent.encryptLvl == VSCP_ENCRYPTION_AES128) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<option value=\"2\" %s>AES-192</option>", (g_persistent.encryptLvl == 2) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<option value=\"3\" %s>AES-256</option>",
          (g_persistent.encryptLvl == VSCP_ENCRYPTION_AES256) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "</select>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  char *pmkstr = (char *) calloc(sizeof(g_persistent.pmk) * 2 + 1, 1);
  for (int i = 0; i < g_persistent.pmkLen && i < sizeof(g_persistent.pmk); i++) {
    sprintf(pmkstr + 2 * i, "%02X", g_persistent.pmk[i]);
  }
  sprintf(buf,
          "Primary security key, 32 hex digits for AES-128, 48 for AES-192, 64 for AES-256:"
          "<input type=\"password\" name=\"key\" maxlength=\"64\" pattern=\"([0-9A-Fa-f]{32}|[0-9A-Fa-f]{48}|[0-9A-Fa-f]{64})\" "
          "title=\"32, 48 or 64 hex digits\" value=\"%s\" >",
          pmkstr);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  free(pmkstr);

  // HMAC key for authenticated UDP/multicast frames. Shown as stars like the
  // security key; an empty field keeps the key.
  {
    char hmacstr[2 * sizeof(g_persistent.hmacKey) + 1];
    for (size_t i = 0; i < sizeof(g_persistent.hmacKey); i++) {
      sprintf(hmacstr + 2 * i, "%02X", g_persistent.hmacKey[i]);
    }
    sprintf(buf,
            "HMAC key, 64 hex digits <small style=\"display:inline;margin:0\">(for authenticated UDP and multicast, "
            "made at random on the first start, must differ from the security key)</small>:"
            "<input type=\"password\" name=\"hmackey\" maxlength=\"64\" pattern=\"[0-9A-Fa-f]{64}\" "
            "title=\"64 hex digits\" value=\"%s\" >",
            hmacstr);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }

  sprintf(buf,
          "Module zone:<input type=\"text\" name=\"zone\" maxlength=\"32\" size=\"20\" value=\"%d\" >",
          g_persistent.nodeZone);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "Module sub-zone:<input type=\"text\" name=\"subzone\" maxlength=\"32\" size=\"20\" value=\"%d\" >",
          g_persistent.nodeSubzone);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

// static const httpd_uri_t cfgModule = { .uri     = "/cfgmodule",
//                                    .method  = HTTP_GET,
//                                    .handler = config_module_get_handler,
//                                    .user_ctx = NULL };

///////////////////////////////////////////////////////////////////////////////
// do_config_module_get_handler
//

static esp_err_t
do_config_module_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char *param = (char *) malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        free(buf);
        return ESP_ERR_NO_MEM;
      }

      // GUID. Checked before anything is saved: if it is not valid nothing is changed.
      uint8_t newguid[16];
      bool have_guid       = false;
      const char *guid_err = NULL;
      if (ESP_OK == httpd_query_key_value(buf, "guid", param, WEBPAGE_PARAM_SIZE)) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        const char *p = pdecoded;
        while (isspace((unsigned char) *p)) {
          p++;
        }
        if ('\0' == *p) {
          node_guid_default(newguid); // Empty: default from the MAC address
        }
        else if (!node_guid_parse(newguid, pdecoded)) {
          guid_err = "Write the GUID as 16 hex bytes separated by colons, for example "
                     "FF:FF:FF:FF:FF:FF:FF:FE:A1:B2:C3:D4:E5:F6:00:00";
        }
        else {
          guid_err = node_guid_check(newguid);
        }
        have_guid = (NULL == guid_err);
        free(pdecoded);
      }

      if (NULL != guid_err) {
        free(param);
        free(buf);
        httpd_resp_sendstr_chunk(req,
                                 "<html><head><meta charset='utf-8'><style>" WEBPAGE_STYLE_CSS
                                 "</style></head><body><div class='app-shell'><h3 class='app-title'>"
                                 "Module settings not saved</h3><fieldset><p>");
        httpd_resp_sendstr_chunk(req, guid_err);
        httpd_resp_sendstr_chunk(req,
                                 ".</p><p>No settings were changed.</p><form action='cfgmodule' method='get'>"
                                 "<button class='byell'>Back to module settings</button></form></fieldset>"
                                 "</div></body></html>");
        return httpd_resp_sendstr_chunk(req, NULL);
      }

      // Security key and encryption level. Checked before anything is saved:
      // the key must have the length the level needs.
      uint8_t newkey[sizeof(g_persistent.pmk)] = { 0 };
      int newkeylen                            = g_persistent.pmkLen;
      uint8_t newlvl                           = g_persistent.encryptLvl;
      bool have_key                            = false;
      const char *key_err                      = NULL;
      if (ESP_OK == httpd_query_key_value(buf, "key", param, WEBPAGE_PARAM_SIZE)) {
        size_t nhex = strlen(param);
        for (size_t i = 0; i < nhex; i++) {
          if (!isxdigit((unsigned char) param[i])) {
            nhex = 0; // Not hex
            break;
          }
        }
        if ((32 != nhex) && (48 != nhex) && (64 != nhex)) {
          key_err = "The security key must be 32, 48 or 64 hex digits (16, 24 or 32 bytes)";
        }
        else {
          newkeylen = vscp_fwhlp_hex2bin(newkey, sizeof(newkey), param);
          have_key  = (newkeylen == (int) (nhex / 2));
          if (!have_key) {
            key_err = "The security key could not be read";
          }
        }
      }
      if (ESP_OK == httpd_query_key_value(buf, "encryptlvl", param, WEBPAGE_PARAM_SIZE)) {
        newlvl = (uint8_t) atoi(param);
        if (newlvl > VSCP_ENCRYPTION_AES256) {
          key_err = "Unknown encryption level";
        }
      }
      // HMAC key: 64 hex digits, not the same as the security key
      uint8_t newhmac[sizeof(g_persistent.hmacKey)];
      bool have_hmac = false;
      memcpy(newhmac, g_persistent.hmacKey, sizeof(newhmac));
      if ((NULL == key_err) && (ESP_OK == httpd_query_key_value(buf, "hmackey", param, WEBPAGE_PARAM_SIZE)) &&
          ('\0' != param[0])) {
        size_t nhex = strlen(param);
        for (size_t i = 0; i < nhex; i++) {
          if (!isxdigit((unsigned char) param[i])) {
            nhex = 0;
            break;
          }
        }
        if ((64 != nhex) || (32 != vscp_fwhlp_hex2bin(newhmac, sizeof(newhmac), param))) {
          key_err = "The HMAC key must be 64 hex digits (32 bytes)";
        }
        else {
          have_hmac = true;
        }
      }
      if ((NULL == key_err) && (32 == newkeylen) &&
          (0 == memcmp(have_key ? newkey : g_persistent.pmk, newhmac, sizeof(newhmac)))) {
        key_err = "The HMAC key must not be the same as the security key";
      }

      if ((NULL == key_err) && (VSCP_ENCRYPTION_NONE != newlvl) && (node_key_len(newlvl) != (size_t) newkeylen)) {
        key_err = (VSCP_ENCRYPTION_AES128 == newlvl)   ? "AES-128 needs a key of 32 hex digits (16 bytes)"
                  : (VSCP_ENCRYPTION_AES192 == newlvl) ? "AES-192 needs a key of 48 hex digits (24 bytes)"
                                                       : "AES-256 needs a key of 64 hex digits (32 bytes)";
      }

      if (NULL != key_err) {
        free(param);
        free(buf);
        httpd_resp_sendstr_chunk(req,
                                 "<html><head><meta charset='utf-8'><style>" WEBPAGE_STYLE_CSS
                                 "</style></head><body><div class='app-shell'><h3 class='app-title'>"
                                 "Module settings not saved</h3><fieldset><p>");
        httpd_resp_sendstr_chunk(req, key_err);
        httpd_resp_sendstr_chunk(req,
                                 ".</p><p>No settings were changed.</p><form action='cfgmodule' method='get'>"
                                 "<button class='byell'>Back to module settings</button></form></fieldset>"
                                 "</div></body></html>");
        return httpd_resp_sendstr_chunk(req, NULL);
      }

      // name
      if (ESP_OK == (rv = httpd_query_key_value(buf, "node_name", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => name=%s", pdecoded);
        strncpy(g_persistent.nodeName, pdecoded, 31);
        free(pdecoded);

        // setAccessPointParameters();

        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "nodeName", g_persistent.nodeName);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update node name [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting node name => rv=%d", rv);
      }

      // Key and encryption level, checked above
      if (have_key) {
        memcpy(g_persistent.pmk, newkey, sizeof(g_persistent.pmk));
        g_persistent.pmkLen = (uint8_t) newkeylen;
        rv                  = nvs_set_blob(g_nvsHandle, "pmk", g_persistent.pmk, g_persistent.pmkLen);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to write node pmk to nvs. rv=%d", rv);
        }
      }
      if (have_hmac) {
        memcpy(g_persistent.hmacKey, newhmac, sizeof(g_persistent.hmacKey));
        rv = nvs_set_blob(g_nvsHandle, "hmacKey", g_persistent.hmacKey, sizeof(g_persistent.hmacKey));
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to write the HMAC key to nvs. rv=%d", rv);
        }
      }
      g_persistent.encryptLvl = newlvl;
      // const char *encryptLvlStr;
      // switch (g_persistent.encryptLvl) {
      //   case 0:
      //     encryptLvlStr = "None";
      //     break;
      //   case 1:
      //     encryptLvlStr = "AES128";
      //     break;
      //     break;
      //   case 2:
      //     encryptLvlStr = "AES192";
      //     break;
      //   case 3:
      //     encryptLvlStr = "AES256";
      //     break;
      //   default:
      //     encryptLvlStr = "Unknown";
      //     break;
      // }
      // sprintf(buf, "<tr><td class=\"name\">Encryption Level:</td><td class=\"prop\">%s</td></tr>", encryptLvlStr);
      // httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

      // Write changed value to persistent storage
      rv = nvs_set_u8(g_nvsHandle, "encryptLvl", g_persistent.encryptLvl);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update encryption level [%s]", esp_err_to_name(rv));
      }

      // zone
      if (ESP_OK == (rv = httpd_query_key_value(buf, "zone", param, WEBPAGE_PARAM_SIZE))) {
        g_persistent.nodeZone = (uint8_t) vscp_fwhlp_readStringValue(param);

        // Write changed value to persistent storage
        rv = nvs_set_u8(g_nvsHandle, "zone", g_persistent.nodeZone); // The key read at start
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update node zone [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting node zone => rv=%d", rv);
      }

      // subzone
      if (ESP_OK == (rv = httpd_query_key_value(buf, "subzone", param, WEBPAGE_PARAM_SIZE))) {
        g_persistent.nodeSubzone = (uint8_t) vscp_fwhlp_readStringValue(param);

        // Write changed value to persistent storage
        rv = nvs_set_u8(g_nvsHandle, "subzone", g_persistent.nodeSubzone); // The key read at start
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update node subzone [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting node subzone => rv=%d", rv);
      }

      // GUID (validated above)
      if (have_guid && (0 != memcmp(newguid, g_persistent.guid, 16))) {
        memcpy(g_persistent.guid, newguid, 16);
        rv = nvs_set_blob(g_nvsHandle, "guid", g_persistent.guid, 16);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update node GUID [%s]", esp_err_to_name(rv));
        }
        else {
          char strguid[48];
          vscp_fwhlp_writeGuidToString(strguid, g_persistent.guid);
          ESP_LOGI(TAG, "Node GUID set to %s", strguid);
        }
      }

      rv = nvs_commit(g_nvsHandle);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit updates to nvs\n");
      }

      free(param);
    }

    free(buf);
  }
  const char *resp_str =
    "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=cfgmodule\" "
    "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">saving module data...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// print_auth_mode
//

static void
print_auth_mode(httpd_req_t *req, char *buf, int authmode)
{
  switch (authmode) {
    case WIFI_AUTH_OPEN:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_OPEN<br>");
      break;
    case WIFI_AUTH_OWE:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_OWE<br>");
      break;
    case WIFI_AUTH_WEP:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_WEP<br>");
      break;
    case WIFI_AUTH_WPA_PSK:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_WPA_PSK<br>");
      break;
    case WIFI_AUTH_WPA2_PSK:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_WPA2_PSK<br>");
      break;
    case WIFI_AUTH_WPA_WPA2_PSK:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_WPA_WPA2_PSK<br>");
      break;
    case WIFI_AUTH_WPA2_ENTERPRISE:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_WPA2_ENTERPRISE<br>");
      break;
    case WIFI_AUTH_WPA3_PSK:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_WPA3_PSK<br>");
      break;
    case WIFI_AUTH_WPA2_WPA3_PSK:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_WPA2_WPA3_PSK<br>");
      break;
    default:
      sprintf(buf, "<b>Authmode</b> WIFI_AUTH_UNKNOWN<br>");
      break;
  }

  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
}

///////////////////////////////////////////////////////////////////////////////
// print_cipher_type
//

static void
print_cipher_type(httpd_req_t *req, char *buf, int pairwise_cipher, int group_cipher)
{
  switch (pairwise_cipher) {
    case WIFI_CIPHER_TYPE_NONE:
      sprintf(buf, "<b>Pairwise Cipher</b> WIFI_CIPHER_TYPE_NONE<br>");
      break;
    case WIFI_CIPHER_TYPE_WEP40:
      sprintf(buf, "<b>Pairwise Cipher</b> WIFI_CIPHER_TYPE_WEP40<br>");
      break;
    case WIFI_CIPHER_TYPE_WEP104:
      sprintf(buf, "<b>Pairwise Cipher</b> WIFI_CIPHER_TYPE_WEP104<br>");
      break;
    case WIFI_CIPHER_TYPE_TKIP:
      sprintf(buf, "<b>Pairwise Cipher</b> WIFI_CIPHER_TYPE_TKIP<br>");
      break;
    case WIFI_CIPHER_TYPE_CCMP:
      sprintf(buf, "<b>Pairwise Cipher</b> WIFI_CIPHER_TYPE_CCMP<br>");
      break;
    case WIFI_CIPHER_TYPE_TKIP_CCMP:
      sprintf(buf, "<b>Pairwise Cipher</b> WIFI_CIPHER_TYPE_TKIP_CCMP<br>");
      break;
    default:
      sprintf(buf, "<b>Pairwise Cipher</b> WIFI_CIPHER_TYPE_UNKNOWN<br>");
      break;
  }

  switch (group_cipher) {
    case WIFI_CIPHER_TYPE_NONE:
      sprintf(buf, "<b>Group Cipher</b> WIFI_CIPHER_TYPE_NONE<br>");
      break;
    case WIFI_CIPHER_TYPE_WEP40:
      sprintf(buf, "<b>Group Cipher</b> WIFI_CIPHER_TYPE_WEP40<br>");
      break;
    case WIFI_CIPHER_TYPE_WEP104:
      sprintf(buf, "<b>Group Cipher</b> WIFI_CIPHER_TYPE_WEP104<br>");
      break;
    case WIFI_CIPHER_TYPE_TKIP:
      sprintf(buf, "<b>Group Cipher</b> WIFI_CIPHER_TYPE_TKIP<br>");
      break;
    case WIFI_CIPHER_TYPE_CCMP:
      sprintf(buf, "<b>Group Cipher</b> WIFI_CIPHER_TYPE_CCMP<br>");
      break;
    case WIFI_CIPHER_TYPE_TKIP_CCMP:
      sprintf(buf, "<b>Group Cipher</b> WIFI_CIPHER_TYPE_TKIP_CCMP<br>");
      break;
    default:
      sprintf(buf, "<b>Group Cipher</b> WIFI_CIPHER_TYPE_UNKNOWN<br>");
      break;
  }
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
}

///////////////////////////////////////////////////////////////////////////////
// config_wifi_get_handler
//

static esp_err_t
config_wifi_get_handler(httpd_req_t *req)
{
  esp_err_t rv = ESP_OK;
  char *buf;
  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Wifi Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfgwifi' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Display current WiFi configuration
  sprintf(buf, "<fieldset><legend>Current WiFi Configuration</legend>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "Primary SSID:<input type=\"text\" name=\"primary_ssid\" value=\"%s\" maxlength=\"32\" size=\"25\">",
          g_persistent.wifiPrimarySsid);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>Primary Password:<input type=\"password\" name=\"primary_password\" value=\"%s\" maxlength=\"64\" "
          "size=\"25\">",
          g_persistent.wifiPrimaryPassword);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(
    buf,
    "<br><br>Secondary SSID:<input type=\"text\" name=\"secondary_ssid\" value=\"%s\" maxlength=\"32\" size=\"25\">",
    g_persistent.wifiSecondarySsid);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>Secondary Password:<input type=\"password\" name=\"secondary_password\" value=\"%s\" maxlength=\"64\" "
          "size=\"25\">",
          g_persistent.wifiSecondaryPassword);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br><br>IP Assignment:<select name=\"static_ip_enable\">"
          "<option value=\"0\" %s>DHCP</option>"
          "<option value=\"1\" %s>Static</option></select>",
          g_persistent.wifiStaticEnable ? "" : "selected",
          g_persistent.wifiStaticEnable ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>Static IP:<input type=\"text\" name=\"static_ip\" value=\"%s\" maxlength=\"15\" size=\"25\">",
          g_persistent.wifiStaticIp);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>Netmask:<input type=\"text\" name=\"static_netmask\" value=\"%s\" maxlength=\"15\" size=\"25\">",
          g_persistent.wifiStaticNetmask);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>Gateway:<input type=\"text\" name=\"static_gateway\" value=\"%s\" maxlength=\"15\" size=\"25\">",
          g_persistent.wifiStaticGateway);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>DNS:<input type=\"text\" name=\"static_dns\" value=\"%s\" maxlength=\"15\" size=\"25\">",
          g_persistent.wifiStaticDns);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "</fieldset><br>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Power: the P1 port gives at most 250 mA, and WiFi transmission is the
  // largest load
  sprintf(buf, "<fieldset><legend>Power (P1 supply, at most 250 mA)</legend>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "Max transmit power (dBm, 2-20):<input type=\"number\" name=\"tx_power\" value=\"%u\" min=\"2\" "
          "max=\"20\" size=\"5\"><br><small>Lower draws less current at each transmission. Raise it if the "
          "connection is poor. Applied at once.</small>",
          g_persistent.wifiTxPower);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>Radio start delay after power-up (ms, 0-5000):<input type=\"number\" name=\"radio_delay\" "
          "value=\"%u\" min=\"0\" max=\"5000\" size=\"5\"><br><small>Lets the reservoir capacitor charge "
          "before WiFi starts. Used at the next power-up.</small>",
          g_persistent.radioDelay);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "</fieldset><br>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<fieldset><legend>Available WiFi Networks (Click SSID to copy to Primary/Secondary)</legend>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  uint16_t count = 5;
  wifi_ap_record_t ap_info[5];
  uint16_t ap_count = 0;
  memset(ap_info, 0, sizeof(ap_info));

  // Define scan configuration
  wifi_scan_config_t scan_config = {
    .ssid        = NULL,
    .bssid       = NULL,
    .channel     = 0, // Scan all channels
    .show_hidden = false,
    .scan_type   = WIFI_SCAN_TYPE_ACTIVE
    // .scan_time = {
    //     .active = {
    //         .min = 100,
    //         .max = 400
    //     }
    //}
  };

  ESP_LOGI(TAG, "WiFi scan start");

  // Start WiFi scan with configuration
  rv = esp_wifi_scan_start(&scan_config, true);
  // rv = esp_wifi_scan_start(NULL, true);
  if (rv != ESP_OK) {
    ESP_LOGE(TAG, "WiFi scan failed: %s", esp_err_to_name(rv));
    sprintf(buf, "WiFi scan failed: %s<br>", esp_err_to_name(rv));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    rv = ESP_FAIL; // Abort further processing on failure
    goto wifi_scan_done;
  }

  // Retrieve scan results
  rv = esp_wifi_scan_get_ap_records(&count, ap_info);
  if (rv != ESP_OK) {
    ESP_LOGE(TAG, "Failed to get AP records: %s", esp_err_to_name(rv));
    sprintf(buf, "Failed to get AP records: %s<br>", esp_err_to_name(rv));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    rv = ESP_FAIL; // Abort further processing on failure
    goto wifi_scan_done;
  }

  ESP_LOGI(TAG, "Number of access points found: %u", count);

  rv = esp_wifi_scan_get_ap_num(&ap_count);
  if (rv != ESP_OK) {
    ESP_LOGE(TAG, "Failed to get AP count: %s", esp_err_to_name(rv));
    sprintf(buf, "Failed to get AP count: %s<br>", esp_err_to_name(rv));
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    rv = ESP_FAIL; // Abort further processing on failure
    goto wifi_scan_done;
  }

  ap_count = count;

  // Log and send total AP count
  // if (ap_count == 0) {
  //   ESP_LOGW(TAG, "No access points found");
  //   sprintf(buf, "<b>No access points found</b><br>");
  //   httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  //   rv = ESP_FAIL; // Abort further processing on failure
  //   goto wifi_scan_done;
  // }

  sprintf(buf, "<b>Total APs scanned</b> = %u<br><br>", ap_count);
  ESP_LOGI(TAG, "Total APs scanned = %u", ap_count);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Send details of each AP
  for (int i = 0; (i < 5) && (i < ap_count); i++) {
    sprintf(buf, "<b>SSID</b> = %s<br>", ap_info[i].ssid);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    sprintf(buf, "<b>RSSI</b> = %d<br>", ap_info[i].rssi);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    print_auth_mode(req, buf, ap_info[i].authmode);
    if (ap_info[i].authmode != WIFI_AUTH_WEP) {
      print_cipher_type(req, buf, ap_info[i].pairwise_cipher, ap_info[i].group_cipher);
    }
    sprintf(buf, "Channel = %d<br><hr>", ap_info[i].primary);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }

wifi_scan_done:

  sprintf(buf, "</fieldset><br>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\">Save Configuration</button>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "</fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<br><div><form id=rescan class=\"button\" action='/cfgwifi' method='get'>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"button\">Rescan Networks</button></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return rv;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_wifi_get_handler
//

// Network settings that need a reconnect when they change
typedef struct {
  char priSsid[sizeof(g_persistent.wifiPrimarySsid)];
  char priPass[sizeof(g_persistent.wifiPrimaryPassword)];
  char secSsid[sizeof(g_persistent.wifiSecondarySsid)];
  char secPass[sizeof(g_persistent.wifiSecondaryPassword)];
  uint8_t staticEnable;
  char ip[sizeof(g_persistent.wifiStaticIp)];
  char mask[sizeof(g_persistent.wifiStaticNetmask)];
  char gw[sizeof(g_persistent.wifiStaticGateway)];
  char dns[sizeof(g_persistent.wifiStaticDns)];
} wifi_net_snapshot_t;

static void
wifi_net_snapshot(wifi_net_snapshot_t *s)
{
  memset(s, 0, sizeof(*s));
  strncpy(s->priSsid, g_persistent.wifiPrimarySsid, sizeof(s->priSsid) - 1);
  strncpy(s->priPass, g_persistent.wifiPrimaryPassword, sizeof(s->priPass) - 1);
  strncpy(s->secSsid, g_persistent.wifiSecondarySsid, sizeof(s->secSsid) - 1);
  strncpy(s->secPass, g_persistent.wifiSecondaryPassword, sizeof(s->secPass) - 1);
  s->staticEnable = g_persistent.wifiStaticEnable;
  strncpy(s->ip, g_persistent.wifiStaticIp, sizeof(s->ip) - 1);
  strncpy(s->mask, g_persistent.wifiStaticNetmask, sizeof(s->mask) - 1);
  strncpy(s->gw, g_persistent.wifiStaticGateway, sizeof(s->gw) - 1);
  strncpy(s->dns, g_persistent.wifiStaticDns, sizeof(s->dns) - 1);
}

static esp_err_t
do_config_wifi_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;
  bool net_changed = false;
  wifi_net_snapshot_t before, after;

  wifi_net_snapshot(&before);

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char *param = malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        return ESP_ERR_NO_MEM;
        free(param);
      }

      // Primary SSID
      if (ESP_OK == (rv = httpd_query_key_value(buf, "primary_ssid", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => primary_ssid=%s", pdecoded);
        strncpy(g_persistent.wifiPrimarySsid, pdecoded, sizeof(g_persistent.wifiPrimarySsid) - 1);
        g_persistent.wifiPrimarySsid[sizeof(g_persistent.wifiPrimarySsid) - 1] = '\0';
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "wifiPriSsid", g_persistent.wifiPrimarySsid);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update primary SSID [%s]", esp_err_to_name(rv));
        }
      }

      // Primary Password
      if (ESP_OK == (rv = httpd_query_key_value(buf, "primary_password", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => primary_password");
        strncpy(g_persistent.wifiPrimaryPassword, pdecoded, sizeof(g_persistent.wifiPrimaryPassword) - 1);
        g_persistent.wifiPrimaryPassword[sizeof(g_persistent.wifiPrimaryPassword) - 1] = '\0';
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "wifiPriPass", g_persistent.wifiPrimaryPassword);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update primary password [%s]", esp_err_to_name(rv));
        }
      }

      // Secondary SSID
      if (ESP_OK == (rv = httpd_query_key_value(buf, "secondary_ssid", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => secondary_ssid=%s", pdecoded);
        strncpy(g_persistent.wifiSecondarySsid, pdecoded, sizeof(g_persistent.wifiSecondarySsid) - 1);
        g_persistent.wifiSecondarySsid[sizeof(g_persistent.wifiSecondarySsid) - 1] = '\0';
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "wifiSecSsid", g_persistent.wifiSecondarySsid);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update secondary SSID [%s]", esp_err_to_name(rv));
        }
      }

      // Secondary Password
      if (ESP_OK == (rv = httpd_query_key_value(buf, "secondary_password", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => secondary_password");
        strncpy(g_persistent.wifiSecondaryPassword, pdecoded, sizeof(g_persistent.wifiSecondaryPassword) - 1);
        g_persistent.wifiSecondaryPassword[sizeof(g_persistent.wifiSecondaryPassword) - 1] = '\0';
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "wifiSecPass", g_persistent.wifiSecondaryPassword);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update secondary password [%s]", esp_err_to_name(rv));
        }
      }

      // IP assignment mode (0 = DHCP, 1 = static)
      if (ESP_OK == (rv = httpd_query_key_value(buf, "static_ip_enable", param, WEBPAGE_PARAM_SIZE))) {
        g_persistent.wifiStaticEnable = (0 == strcmp(param, "1")) ? 1 : 0;
        rv                            = nvs_set_u8(g_nvsHandle, "wifiStaIpEn", g_persistent.wifiStaticEnable);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update static IP enable [%s]", esp_err_to_name(rv));
        }
      }

      // Static IP address
      if (ESP_OK == (rv = httpd_query_key_value(buf, "static_ip", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        strncpy(g_persistent.wifiStaticIp, pdecoded, sizeof(g_persistent.wifiStaticIp) - 1);
        g_persistent.wifiStaticIp[sizeof(g_persistent.wifiStaticIp) - 1] = '\0';
        free(pdecoded);
        rv = nvs_set_str(g_nvsHandle, "wifiStaIp", g_persistent.wifiStaticIp);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update static IP [%s]", esp_err_to_name(rv));
        }
      }

      // Static netmask
      if (ESP_OK == (rv = httpd_query_key_value(buf, "static_netmask", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        strncpy(g_persistent.wifiStaticNetmask, pdecoded, sizeof(g_persistent.wifiStaticNetmask) - 1);
        g_persistent.wifiStaticNetmask[sizeof(g_persistent.wifiStaticNetmask) - 1] = '\0';
        free(pdecoded);
        rv = nvs_set_str(g_nvsHandle, "wifiStaMask", g_persistent.wifiStaticNetmask);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update static netmask [%s]", esp_err_to_name(rv));
        }
      }

      // Static gateway
      if (ESP_OK == (rv = httpd_query_key_value(buf, "static_gateway", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        strncpy(g_persistent.wifiStaticGateway, pdecoded, sizeof(g_persistent.wifiStaticGateway) - 1);
        g_persistent.wifiStaticGateway[sizeof(g_persistent.wifiStaticGateway) - 1] = '\0';
        free(pdecoded);
        rv = nvs_set_str(g_nvsHandle, "wifiStaGw", g_persistent.wifiStaticGateway);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update static gateway [%s]", esp_err_to_name(rv));
        }
      }

      // Static DNS server
      if (ESP_OK == (rv = httpd_query_key_value(buf, "static_dns", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        strncpy(g_persistent.wifiStaticDns, pdecoded, sizeof(g_persistent.wifiStaticDns) - 1);
        g_persistent.wifiStaticDns[sizeof(g_persistent.wifiStaticDns) - 1] = '\0';
        free(pdecoded);
        rv = nvs_set_str(g_nvsHandle, "wifiStaDns", g_persistent.wifiStaticDns);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update static DNS [%s]", esp_err_to_name(rv));
        }
      }

      // Maximum transmit power (dBm)
      if (ESP_OK == (rv = httpd_query_key_value(buf, "tx_power", param, WEBPAGE_PARAM_SIZE))) {
        int dbm = atoi(param);
        if ((dbm >= 2) && (dbm <= 20)) {
          g_persistent.wifiTxPower = (uint8_t) dbm;
          rv                       = nvs_set_u8(g_nvsHandle, "wifiTxPower", g_persistent.wifiTxPower);
          if (rv != ESP_OK) {
            ESP_LOGE(TAG, "Failed to update transmit power [%s]", esp_err_to_name(rv));
          }
          smp1_wifi_apply_tx_power();
        }
      }

      // Radio start delay after power-up (ms)
      if (ESP_OK == (rv = httpd_query_key_value(buf, "radio_delay", param, WEBPAGE_PARAM_SIZE))) {
        int ms = atoi(param);
        if ((ms >= 0) && (ms <= 5000)) {
          g_persistent.radioDelay = (uint16_t) ms;
          rv                      = nvs_set_u16(g_nvsHandle, "radioDelay", g_persistent.radioDelay);
          if (rv != ESP_OK) {
            ESP_LOGE(TAG, "Failed to update radio delay [%s]", esp_err_to_name(rv));
          }
        }
      }

      rv = nvs_commit(g_nvsHandle);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit updates to nvs\n");
      }

      free(param);
    }

    free(buf);
  }

  wifi_net_snapshot(&after);
  net_changed = (0 != memcmp(&before, &after, sizeof(before)));
  secure_zero(&before, sizeof(before)); // Holds passwords
  secure_zero(&after, sizeof(after));

  const char *resp_str =
    net_changed
      ? "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"5;url=cfgwifi\" "
        "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">Saving WiFi configuration...<br>"
        "Device will apply network settings and reconnect.<br>If the IP address changed, open the page at the "
        "new address.</h2></body></html>"
      : "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"2;url=cfgwifi\" "
        "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">Saving WiFi configuration..."
        "</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  // Reconnect with the new network settings once the reply has been sent
  if (net_changed) {
    rv = smp1_reconfigure_wifi_sta_later(1000);
    if (ESP_OK != rv) {
      ESP_LOGE(TAG, "Could not schedule the WiFi reconnect: %s", esp_err_to_name(rv));
    }
  }

  return ESP_OK;
}

// ----------------------------------------------------------------------------

///////////////////////////////////////////////////////////////////////////////
// config_vscplink_get_handler
//

static esp_err_t
config_vscplink_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  // char *temp;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "VSCP Link Srv Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfgvscplink' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Enable
  sprintf(buf, "<input type=\"checkbox\" name=\"enable\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "%s><label for=\"lr\"> Enable</label><br>", g_persistent.enableVscpLink ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<input type=\"checkbox\" name=\"hbeat\" value=\"true\" %s><label> Send heartbeat (every minute)</label><br>",
          g_persistent.bLinkHbeat ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<br>Port:<input type=\"text\" name=\"port\" value=\"%d\" >", g_persistent.vscplinkPort);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Username:<input type=\"text\" name=\"user\" value=\"%s\" >", g_persistent.vscplinkUser);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Password:<input type=\"password\" name=\"password\" value=\"%s\" >", g_persistent.vscplinkPw);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // TLS
  sprintf(buf,
          "<input type=\"checkbox\" name=\"tls\" value=\"true\" %s><label for=\"lr\"> Use TLS "
          "(encrypted; clients must connect with TLS)</label><br>",
          g_persistent.vscplinkTls ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Certificate fingerprint, so a client can check it is talking to this node
  char *fp = (char *) malloc(LINKTLS_FINGERPRINT_LEN + 1);
  if ((NULL != fp) && (ESP_OK == linktls_fingerprint(fp, LINKTLS_FINGERPRINT_LEN + 1))) {
    httpd_resp_send_chunk(req,
                          "<div><p>TLS certificate SHA-256 fingerprint (compare it with what your client "
                          "shows the first time it connects):</p><p style=\"font-family:monospace;"
                          "word-break:break-all\">",
                          HTTPD_RESP_USE_STRLEN);
    httpd_resp_send_chunk(req, fp, HTTPD_RESP_USE_STRLEN);
    httpd_resp_send_chunk(req,
                          "</p><form class=\"button\" action='/docfgvscplink' method='get' "
                          "onsubmit=\"return confirm('Make a new certificate? Clients that trust the old "
                          "one must be told the new fingerprint.')\"><input type=\"hidden\" name=\"newcert\" "
                          "value=\"1\"><button class=\"bred\">New certificate</button></form></div>",
                          HTTPD_RESP_USE_STRLEN);
  }
  free(fp);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_vscplink_get_handler
//

static esp_err_t
do_config_vscplink_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char *param = malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        free(buf);
        return ESP_ERR_NO_MEM;
      }

      // "New certificate" button: only that, leave the other settings alone
      if (ESP_OK == httpd_query_key_value(buf, "newcert", param, WEBPAGE_PARAM_SIZE)) {
        rv = linktls_new_certificate();
        ESP_LOGW(TAG, "New TLS certificate for the link server: %s", esp_err_to_name(rv));
        free(param);
        free(buf);
        const char *resp =
          "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"2;url=cfgvscplink\" "
          "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">making a new certificate..."
          "</h2></body></html>";
        httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
      }

      // Enable
      if (ESP_OK == (rv = httpd_query_key_value(buf, "enable", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => enable=%s", param);
        g_persistent.enableVscpLink = (NULL != strstr(param, "true"));
      }
      else {
        g_persistent.enableVscpLink = false;
      }

      // Write changed value to persistent storage (same key as the loader)
      rv = nvs_set_u8(g_nvsHandle, "enableVscpLink", g_persistent.enableVscpLink);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update vscp link srv enable [%s]", esp_err_to_name(rv));
      }

      // Heartbeat (an unchecked box is not sent)
      g_persistent.bLinkHbeat =
        (ESP_OK == httpd_query_key_value(buf, "hbeat", param, WEBPAGE_PARAM_SIZE)) && (NULL != strstr(param, "true"));
      if (ESP_OK != nvs_set_u8(g_nvsHandle, "hbeat", g_persistent.bLinkHbeat)) {
        ESP_LOGE(TAG, "Failed to update VSCP link server heartbeat");
      }

      // TLS, used from the next connection on
      g_persistent.vscplinkTls = (ESP_OK == httpd_query_key_value(buf, "tls", param, WEBPAGE_PARAM_SIZE)) &&
                                 (NULL != strstr(param, "true"));
      rv = nvs_set_u8(g_nvsHandle, "vscplinkTls", g_persistent.vscplinkTls);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update vscp link srv TLS [%s]", esp_err_to_name(rv));
      }

      // port
      if (ESP_OK == (rv = httpd_query_key_value(buf, "port", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => port=%s", param);
        g_persistent.vscplinkPort = atoi(param);
        // Write changed value to persistent storage
        rv = nvs_set_u16(g_nvsHandle, "vscplinkPort", g_persistent.vscplinkPort);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update VSCP link srv port [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting VSCP link srv port => rv=%d", rv);
      }

      // username
      if (ESP_OK == (rv = httpd_query_key_value(buf, "user", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => user=%s", pdecoded);
        strncpy(g_persistent.vscplinkUser, pdecoded, sizeof(g_persistent.vscplinkUser) - 1);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "vscplinkUser", g_persistent.vscplinkUser);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update VSCP link srv user [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting VSCP link srv username => rv=%d", rv);
      }

      // password
      if (ESP_OK == (rv = httpd_query_key_value(buf, "password", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => password (not logged)");
        strncpy(g_persistent.vscplinkPw, pdecoded, sizeof(g_persistent.vscplinkPw) - 1);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "vscplinkPw", g_persistent.vscplinkPw);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update VSCP link srv password err=%02X [%s]", rv, esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting VSCP link srv password => rv=%d", rv);
      }

      rv = nvs_commit(g_nvsHandle);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit updates to nvs\n");
      }

      free(param);
    }

    free(buf);
  }
  const char *resp_str =
    "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=cfgvscplink\" "
    "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">saving module data...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// config_openbox_get_handler
//
// Open box alert: Hall sensor settings and the present reading.
//

static esp_err_t
config_openbox_get_handler(httpd_req_t *req)
{
  char *buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }
  const esp_app_desc_t *appDescr = esp_app_get_description();

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Open box alert");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Present state
  int mv = -1;
  char err[64];
  openbox_state_t st = openbox_status(&mv, err, sizeof(err));
  if (!g_persistent.obEnable) {
    sprintf(buf, "<p>Box: <b>not watched</b> (alert off)</p>");
  }
  else if (err[0]) {
    sprintf(buf, "<p>Box: <b>unknown</b>. Problem: %s</p>", err);
  }
  else if (mv < 0) {
    sprintf(buf, "<p>Box: <b>unknown</b> (no reading yet)</p>");
  }
  else {
    sprintf(buf,
            "<p>Box: <b>%s</b>. Sensor reading %d mV, %d mV from the no-magnet level. "
            "Reload the page to update.</p>",
            openbox_state_str(st),
            mv,
            abs(mv - (int) g_persistent.obNullMv));
  }
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfgopenbox' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<input type=\"checkbox\" name=\"enable\" value=\"true\" %s><label for=\"lr\"> Enable: send an Alarm when "
          "the box is opened and an Alarm reset when it is closed</label><br>",
          g_persistent.obEnable ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>Sensor GPIO (an ADC1 pin; board rev D: 3):<input type=\"number\" name=\"gpio\" min=\"0\" max=\"%d\" "
          "value=\"%d\">",
          SOC_GPIO_PIN_COUNT - 1,
          g_persistent.obGpio);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "No-magnet level, mV:<input type=\"number\" name=\"null\" min=\"0\" max=\"3300\" value=\"%u\">"
          "Threshold, mV (the box counts as open when the reading is closer than this to the no-magnet "
          "level):<input type=\"number\" name=\"thr\" min=\"40\" max=\"2000\" value=\"%u\">",
          g_persistent.obNullMv,
          g_persistent.obThresholdMv);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "Alarm byte:<input type=\"number\" name=\"abyte\" min=\"0\" max=\"255\" value=\"%u\">"
          "Zone:<input type=\"number\" name=\"zone\" min=\"0\" max=\"255\" value=\"%u\">"
          "Subzone:<input type=\"number\" name=\"subzone\" min=\"0\" max=\"255\" value=\"%u\">",
          g_persistent.obAlarmByte,
          g_persistent.obZone,
          g_persistent.obSubzone);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Learn the no-magnet level
  if (g_persistent.obEnable && (mv >= 0)) {
    sprintf(buf,
            "<div><p>To set the no-magnet level, open the box (or take the magnet away) and press:</p>"
            "<form class=\"button\" action='/docfgopenbox' method='get'><input type=\"hidden\" name=\"learn\" "
            "value=\"1\"><button class=\"byell\">Use the present reading (%d mV) as no-magnet level</button>"
            "</form></div>",
            mv);
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);
  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_openbox_get_handler
//

// Number from the query, kept within min..max. Returns false if missing.
static bool
query_int(const char *query, const char *key, int min, int max, int *out)
{
  char val[16];
  if (ESP_OK != httpd_query_key_value(query, key, val, sizeof(val))) {
    return false;
  }
  char *end = NULL;
  long v    = strtol(val, &end, 10);
  if ((end == val) || (v < min) || (v > max)) {
    return false;
  }
  *out = (int) v;
  return true;
}

static esp_err_t
do_config_openbox_get_handler(httpd_req_t *req)
{
  char msg[96] = "saving open box settings...";
  size_t len   = httpd_req_get_url_query_len(req) + 1;

  if (len > 1) {
    char *q = (char *) malloc(len);
    if (NULL == q) {
      return ESP_ERR_NO_MEM;
    }
    if (ESP_OK == httpd_req_get_url_query_str(req, q, len)) {
      char val[16];
      int v;
      if (ESP_OK == httpd_query_key_value(q, "learn", val, sizeof(val))) {
        int mv = -1;
        openbox_status(&mv, NULL, 0);
        if (mv >= 0) {
          g_persistent.obNullMv = (uint16_t) mv;
          nvs_set_u16(g_nvsHandle, "obNullMv", g_persistent.obNullMv);
          snprintf(msg, sizeof(msg), "no-magnet level set to %d mV", mv);
        }
        else {
          snprintf(msg, sizeof(msg), "no reading: level not changed");
        }
      }
      else {
        g_persistent.obEnable =
          (ESP_OK == httpd_query_key_value(q, "enable", val, sizeof(val))) && (NULL != strstr(val, "true"));
        if (query_int(q, "gpio", 0, SOC_GPIO_PIN_COUNT - 1, &v)) {
          g_persistent.obGpio = (uint8_t) v;
        }
        if (query_int(q, "null", 0, 3300, &v)) {
          g_persistent.obNullMv = (uint16_t) v;
        }
        if (query_int(q, "thr", 40, 2000, &v)) {
          g_persistent.obThresholdMv = (uint16_t) v;
        }
        if (query_int(q, "abyte", 0, 255, &v)) {
          g_persistent.obAlarmByte = (uint8_t) v;
        }
        if (query_int(q, "zone", 0, 255, &v)) {
          g_persistent.obZone = (uint8_t) v;
        }
        if (query_int(q, "subzone", 0, 255, &v)) {
          g_persistent.obSubzone = (uint8_t) v;
        }
        esp_err_t rv = nvs_set_u8(g_nvsHandle, "obEnable", g_persistent.obEnable);
        rv |= nvs_set_u8(g_nvsHandle, "obGpio", g_persistent.obGpio);
        rv |= nvs_set_u16(g_nvsHandle, "obNullMv", g_persistent.obNullMv);
        rv |= nvs_set_u16(g_nvsHandle, "obThreshMv", g_persistent.obThresholdMv);
        rv |= nvs_set_u8(g_nvsHandle, "obAlarmByte", g_persistent.obAlarmByte);
        rv |= nvs_set_u8(g_nvsHandle, "obZone", g_persistent.obZone);
        rv |= nvs_set_u8(g_nvsHandle, "obSubzone", g_persistent.obSubzone);
        if (ESP_OK != rv) {
          ESP_LOGE(TAG, "Failed to save open box settings");
        }
      }
      if (ESP_OK != nvs_commit(g_nvsHandle)) {
        ESP_LOGE(TAG, "Failed to commit open box settings");
      }
    }
    free(q);
  }

  char resp[sizeof(WEBPAGE_STYLE_CSS) + 320];
  snprintf(resp,
           sizeof(resp),
           "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"2;url=cfgopenbox\" "
           "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">%s</h2></body></html>",
           msg);
  httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
  return ESP_OK;
}

// ----------------------------------------------------------------------------

///////////////////////////////////////////////////////////////////////////////
// config_mqtt_get_handler
//

static esp_err_t
config_mqtt_get_handler(httpd_req_t *req)
{
  char *buf;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "MQTT Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfgmqtt' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Enable
  sprintf(buf, "<input type=\"checkbox\" name=\"enable\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "%s><label for=\"lr\"> Enable</label><br>", g_persistent.enableMqtt ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<input type=\"checkbox\" name=\"hbeat\" value=\"true\" %s><label> Send heartbeat (every minute)</label><br>",
          g_persistent.bMqttHbeat ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br><br>Host: (without mqtt:// or other prefix)<input type=\"text\" name=\"url\" value=\"%s\" >",
          g_persistent.mqttUrl);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Port:<input type=\"text\" name=\"port\" value=\"%d\" >", g_persistent.mqttPort);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Client id:<input type=\"text\" name=\"client\" value=\"%s\" >", g_persistent.mqttClientId);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Username:<input type=\"text\" name=\"user\" value=\"%s\" >", g_persistent.mqttUser);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Password:<input type=\"password\" name=\"password\" value=\"%s\" >", g_persistent.mqttPw);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Subscribe:<input type=\"text\" name=\"sub\" value=\"%s\" >", g_persistent.mqttSubTopic);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Publish:<input type=\"text\" name=\"pub\" value=\"%s\" >", g_persistent.mqttPubTopic);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // MQTT format
  sprintf(buf, "<br>MQTT format:<select name=\"format\">");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<option value=\"0\" %s>JSON</option>", (g_persistent.mqttFormat == MQTT_FORMAT_JSON) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<option value=\"1\" %s>XML</option>", (g_persistent.mqttFormat == MQTT_FORMAT_XML) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<option value=\"2\" %s>String</option>",
          (g_persistent.mqttFormat == MQTT_FORMAT_STRING) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<option value=\"3\" %s>Binary</option>",
          (g_persistent.mqttFormat == MQTT_FORMAT_BINARY) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "</select>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // QoS selection
  sprintf(buf, "<br>QoS:<select name=\"qos\">");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "<option value=\"0\" %s>0 - At most once</option>", g_persistent.mqttQos == 0 ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "<option value=\"1\" %s>1 - At least once</option>", g_persistent.mqttQos == 1 ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "<option value=\"2\" %s>2 - Exactly once</option>", g_persistent.mqttQos == 2 ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "</select>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Retain flag
  sprintf(buf,
          " <input type=\"checkbox\" name=\"retain\" value=\"true\" %s><label> Retain</label>",
          g_persistent.mqttRetain ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<br><br><fieldset><legend>TLS/SSL Configuration</legend>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Enable TLS
  sprintf(buf, "<input type=\"checkbox\" name=\"enable_tls\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "%s><label for=\"tls\"> Enable TLS/SSL</label>", g_persistent.enableMqttTls ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br><br>CA Certificate (PEM):<br><textarea name=\"ca_cert\" rows=\"6\" cols=\"60\">%s</textarea>",
          g_persistent.mqttCaCert);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>Client Certificate (PEM):<br><textarea name=\"client_cert\" rows=\"6\" cols=\"60\">%s</textarea>",
          g_persistent.mqttClientCert);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br>Client Private Key (PEM):<br><textarea name=\"client_key\" rows=\"6\" cols=\"60\">%s</textarea>",
          g_persistent.mqttClientKey);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "</fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_mqtt_get_handler
//

static esp_err_t
do_config_mqtt_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char *param = (char *) malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        return ESP_ERR_NO_MEM;
        free(param);
      }

      // Enable
      if (ESP_OK == (rv = httpd_query_key_value(buf, "enable", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => enable=%s", param);
        if (NULL != strstr(param, "true")) {
          g_persistent.enableMqtt = true;
        }
      }
      else {
        g_persistent.enableMqtt = false;
      }

      // Write changed value to persistent storage
      nvs_set_u8(g_nvsHandle, "enableMqtt", g_persistent.enableMqtt);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update MQTT enable [%s]", esp_err_to_name(rv));
      }

      // Heartbeat (an unchecked box is not sent)
      g_persistent.bMqttHbeat =
        (ESP_OK == httpd_query_key_value(buf, "hbeat", param, WEBPAGE_PARAM_SIZE)) && (NULL != strstr(param, "true"));
      if (ESP_OK != nvs_set_u8(g_nvsHandle, "hbeat", g_persistent.bMqttHbeat)) {
        ESP_LOGE(TAG, "Failed to update MQTT heartbeat");
      }

      // url
      if (ESP_OK == (rv = httpd_query_key_value(buf, "url", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => url=%s", pdecoded);
        strncpy(g_persistent.mqttUrl, pdecoded, sizeof(g_persistent.mqttUrl) - 1);
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "mqttUrl", g_persistent.mqttUrl);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT url [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT URL => rv=%d", rv);
      }

      // port
      if (ESP_OK == (rv = httpd_query_key_value(buf, "port", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => port=%s", param);
        g_persistent.mqttPort = atoi(param);
        // Write changed value to persistent storage
        rv = nvs_set_u16(g_nvsHandle, "mqttPort", g_persistent.mqttPort);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT port [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT port => rv=%d", rv);
      }

      // clientid
      if (ESP_OK == (rv = httpd_query_key_value(buf, "client", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => clientid=%s", pdecoded);
        strncpy(g_persistent.mqttClientId, pdecoded, sizeof(g_persistent.mqttClientId) - 1);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "mqttClientId", g_persistent.mqttClientId);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT clientid [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT clientid => rv=%d", rv);
      }

      // user
      if (ESP_OK == (rv = httpd_query_key_value(buf, "user", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => user=%s", pdecoded);
        strncpy(g_persistent.mqttUser, pdecoded, sizeof(g_persistent.mqttUser) - 1);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "mqttUser", g_persistent.mqttUser);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT user [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT user => rv=%d", rv);
      }

      // password
      if (ESP_OK == (rv = httpd_query_key_value(buf, "password", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => password (not logged)");
        strncpy(g_persistent.mqttPw, pdecoded, sizeof(g_persistent.mqttPw) - 1);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "mqttPw", g_persistent.mqttPw);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT password [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT password => rv=%d", rv);
      }

      // Subscribe
      if (ESP_OK == (rv = httpd_query_key_value(buf, "sub", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => sub=%s", pdecoded);
        strncpy(g_persistent.mqttSubTopic, pdecoded, sizeof(g_persistent.mqttSubTopic) - 1);
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "mqttSubTopic", g_persistent.mqttSubTopic);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT sub [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT sub => rv=%d", rv);
      }

      // Publish
      if (ESP_OK == (rv = httpd_query_key_value(buf, "pub", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => pub=%s", pdecoded);
        strncpy(g_persistent.mqttPubTopic, pdecoded, sizeof(g_persistent.mqttPubTopic) - 1);
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "mqttPubTopic", g_persistent.mqttPubTopic);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT pub [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT pub => rv=%d", rv);
      }

      // QoS
      if (ESP_OK == (rv = httpd_query_key_value(buf, "qos", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => qos=%s", param);
        g_persistent.mqttQos = atoi(param);
        // Clamp to valid range (0-2)
        if (g_persistent.mqttQos > 2) {
          g_persistent.mqttQos = 0;
        }
        // Write changed value to persistent storage
        rv = nvs_set_u8(g_nvsHandle, "mqttQos", g_persistent.mqttQos);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT QoS [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT QoS => rv=%d", rv);
      }

      // Retain
      if (ESP_OK == (rv = httpd_query_key_value(buf, "retain", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => retain=%s", param);
        if (NULL != strstr(param, "true")) {
          g_persistent.mqttRetain = true;
        }
      }
      else {
        g_persistent.mqttRetain = false;
      }

      // MQTT format
      if (ESP_OK == (rv = httpd_query_key_value(buf, "format", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => format=%s", param);
        g_persistent.mqttFormat = atoi(param);
        // Clamp to valid range (0-3)
        if (g_persistent.mqttFormat > 3) {
          g_persistent.mqttFormat = MQTT_FORMAT_JSON;
        }
        // Write changed value to persistent storage
        rv = nvs_set_u8(g_nvsHandle, "mqttFormat", g_persistent.mqttFormat);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT format [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT format => rv=%d", rv);
      }

      // Enable TLS
      if (ESP_OK == (rv = httpd_query_key_value(buf, "enable_tls", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => enable_tls=%s", param);
        if (NULL != strstr(param, "true")) {
          g_persistent.enableMqttTls = true;
        }
      }
      else {
        g_persistent.enableMqttTls = false;
      }

      // Write changed value to persistent storage
      rv = nvs_set_u8(g_nvsHandle, "enableMqttTls", g_persistent.enableMqttTls);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update MQTT TLS enable [%s]", esp_err_to_name(rv));
      }

      // CA Certificate
      if (ESP_OK == (rv = httpd_query_key_value(buf, "ca_cert", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => ca_cert (length=%d)", strlen(pdecoded));
        strncpy(g_persistent.mqttCaCert, pdecoded, sizeof(g_persistent.mqttCaCert) - 1);
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "mqttCaCert", g_persistent.mqttCaCert);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT CA cert [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT CA cert => rv=%d", rv);
      }

      // Client Certificate
      if (ESP_OK == (rv = httpd_query_key_value(buf, "client_cert", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => client_cert (length=%d)", strlen(pdecoded));
        strncpy(g_persistent.mqttClientCert, pdecoded, sizeof(g_persistent.mqttClientCert) - 1);
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "mqttClientCert", g_persistent.mqttClientCert);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT client cert [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT client cert => rv=%d", rv);
      }

      // Client Private Key
      if (ESP_OK == (rv = httpd_query_key_value(buf, "client_key", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => client_key (length=%d)", strlen(pdecoded));
        strncpy(g_persistent.mqttClientKey, pdecoded, sizeof(g_persistent.mqttClientKey) - 1);
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "mqttClientKey", g_persistent.mqttClientKey);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update MQTT client key [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT client key => rv=%d", rv);
      }

      // Write changed value to persistent storage
      rv = nvs_set_u8(g_nvsHandle, "mqttRetain", g_persistent.mqttRetain);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update MQTT retain [%s]", esp_err_to_name(rv));
      }

      rv = nvs_commit(g_nvsHandle);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit updates to nvs\n");
      }

      free(param);
    }

    free(buf);
  }
  const char *resp_str =
    "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=cfgmqtt\" "
    "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">saving module data...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

// ----------------------------------------------------------------------------

///////////////////////////////////////////////////////////////////////////////
// config_multicast_get_handler
//

static esp_err_t
config_multicast_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  // char *temp;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Multicast Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfgmulticast' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Enable
  sprintf(buf, "<input type=\"checkbox\" name=\"enable\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "%s><label for=\"lr\"> Enable</label>", g_persistent.enableMulticast ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<br><br>Multicast IP address (224.0.23.158):<input type=\"text\" name=\"url\" value=\"%s\" >",
          g_persistent.multicastUrl);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Port (9598):<input type=\"text\" name=\"port\" value=\"%d\" >", g_persistent.multicastPort);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "TTL:<input type=\"text\" name=\"ttl\" value=\"%d\" >", g_persistent.multicastTtl);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // bMcastEncrypt
  sprintf(buf, "<input type=\"checkbox\" name=\"bMcastEncrypt\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "%s><label for=\"lr\"> Enable Encryption</label>", g_persistent.bMcastEncrypt ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // bMcastHmac
  sprintf(buf,
          "<br><input type=\"checkbox\" name=\"bMcastHmac\" value=\"true\" %s><label> Authenticate (HMAC)</label>"
          "<br><small style=\"display:inline;margin:0\">With HMAC only authenticated frames are sent and accepted. They are always encrypted, and receivers need the security key and the HMAC key from the Module page.</small>",
          g_persistent.bMcastHmac ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<br><i>A heartbeat is sent every minute on port 9598.</i>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_multicast_get_handler
//

static esp_err_t
do_config_multicast_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char *param = (char *) malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        return ESP_ERR_NO_MEM;
        free(param);
      }

      // Enable
      if (ESP_OK == (rv = httpd_query_key_value(buf, "enable", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => enable=%s", param);
        if (NULL != strstr(param, "true")) {
          g_persistent.enableMulticast = true;
        }
      }
      else {
        g_persistent.enableMulticast = false;
      }

      // Write changed value to persistent storage
      nvs_set_u8(g_nvsHandle, "enableMulticast", g_persistent.enableMulticast);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update multicast enable [%s]", esp_err_to_name(rv));
      }

      // url
      if (ESP_OK == (rv = httpd_query_key_value(buf, "url", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => url=%s", pdecoded);
        strncpy(g_persistent.multicastUrl, pdecoded, sizeof(g_persistent.multicastUrl) - 1);
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "multicastUrl", g_persistent.multicastUrl);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update multicast address [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting multicast URL => rv=%d", rv);
      }

      // port
      if (ESP_OK == (rv = httpd_query_key_value(buf, "port", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => port=%s", param);
        g_persistent.multicastPort = atoi(param);
        // Write changed value to persistent storage
        rv = nvs_set_u16(g_nvsHandle, "multicastPort", g_persistent.multicastPort);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update multicast port [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting multicast port => rv=%d", rv);
      }

      // ttl
      if (ESP_OK == (rv = httpd_query_key_value(buf, "ttl", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => ttl=%s", param);
        g_persistent.multicastTtl = atoi(param);
        // Write changed value to persistent storage
        rv = nvs_set_u8(g_nvsHandle, "multicastTtl", g_persistent.multicastTtl);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update multicast ttl [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting multicast ttl => rv=%d", rv);
      }

      // EnableEncryption
      if (ESP_OK == (rv = httpd_query_key_value(buf, "bMcastEncrypt", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => bMcastEncrypt=%s", param);
        if (NULL != strstr(param, "true")) {
          g_persistent.bMcastEncrypt = true;
        }
      }
      else {
        g_persistent.bMcastEncrypt = false;
      }
      // Write changed value to persistent storage
      nvs_set_u8(g_nvsHandle, "bMcastEncrypt", g_persistent.bMcastEncrypt);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update multicast encryption enable [%s]", esp_err_to_name(rv));
      }

      // Authenticated frames (HMAC)
      g_persistent.bMcastHmac = (ESP_OK == httpd_query_key_value(buf, "bMcastHmac", param, WEBPAGE_PARAM_SIZE)) &&
                                (NULL != strstr(param, "true"));
      if (ESP_OK != nvs_set_u8(g_nvsHandle, "bMcastHmac", g_persistent.bMcastHmac)) {
        ESP_LOGE(TAG, "Failed to update multicast HMAC enable");
      }

      rv = nvs_commit(g_nvsHandle);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit updates to nvs\n");
      }

      free(param);
    }

    free(buf);
  }
  const char *resp_str =
    "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=cfgmulticast\" "
    "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">saving module data...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

// ----------------------------------------------------------------------------

///////////////////////////////////////////////////////////////////////////////
// config_udp_get_handler
//

static esp_err_t
config_udp_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  // char *temp;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "UDP Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfgudp' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // EnableUdpRx
  sprintf(buf, "<input type=\"checkbox\" name=\"enablerx\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    sprintf(buf,
      "%s><label for=\"lr\"> Enable RX</label><br>",
      g_persistent.enableUdpRx ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // EnableUdpTx
  sprintf(buf, "<input type=\"checkbox\" name=\"enabletx\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    sprintf(buf,
      "%s><label for=\"lr\"> Enable TX</label><br>",
      g_persistent.enableUdpTx ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<input type=\"checkbox\" name=\"hbeat\" value=\"true\" %s><label> Send heartbeat (every minute)</label><br>",
          g_persistent.bUdpHbeat ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, "<br>", HTTPD_RESP_USE_STRLEN);

  sprintf(
    buf,
    "Host <small style=\"display:inline;margin:0\"> (IPv4, hostname or udp://host)</small>:<input type=\"text\" name=\"url\" value=\"%s\" >",
    g_persistent.udpUrl);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    sprintf(buf,
      "Port <small style=\"display:inline;margin:0\"> (default:33333)</small>:<input type=\"text\" name=\"port\" value=\"%d\" >",
      g_persistent.udpPort);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // bUdpEncrypt
  sprintf(buf, "<input type=\"checkbox\" name=\"enableencryption\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "%s><label for=\"lr\"> Enable Encryption</label>", g_persistent.bUdpEncrypt ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // bUdpHmac
  sprintf(buf,
          "<br><input type=\"checkbox\" name=\"hmac\" value=\"true\" %s><label> Authenticate (HMAC)</label>"
          "<br><small style=\"display:inline;margin:0\">With HMAC only authenticated frames are sent and accepted. They are always encrypted, and receivers need the security key and the HMAC key from the Module page.</small>",
          g_persistent.bUdpHmac ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_udp_get_handler
//

static esp_err_t
do_config_udp_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char *param = (char *) malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        return ESP_ERR_NO_MEM;
        free(param);
      }

      // EnableRx
      if (ESP_OK == (rv = httpd_query_key_value(buf, "enablerx", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => enablerx=%s", param);
        if (NULL != strstr(param, "true")) {
          g_persistent.enableUdpRx = true;
        }
      }
      else {
        g_persistent.enableUdpRx = false;
      }

      // Write changed value to persistent storage
      nvs_set_u8(g_nvsHandle, "enableUdpRx", g_persistent.enableUdpRx);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update UDP rx enable [%s]", esp_err_to_name(rv));
      }

      // EnableTx
      if (ESP_OK == (rv = httpd_query_key_value(buf, "enabletx", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => enabletx=%s", param);
        if (NULL != strstr(param, "true")) {
          g_persistent.enableUdpTx = true;
        }
      }
      else {
        g_persistent.enableUdpTx = false;
      }

      // Write changed value to persistent storage
      nvs_set_u8(g_nvsHandle, "enableUdpTx", g_persistent.enableUdpTx);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update UDP tx enable [%s]", esp_err_to_name(rv));
      }

      // Heartbeat (an unchecked box is not sent)
      g_persistent.bUdpHbeat =
        (ESP_OK == httpd_query_key_value(buf, "hbeat", param, WEBPAGE_PARAM_SIZE)) && (NULL != strstr(param, "true"));
      if (ESP_OK != nvs_set_u8(g_nvsHandle, "hbeat", g_persistent.bUdpHbeat)) {
        ESP_LOGE(TAG, "Failed to update UDP heartbeat");
      }

      // url
      if (ESP_OK == (rv = httpd_query_key_value(buf, "url", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => url=%s", pdecoded);
        strncpy(g_persistent.udpUrl, pdecoded, sizeof(g_persistent.udpUrl) - 1);
        free(pdecoded);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "udpUrl", g_persistent.udpUrl);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update UDP url[%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT URL => rv=%d", rv);
      }

      // port
      if (ESP_OK == (rv = httpd_query_key_value(buf, "port", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => port=%s", param);
        g_persistent.udpPort = atoi(param);
        // Write changed value to persistent storage
        rv = nvs_set_u16(g_nvsHandle, "udpPort", g_persistent.udpPort);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update UDP port [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting MQTT port => rv=%d", rv);
      }

      // EnableEncryption
      if (ESP_OK == (rv = httpd_query_key_value(buf, "enableencryption", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => enableencryption=%s", param);
        if (NULL != strstr(param, "true")) {
          g_persistent.bUdpEncrypt = true;
        }
      }
      else {
        g_persistent.bUdpEncrypt = false;
      }
      // Write changed value to persistent storage
      nvs_set_u8(g_nvsHandle, "bUdpEncrypt", g_persistent.bUdpEncrypt);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update UDP encryption enable [%s]", esp_err_to_name(rv));
      }

      // Authenticated frames (HMAC)
      g_persistent.bUdpHmac = (ESP_OK == httpd_query_key_value(buf, "hmac", param, WEBPAGE_PARAM_SIZE)) &&
                              (NULL != strstr(param, "true"));
      if (ESP_OK != nvs_set_u8(g_nvsHandle, "bUdpHmac", g_persistent.bUdpHmac)) {
        ESP_LOGE(TAG, "Failed to update UDP HMAC enable");
      }

      rv = nvs_commit(g_nvsHandle);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit updates to nvs\n");
      }

      free(param);
    }

    free(buf);
  }
  const char *resp_str =
    "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=cfgudp\" "
    "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">saving module data...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

// ----------------------------------------------------------------------------

///////////////////////////////////////////////////////////////////////////////
// config_websockets_get_handler
//

static esp_err_t
config_websockets_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  // char *temp;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Websockets Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfgwebsockets' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Enable
  sprintf(buf, "<input type=\"checkbox\" name=\"enable\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "%s><label for=\"lr\"> Enable</label><br>", g_persistent.enableWebsock ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<input type=\"checkbox\" name=\"hbeat\" value=\"true\" %s><label> Send heartbeat (every minute)</label><br>",
          g_persistent.bWsHbeat ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<br>Port:<input type=\"text\" name=\"port\" value=\"%d\" >", g_persistent.websockPort);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Username:<input type=\"text\" name=\"user\" value=\"%s\" >", g_persistent.websockUser);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Password:<input type=\"password\" name=\"password\" value=\"%s\" >", g_persistent.websockPw);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_websockets_get_handler
//

static esp_err_t
do_config_websockets_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char *param = (char *) malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        return ESP_ERR_NO_MEM;
        free(param);
      }

      // Enable
      if (ESP_OK == (rv = httpd_query_key_value(buf, "enable", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => enable=%s", param);
        if (NULL != strstr(param, "true")) {
          g_persistent.enableWebsock = true;
        }
      }
      else {
        g_persistent.enableWebsock = false;
      }

      // Write changed value to persistent storage
      nvs_set_u8(g_nvsHandle, "enableWebsock", g_persistent.enableWebsock);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update Websockets enable [%s]", esp_err_to_name(rv));
      }

      // Heartbeat (an unchecked box is not sent)
      g_persistent.bWsHbeat =
        (ESP_OK == httpd_query_key_value(buf, "hbeat", param, WEBPAGE_PARAM_SIZE)) && (NULL != strstr(param, "true"));
      if (ESP_OK != nvs_set_u8(g_nvsHandle, "bWsHbeat", g_persistent.bWsHbeat)) {
        ESP_LOGE(TAG, "Failed to update websockets heartbeat");
      }

      // port
      if (ESP_OK == (rv = httpd_query_key_value(buf, "port", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => port=%s", param);
        g_persistent.websockPort = atoi(param);
        // Write changed value to persistent storage
        rv = nvs_set_u16(g_nvsHandle, "websockPort", g_persistent.websockPort);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update Websockets port [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting Websockets port => rv=%d", rv);
      }

      // user
      if (ESP_OK == (rv = httpd_query_key_value(buf, "user", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => user=%s", pdecoded);
        strncpy(g_persistent.websockUser, pdecoded, sizeof(g_persistent.websockUser) - 1);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "websockUser", g_persistent.websockUser);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update Websockets user[%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting Websockets user => rv=%d", rv);
      }

      // password
      if (ESP_OK == (rv = httpd_query_key_value(buf, "password", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => password (not logged)");
        strncpy(g_persistent.websockPw, pdecoded, sizeof(g_persistent.websockPw) - 1);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "websockPw", g_persistent.websockPw);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update Websockets password [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting Websockets password => rv=%d", rv);
      }

      rv = nvs_commit(g_nvsHandle);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit updates to nvs\n");
      }

      free(param);
    }

    free(buf);
  }
  const char *resp_str =
    "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=cfgwebsockets\" "
    "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">saving module data...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

// ----------------------------------------------------------------------------

///////////////////////////////////////////////////////////////////////////////
// config_web_get_handler
//

static esp_err_t
config_web_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  // char *temp;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Module web interface");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfgweb' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Port:<input type=\"text\" name=\"port\" value=\"%d\" >", g_persistent.webPort);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Username:<input type=\"text\" name=\"user\" value=\"%s\" >", g_persistent.webUser);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Password:<input type=\"password\" name=\"password\" value=\"%s\" >", g_persistent.webPassword);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_web_get_handler
//

static esp_err_t
do_config_web_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char *param = malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        return ESP_ERR_NO_MEM;
        free(param);
      }

      // port
      if (ESP_OK == (rv = httpd_query_key_value(buf, "port", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => port=%s", param);
        g_persistent.webPort = atoi(param);
        // Write changed value to persistent storage
        rv = nvs_set_u16(g_nvsHandle, "webPort", g_persistent.webPort);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update Web interface port");
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting Web interface port => rv=%d", rv);
      }

      // user
      if (ESP_OK == (rv = httpd_query_key_value(buf, "user", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => user=%s", pdecoded);
        strncpy(g_persistent.webUser, pdecoded, sizeof(g_persistent.webUser) - 1);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "webUser", g_persistent.webUser);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update Web interface user");
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting Web interface user => rv=%d", rv);
      }

      // password
      if (ESP_OK == (rv = httpd_query_key_value(buf, "password", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => password (not logged)");
        strncpy(g_persistent.webPassword, pdecoded, sizeof(g_persistent.webPassword) - 1);
        // Write changed value to persistent storage
        rv = nvs_set_str(g_nvsHandle, "webPassword", g_persistent.webPassword);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update Web interface password");
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting Web interface password => rv=%d", rv);
      }

      rv = nvs_commit(g_nvsHandle);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to commit updates to nvs\n");
      }

      free(param);
    }

    free(buf);
  }
  const char *resp_str =
    "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=cfgweb\" "
    "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">saving module data...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

// ----------------------------------------------------------------------------

///////////////////////////////////////////////////////////////////////////////
// config_log_get_handler
//

static esp_err_t
config_log_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  // char *temp;
  uint8_t uiLogType;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Logging Configuration");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  uiLogType = g_persistent.logType;
  if ((LOG_TYPE_STD != uiLogType) && (LOG_TYPE_UDP != uiLogType) && (LOG_TYPE_MQTT != uiLogType)) {
    uiLogType = LOG_TYPE_STD;
  }

  sprintf(buf, "<div><form id=but3 class=\"button\" action='/docfglog' method='get'><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<br /><br />Log to:<select name=\"type\">");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    sprintf(buf, "<option value=\"1\" %s>default</option>", (LOG_TYPE_STD == uiLogType) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
    sprintf(buf, "<option value=\"2\" %s>UDP</option>", (LOG_TYPE_UDP == uiLogType) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "<option value=\"5\" %s>MQTT</option>", 
      (LOG_TYPE_MQTT == uiLogType) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "</select>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Log level:<select name=\"level\">");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "<option value=\"1\" %s>error</option>", (ESP_LOG_ERROR == g_persistent.logLevel) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "<option value=\"2\" %s>warning</option>", (ESP_LOG_WARN == g_persistent.logLevel) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "<option value=\"3\" %s>info</option>", (ESP_LOG_INFO == g_persistent.logLevel) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "<option value=\"4\" %s>  debug</option>", (ESP_LOG_DEBUG == g_persistent.logLevel) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "<option value=\"5\" %s>verbose</option>", (ESP_LOG_VERBOSE == g_persistent.logLevel) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "</select>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Destination (IP Addr):<input type=\"text\" name=\"url\" value=\"%s\" >", g_persistent.logUrl);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "Port:<input type=\"text\" name=\"port\" value=\"%d\" >", g_persistent.logPort);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "MQTT log Topic:<input type=\"text\" name=\"topic\" value=\"%s\" >", g_persistent.logMqttTopic);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Show warnings if MQTT is not properly configured
  if (!g_persistent.enableMqtt) {
    sprintf(buf, "<br /><small style=\"color:#ff9800;\">⚠ MQTT is not enabled. Please enable MQTT in the MQTT configuration.</small>");
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }
  else if (!strlen(g_persistent.logMqttTopic)) {
    sprintf(buf, "<br /><small style=\"color:#ff9800;\">⚠ MQTT log topic is not configured. Please set a topic for MQTT logging.</small>");
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  }

  sprintf(buf, "<br /><button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    sprintf(buf,
      "<script>"
      "(function(){"
      "var typeSel=document.querySelector('select[name=\\\"type\\\"]');"
      "if(!typeSel)return;"
      "function sync(){"
      "var isDefault=(typeSel.value==='1');"
      "var isUdp=(typeSel.value==='2');"
      "var urlEl=document.querySelector('[name=\\\"url\\\"]');"
      "var portEl=document.querySelector('[name=\\\"port\\\"]');"
      "var topicEl=document.querySelector('[name=\\\"topic\\\"]');"
      "if(urlEl){urlEl.disabled=isDefault;}"
      "if(portEl){portEl.disabled=isDefault;}"
      "if(topicEl){topicEl.disabled=(isDefault||isUdp);}"
      "}"
      "typeSel.addEventListener('change',sync);"
      "sync();"
      "})();"
      "</script>");
    httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_log_get_handler
//

static esp_err_t
do_config_log_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;

  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGD(TAG, "Found URL query => %s", buf);
      char *param = (char *) malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        return ESP_ERR_NO_MEM;
        free(param);
      }

      // type
      if (ESP_OK == (rv = httpd_query_key_value(buf, "type", param, WEBPAGE_PARAM_SIZE))) {
        int type;
        ESP_LOGD(TAG, "Found query parameter => type=%s", param);
        type = atoi(param);
        if ((LOG_TYPE_STD == type) || (LOG_TYPE_UDP == type) || (LOG_TYPE_MQTT == type)) {
          g_persistent.logType = type;
        }
        else {
          g_persistent.logType = LOG_TYPE_STD;
        }

        rv = nvs_set_u8(g_nvsHandle, "logType", g_persistent.logType);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update log type");
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting log type => rv=%d", rv);
      }

      // level
      if (ESP_OK == (rv = httpd_query_key_value(buf, "level", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => level=%s", param);
        g_persistent.logLevel = atoi(param);

        rv = nvs_set_u8(g_nvsHandle, "log_level", g_persistent.logLevel);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update log level");
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting log level => rv=%d", rv);
      }

      // port
      if (ESP_OK == (rv = httpd_query_key_value(buf, "port", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => port=%s", param);
        g_persistent.logPort = atoi(param);

        rv = nvs_set_u16(g_nvsHandle, "logPort", g_persistent.logPort);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to update log port [%s]", esp_err_to_name(rv));
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting log port => rv=%d", rv);
      }

      // url
      if (ESP_OK == (rv = httpd_query_key_value(buf, "url", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGD(TAG, "Found query parameter => url=%s", param);
        strncpy(g_persistent.logUrl, param, sizeof(g_persistent.logUrl));

        rv = nvs_set_str(g_nvsHandle, "logUrl", g_persistent.logUrl);
        if (rv == ESP_OK) {
          // Keep legacy key in sync for backward compatibility.
          rv = nvs_set_str(g_nvsHandle, "log_url", g_persistent.logUrl);
        }
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to save log URL");
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting log port => rv=%d", rv);
      }

      // MQTT topic
      if (ESP_OK == (rv = httpd_query_key_value(buf, "topic", param, WEBPAGE_PARAM_SIZE))) {
        char *pdecoded = urlDecode(param);
        if (NULL == pdecoded) {
          free(param);
          free(buf);
          return ESP_ERR_NO_MEM;
        }
        ESP_LOGD(TAG, "Found query parameter => topic=%s", pdecoded);
        strncpy(g_persistent.logMqttTopic, pdecoded, sizeof(g_persistent.logMqttTopic));
        free(pdecoded);

        rv = nvs_set_str(g_nvsHandle, "logMqttTopic", g_persistent.logMqttTopic);
        if (rv != ESP_OK) {
          ESP_LOGE(TAG, "Failed to save logMqtt topic");
        }
      }
      else {
        ESP_LOGE(TAG, "Error getting log topic => rv=%d", rv);
      }

      // MQTT logging follows selected logging type
      g_persistent.enableMqttLog = (LOG_TYPE_MQTT == g_persistent.logType) ? 1 : 0;
      rv = nvs_set_u8(g_nvsHandle, "enableMqttLog", g_persistent.enableMqttLog);
      if (rv != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update MQTT logging enable");
      }

      free(param);
    }

    free(buf);
  }
  const char *resp_str =
    "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=cfglog\" "
    "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">saving module data...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

//---------------------------------------------------------------------------

///////////////////////////////////////////////////////////////////////////////
// config_factory_defaults_get_handler
//

static esp_err_t
config_factory_defaults_get_handler(httpd_req_t *req)
{
  // esp_err_t rv;
  char *buf;
  // char *temp;

  char *req_buf;
  size_t req_buf_len;

  buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  // Get application info data
  const esp_app_desc_t *appDescr = esp_app_get_description();

  // Get header value string length and allocate memory for length + 1,
  // extra byte for null termination
  req_buf_len = httpd_req_get_hdr_value_len(req, "Host") + 1;
  if (req_buf_len > 1) {
    req_buf = (char *) malloc(req_buf_len);
    // Copy null terminated value string into buffer
    if (httpd_req_get_hdr_value_str(req, "Host", req_buf, req_buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found header => Host: %s", req_buf);
    }
    free(req_buf);
  }

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "Factory Defaults");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

    sprintf(buf,
      "<div><form id=but3 class=\"button\" action='/docfgfactorydefaults' method='get' "
      "onsubmit=\"return confirm('Restore factory defaults and restart the device?');\"><fieldset>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Enable
  sprintf(buf, "<input type=\"checkbox\" name=\"yesimsure\" value=\"true\" ");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  sprintf(buf, "%s><label for=\"lr\"> Yes I am sure</label>", "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, "<button class=\"bred bred:hover\">Restore factory defaults</button></fieldset></form></div>");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// do_config_factory_defaults_get_handler
//

static esp_err_t
do_config_factory_defaults_get_handler(httpd_req_t *req)
{
  esp_err_t rv;
  char *buf;
  size_t buf_len;

  ESP_LOGE(TAG, "HANDLER => do_config_factory_defaults_get_handler");
  // Read URL query string length and allocate memory for length + 1,
  // extra byte for null termination
  buf_len = httpd_req_get_url_query_len(req) + 1;
  if (buf_len > 1) {
    buf = (char *) malloc(buf_len);
    if (httpd_req_get_url_query_str(req, buf, buf_len) == ESP_OK) {

      ESP_LOGW(TAG, "Found URL query => %s", buf);
      char *param = malloc(WEBPAGE_PARAM_SIZE);
      if (NULL == param) {
        free(param);
        free(buf);
        return ESP_ERR_NO_MEM;
      }

      // Yes-I'm-Sure
      if (ESP_OK == (rv = httpd_query_key_value(buf, "yesimsure", param, WEBPAGE_PARAM_SIZE))) {
        ESP_LOGW(TAG, "Found query parameter => yesimsure=%s", param);
        if (NULL != strstr(param, "true")) {
          ESP_LOGW(TAG, "Restoring factory defaults...");
          esp_err_t erase_rv = nvs_erase_all(g_nvsHandle);
          esp_err_t commit_rv = nvs_commit(g_nvsHandle);
          if ((ESP_OK == erase_rv) && (ESP_OK == commit_rv)) {
            send_restart_info_page(req, "Restoring factory defaults. The device is restarting...");
            vTaskDelay(pdMS_TO_TICKS(800));
            esp_restart();
            free(param);
            free(buf);
            return ESP_OK;
          }

          ESP_LOGE(TAG,
                   "Failed to restore factory defaults erase=%s commit=%s",
                   esp_err_to_name(erase_rv),
                   esp_err_to_name(commit_rv));
        }
      }

      free(param);
    }
    free(buf);
  }

  ESP_LOGW(TAG, "NOT restoring factory defaults...");
  const char *resp_str = "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=config\" "
                         "/><style>" WEBPAGE_STYLE_CSS
                         "</style></head><body><h2 class=\"name\">No factory default. Returning...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// echo_post_handler
//
// An HTTP POST handler
//

static esp_err_t
echo_post_handler(httpd_req_t *req)
{
  char buf[100];
  int ret, remaining = req->content_len;

  while (remaining > 0) {
    // Read the data for the request
    if ((ret = httpd_req_recv(req, buf, MIN(remaining, sizeof(buf)))) <= 0) {
      if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
        // Retry receiving if timeout occurred
        continue;
      }
      return ESP_FAIL;
    }

    // Send back the same data
    httpd_resp_send_chunk(req, buf, ret);
    remaining -= ret;

    // Log data received
    ESP_LOGD(TAG, "=========== RECEIVED DATA ==========");
    ESP_LOGD(TAG, "%.*s", ret, buf);
    ESP_LOGD(TAG, "====================================");
  }

  // End response
  httpd_resp_send_chunk(req, NULL, 0);
  return ESP_OK;
}

static const httpd_uri_t echo = { .uri = "/echo", .method = HTTP_POST, .handler = echo_post_handler, .user_ctx = NULL };

static const httpd_uri_t cfgrestorepost = {
  .uri      = "/docfgrestore",
  .method   = HTTP_POST,
  .handler  = do_config_restore_post_handler,
  .user_ctx = NULL
};

///////////////////////////////////////////////////////////////////////////////
// http_404_error_handler
//
// This handler allows the custom error handling functionality to be
// tested from client side. For that, when a PUT request 0 is sent to
// URI /ctrl, the /hello and /echo URIs are unregistered and following
// custom error handler http_404_error_handler() is registered.
// Afterwards, when /hello or /echo is requested, this custom error
// handler is invoked which, after sending an error message to client,
// either closes the underlying socket (when requested URI is /echo)
// or keeps it open (when requested URI is /hello). This allows the
// client to infer if the custom error handler is functioning as expected
// by observing the socket state.
//

esp_err_t
http_404_error_handler(httpd_req_t *req, httpd_err_code_t err)
{
  if (strcmp("/hello", req->uri) == 0) {
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "/hello URI is not available");
    // Return ESP_OK to keep underlying socket open
    return ESP_OK;
  }
  else if (strcmp("/echo", req->uri) == 0) {
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "/echo URI is not available");
    // Return ESP_FAIL to close underlying socket
    return ESP_FAIL;
  }
  // For any other URI send 404 and close socket
  httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Some 404 error message");
  return ESP_FAIL;
}

///////////////////////////////////////////////////////////////////////////////
// ctrl_put_handler
//
// An HTTP PUT handler. This demonstrates realtime
// registration and deregistration of URI handlers
//

static esp_err_t __attribute__((unused))
ctrl_put_handler(httpd_req_t *req)
{
  char buf;
  int ret;

  if ((ret = httpd_req_recv(req, &buf, 1)) <= 0) {
    if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
      httpd_resp_send_408(req);
    }
    return ESP_FAIL;
  }

  if (buf == '0') {
    // URI handlers can be unregistered using the uri string
    ESP_LOGD(TAG, "Unregistering /hello and /echo URIs");
    httpd_unregister_uri(req->handle, "/hello");
    httpd_unregister_uri(req->handle, "/echo");
    // Register the custom error handler
    httpd_register_err_handler(req->handle, HTTPD_404_NOT_FOUND, http_404_error_handler);
  }
  else {
    ESP_LOGD(TAG, "Registering /hello and /echo URIs");
    httpd_register_uri_handler(req->handle, &hello);
    httpd_register_uri_handler(req->handle, &echo);
    // Unregister custom error handler
    httpd_register_err_handler(req->handle, HTTPD_404_NOT_FOUND, NULL);
  }

  // Respond with empty body
  httpd_resp_send(req, NULL, 0);
  return ESP_OK;
}

// static const httpd_uri_t ctrl = { .uri = "/ctrl", .method = HTTP_PUT, .handler = ctrl_put_handler, .user_ctx =
// NULL
// };

///////////////////////////////////////////////////////////////////////////////
// set_content_type_from_file
//
// Set HTTP response content type according to file extension
//

static esp_err_t
set_content_type_from_file(httpd_req_t *req, const char *filename)
{
  if (IS_FILE_EXT(filename, ".gz")) {
    return httpd_resp_set_type(req, "application/gzip");
  }
  else if (IS_FILE_EXT(filename, ".html")) {
    return httpd_resp_set_type(req, "text/html");
  }
  else if (IS_FILE_EXT(filename, ".css")) {
    return httpd_resp_set_type(req, "text/css");
  }
  else if (IS_FILE_EXT(filename, ".jpeg")) {
    return httpd_resp_set_type(req, "image/jpeg");
  }
  else if (IS_FILE_EXT(filename, ".png")) {
    return httpd_resp_set_type(req, "image/png");
  }
  else if (IS_FILE_EXT(filename, ".ico")) {
    return httpd_resp_set_type(req, "image/x-icon");
  }
  else if (IS_FILE_EXT(filename, ".js")) {
    return httpd_resp_set_type(req, "text/javascript");
  }
  // For any other type always set as plain text
  return httpd_resp_set_type(req, "text/plain");
}

///////////////////////////////////////////////////////////////////////////////
// VSCP link protocol client configuration
//

// Copy src to dst with the characters that matter in an HTML attribute escaped
static void
html_attr_escape(char *dst, size_t size, const char *src)
{
  size_t pos = 0;
  for (; *src && (pos + 7 < size); src++) {
    const char *rep = NULL;
    switch (*src) {
      case '&': rep = "&amp;"; break;
      case '"': rep = "&quot;"; break;
      case '\'': rep = "&#39;"; break;
      case '<': rep = "&lt;"; break;
      case '>': rep = "&gt;"; break;
    }
    if (NULL != rep) {
      size_t n = strlen(rep);
      memcpy(dst + pos, rep, n);
      pos += n;
    }
    else {
      dst[pos++] = *src;
    }
  }
  dst[pos] = '\0';
}

static esp_err_t
config_linkcli_get_handler(httpd_req_t *req)
{
  char esc[200];
  char *buf = (char *) calloc(CHUNK_BUFSIZE, 1);
  if (NULL == buf) {
    return ESP_ERR_NO_MEM;
  }

  const esp_app_desc_t *appDescr = esp_app_get_description();

  sprintf(buf, WEBPAGE_START_TEMPLATE, g_persistent.nodeName, "VSCP Link Client");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // Status, filled in from /linkclistatus.json
  httpd_resp_sendstr_chunk(
    req,
    "<div id='lcstat' style='margin:0 0 1em 0;padding:.5em;border:1px solid #888;border-radius:4px'>"
    "Status: <b id='lcstate'>&hellip;</b><br><small id='lcinfo'></small>"
    "<div id='lcfpbox' style='display:none;margin-top:.5em'><small>Server certificate fingerprint (SHA-256):<br>"
    "<code id='lcfp' style='word-break:break-all'></code></small><br>"
    "<button type='button' class='byell' id='lcuse' style='margin-top:.4em'>Use this fingerprint</button></div></div>"
    "<script>"
    "function lcPoll(){fetch('/linkclistatus.json',{cache:'no-store'}).then(r=>r.json()).then(s=>{"
    "var st=document.getElementById('lcstate'),inf=document.getElementById('lcinfo');"
    "st.textContent=!s.enabled?'Disabled':(s.connected?'Connected to '+s.server+(s.tls?' (TLS)':''):'Not connected');"
    "st.style.color=!s.enabled?'':(s.connected?'#2a2':'#c33');"
    "inf.textContent='Sent '+s.sent+', received '+s.received+', dropped '+s.overruns+', connects '+s.connects"
    "+', errors '+s.errors+(s['last-error']?' \\u2013 last: '+s['last-error']:'');"
    "var fp=s['server-fingerprint']||'';document.getElementById('lcfpbox').style.display=fp?'':'none';"
    "document.getElementById('lcfp').textContent=fp;"
    "}).catch(()=>{});}lcPoll();setInterval(lcPoll,3000);"
    "document.getElementById('lcuse').onclick=function(){"
    "var f=document.querySelector('input[name=fp]');f.value=document.getElementById('lcfp').textContent;f.focus();};"
    "</script>");

  httpd_resp_sendstr_chunk(req,
                           "<div><form id=but3 class=\"button\" action='/docfglinkcli' method='get'><fieldset>");

  sprintf(buf,
          "<input type=\"checkbox\" name=\"enable\" value=\"true\" %s><label> Enable</label><br>",
          g_persistent.enableLinkCli ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "<input type=\"checkbox\" name=\"hbeat\" value=\"true\" %s><label> Send heartbeat (every minute)</label><br>",
          g_persistent.bLinkCliHbeat ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, "<br>", HTTPD_RESP_USE_STRLEN);

  html_attr_escape(esc, sizeof(esc), g_persistent.linkCliHost);
  sprintf(buf,
          "Server <small style=\"display:inline;margin:0\"> (host name or IPv4 address)</small>:"
          "<input type=\"text\" name=\"host\" maxlength=\"63\" value=\"%s\" >",
          esc);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  sprintf(buf,
          "Port <small style=\"display:inline;margin:0\"> (default:9598)</small>:"
          "<input type=\"text\" name=\"port\" value=\"%u\" >",
          g_persistent.linkCliPort);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  html_attr_escape(esc, sizeof(esc), g_persistent.linkCliUser);
  sprintf(buf,
          "Username <small style=\"display:inline;margin:0\"> (empty: no login)</small>:"
          "<input type=\"text\" name=\"user\" maxlength=\"31\" value=\"%s\" >",
          esc);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_sendstr_chunk(req,
                           "Password <small style=\"display:inline;margin:0\"> (empty: keep current)</small>:"
                           "<input type=\"password\" name=\"password\" maxlength=\"31\" value=\"\" >");

  sprintf(buf,
          "<input type=\"checkbox\" name=\"rx\" value=\"true\" %s><label> Receive events from the server</label><br>",
          g_persistent.linkCliRx ? "checked" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  // TLS
  sprintf(buf,
          "<br><input type=\"checkbox\" name=\"tls\" value=\"true\" %s><label> Use TLS "
          "<small style=\"display:inline;margin:0\">(the server must use TLS on this port)</small></label><br>"
          "Check the server's certificate:<select name=\"check\">"
          "<option value=\"0\" %s>Fingerprint (below)</option>"
          "<option value=\"1\" %s>Signed by a public certificate authority</option>"
          "<option value=\"2\" %s>Don't check (not safe)</option></select>",
          g_persistent.linkCliTls ? "checked" : "",
          (LINKCLI_CHECK_FINGERPRINT == g_persistent.linkCliCheck) ? "selected" : "",
          (LINKCLI_CHECK_CA == g_persistent.linkCliCheck) ? "selected" : "",
          (LINKCLI_CHECK_NONE == g_persistent.linkCliCheck) ? "selected" : "");
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  html_attr_escape(esc, sizeof(esc), g_persistent.linkCliFp);
  sprintf(buf,
          "Server certificate fingerprint <small style=\"display:inline;margin:0\">(SHA-256, 64 hex digits, "
          "\":\" allowed)</small>:<input type=\"text\" name=\"fp\" maxlength=\"120\" value=\"%s\" "
          "placeholder=\"AA:BB:CC:...\" >"
          "<script>document.getElementById('but3').onsubmit=function(){"
          "var f=this.querySelector('input[name=fp]'),v=f.value,i=v.indexOf('=');if(i>=0)v=v.slice(i+1);"
          "v=v.replace(/[^0-9a-fA-F]/g,'').toUpperCase();"
          "if(v&&v.length!==64){alert('The fingerprint must be 64 hex digits (32 bytes)');return false;}"
          "f.value=v;return true;};</script>",
          esc);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);

  httpd_resp_sendstr_chunk(req, "<button class=\"bgrn bgrn:hover\">Save</button></fieldset></form></div>");

  sprintf(buf, WEBPAGE_CONFIG_END_TEMPLATE, web_ui_version(appDescr), g_persistent.nodeName);
  httpd_resp_send_chunk(req, buf, HTTPD_RESP_USE_STRLEN);
  httpd_resp_send_chunk(req, NULL, 0);

  free(buf);
  return ESP_OK;
}

// Get a URL-decoded query parameter. Returns false if it is missing.
static bool
linkcli_query_str(const char *query, const char *key, char *out, size_t size)
{
  char param[WEBPAGE_PARAM_SIZE];
  if (ESP_OK != httpd_query_key_value(query, key, param, sizeof(param))) {
    return false;
  }
  char *decoded = urlDecode(param);
  if (NULL == decoded) {
    return false;
  }
  strncpy(out, decoded, size - 1);
  out[size - 1] = '\0';
  free(decoded);
  return true;
}

static esp_err_t
do_config_linkcli_get_handler(httpd_req_t *req)
{
  size_t len = httpd_req_get_url_query_len(req) + 1;

  if (len > 1) {
    char *query = (char *) malloc(len);
    if (NULL == query) {
      return ESP_ERR_NO_MEM;
    }

    if (ESP_OK == httpd_req_get_url_query_str(req, query, len)) {
      char val[130]; // Fits a 64 hex digit fingerprint
      esp_err_t rv = ESP_OK;

      g_persistent.enableLinkCli = linkcli_query_str(query, "enable", val, sizeof(val)) && (NULL != strstr(val, "true"));
      g_persistent.bLinkCliHbeat = linkcli_query_str(query, "hbeat", val, sizeof(val)) && (NULL != strstr(val, "true"));
      g_persistent.linkCliRx     = linkcli_query_str(query, "rx", val, sizeof(val)) && (NULL != strstr(val, "true"));
      g_persistent.linkCliTls    = linkcli_query_str(query, "tls", val, sizeof(val)) && (NULL != strstr(val, "true"));

      if (linkcli_query_str(query, "check", val, sizeof(val))) {
        long check = strtol(val, NULL, 10);
        if ((check >= LINKCLI_CHECK_FINGERPRINT) && (check <= LINKCLI_CHECK_NONE)) {
          g_persistent.linkCliCheck = (uint8_t) check;
        }
      }

      // Fingerprint: 64 hex digits (the page removes ":"), stored as "AA:BB:..."
      if (linkcli_query_str(query, "fp", val, sizeof(val))) {
        char hex[65];
        size_t n = 0;
        for (const char *p = val; *p && (n < 64); p++) {
          if (isxdigit((unsigned char) *p)) {
            hex[n++] = (char) toupper((unsigned char) *p);
          }
        }
        if (0 == n) {
          g_persistent.linkCliFp[0] = '\0';
        }
        else if (64 == n) {
          for (int i = 0; i < 32; i++) {
            sprintf(g_persistent.linkCliFp + 3 * i, "%c%c%s", hex[2 * i], hex[2 * i + 1], (i < 31) ? ":" : "");
          }
        }
      }

      if (linkcli_query_str(query, "host", val, sizeof(val))) {
        // Trim surrounding blanks
        char *p = val;
        while (' ' == *p) {
          p++;
        }
        size_t n = strlen(p);
        while (n && (' ' == p[n - 1])) {
          p[--n] = '\0';
        }
        strncpy(g_persistent.linkCliHost, p, sizeof(g_persistent.linkCliHost) - 1);
        g_persistent.linkCliHost[sizeof(g_persistent.linkCliHost) - 1] = '\0';
      }

      if (linkcli_query_str(query, "port", val, sizeof(val))) {
        long port = strtol(val, NULL, 0);
        if ((port > 0) && (port <= 65535)) {
          g_persistent.linkCliPort = (uint16_t) port;
        }
      }

      if (linkcli_query_str(query, "user", val, sizeof(val))) {
        strncpy(g_persistent.linkCliUser, val, sizeof(g_persistent.linkCliUser) - 1);
        g_persistent.linkCliUser[sizeof(g_persistent.linkCliUser) - 1] = '\0';
      }

      if (linkcli_query_str(query, "password", val, sizeof(val)) && ('\0' != val[0])) {
        strncpy(g_persistent.linkCliPw, val, sizeof(g_persistent.linkCliPw) - 1);
        g_persistent.linkCliPw[sizeof(g_persistent.linkCliPw) - 1] = '\0';
      }

      rv |= nvs_set_u8(g_nvsHandle, "enableLinkCli", g_persistent.enableLinkCli);
      rv |= nvs_set_u8(g_nvsHandle, "bLcliHbeat", g_persistent.bLinkCliHbeat);
      rv |= nvs_set_str(g_nvsHandle, "linkCliHost", g_persistent.linkCliHost);
      rv |= nvs_set_u16(g_nvsHandle, "linkCliPort", g_persistent.linkCliPort);
      rv |= nvs_set_str(g_nvsHandle, "linkCliUser", g_persistent.linkCliUser);
      rv |= nvs_set_str(g_nvsHandle, "linkCliPw", g_persistent.linkCliPw);
      rv |= nvs_set_u8(g_nvsHandle, "linkCliRx", g_persistent.linkCliRx);
      rv |= nvs_set_u8(g_nvsHandle, "linkCliTls", g_persistent.linkCliTls);
      rv |= nvs_set_u8(g_nvsHandle, "linkCliCheck", g_persistent.linkCliCheck);
      rv |= nvs_set_str(g_nvsHandle, "linkCliFp", g_persistent.linkCliFp);
      rv |= nvs_commit(g_nvsHandle);
      if (ESP_OK != rv) {
        ESP_LOGE(TAG, "Failed to save VSCP link client settings");
      }

      linkclient_restart();
    }

    free(query);
  }

  const char *resp_str =
    "<html><head><meta charset='utf-8'><meta http-equiv=\"refresh\" content=\"1;url=cfglinkcli\" "
    "/><style>" WEBPAGE_STYLE_CSS "</style></head><body><h2 class=\"name\">saving module data...</h2></body></html>";
  httpd_resp_send(req, resp_str, HTTPD_RESP_USE_STRLEN);

  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// default_get_handler
//
// Handler to download a file kept on the server
//

// True if the request URI is path, alone or followed by a query string
static bool
uri_path_is(const char *uri, const char *path)
{
  size_t n = strlen(path);
  return (0 == strncmp(uri, path, n)) && (('\0' == uri[n]) || ('?' == uri[n]));
}

static esp_err_t
default_get_handler(httpd_req_t *req)
{
  char filepath[FILE_PATH_MAX];
  FILE *fd = NULL;
  struct stat file_stat;
  char *buf      = NULL;
  size_t buf_len = 0;

  ESP_LOGD(TAG, "uri : [%s]", req->uri);

  //---------------------------------------------------------------------------

  ESP_LOGD(TAG, "default_get_handler");

  buf_len = httpd_req_get_hdr_value_len(req, "Authorization") + 1;
  if (buf_len > 1) {
    buf = calloc(buf_len, 1);
    if (!buf) {
      ESP_LOGE(TAG, "No enough memory for basic authorization");
      return ESP_ERR_NO_MEM;
    }

    if (httpd_req_get_hdr_value_str(req, "Authorization", buf, buf_len) == ESP_OK) {
      ESP_LOGD(TAG, "Found an Authorization header");
    }
    else {
      ESP_LOGE(TAG, "No auth value received");
    }

    // The web interface user, not the link server's
    char *auth_credentials = http_auth_basic(g_persistent.webUser, g_persistent.webPassword);
    if (!auth_credentials) {
      ESP_LOGE(TAG, "No enough memory for basic authorization credentials");
      free(buf);
      return ESP_ERR_NO_MEM;
    }

    if (!secure_str_equal(auth_credentials, buf, buf_len)) {
      ESP_LOGE(TAG, "Not authenticated");
      httpd_resp_set_status(req, HTTPD_401);
      httpd_resp_set_type(req, "application/json");
      httpd_resp_set_hdr(req, "Connection", "keep-alive");
      httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"Alpha\"");
      httpd_resp_send(req, NULL, 0);
      free(auth_credentials);
      free(buf);
      return ESP_OK;
    }
    else {
      ESP_LOGD(TAG, "------> Authenticated!");
      /*char *basic_auth_resp = NULL;
      httpd_resp_set_status(req, HTTPD_200);
      httpd_resp_set_type(req, "application/json");
      httpd_resp_set_hdr(req, "Connection", "keep-alive");
      asprintf(&basic_auth_resp, "{\"authenticated\": true,\"user\": \"%s\"}", basic_auth_info->username);
      if (!basic_auth_resp) {
        ESP_LOGE(TAG, "No enough memory for basic authorization response");
        free(auth_credentials);
        free(buf)
        return ESP_ERR_NO_MEM;
      }
      httpd_resp_send(req, basic_auth_resp, strlen(basic_auth_resp));
      free(basic_auth_resp); */
    }
    free(auth_credentials);
    free(buf);
  }
  else {
    ESP_LOGE(TAG, "No auth header received.");
    httpd_resp_set_status(req, HTTPD_401);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Connection", "keep-alive");
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"Alpha\"");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
  }

  // -----------------------------------------------------------------------------

  // if (0 == strncmp(req->uri, "/hello", 6)) {
  //   ESP_LOGV(TAG, "--------- HELLO ---------\n");
  //   return hello_get_handler(req);
  // }

  // if (0 == strncmp(req->uri, "/echo", 5)) {
  //   ESP_LOGV(TAG, "--------- ECHO ---------\n");
  //   return echo_post_handler(req);
  // }

  // if (0 == strncmp(req->uri, "/ctrl", 5)) {
  //   ESP_LOGV(TAG, "--------- CTRL ---------\n");
  //   return ctrl_put_handler(req);
  // }

  if (0 == strncmp(req->uri, "/index.html", 11)) {
    ESP_LOGV(TAG, "--------- index ---------\n");
    return mainpg_get_handler(req);
  }

  if ((0 == strncmp(req->uri, "/", 1)) && (1 == strlen(req->uri))) {
    ESP_LOGV(TAG, "--------- index /---------\n");
    return mainpg_get_handler(req);
  }

  // ---------------------------------------------------------------

  if (0 == strncmp(req->uri, "/config", 7)) {
    ESP_LOGV(TAG, "--------- config ---------\n");
    return config_get_handler(req);
  }

  // Exact path, with or without a query string: the menu button's GET form
  // asks for "/cfgtxfilters?"
  if (uri_path_is(req->uri, "/cfgtxfilters")) {
    return txfilter_page_get_handler(req);
  }
  if (uri_path_is(req->uri, "/txfilters.json")) {
    return txfilter_json_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/linkclistatus.json", 19)) {
    return p1_json_get_handler(req, linkclient_status_json());
  }

  if (0 == strncmp(req->uri, "/cfglinkcli", 11)) {
    return config_linkcli_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfglinkcli", 13)) {
    return do_config_linkcli_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/p1status.json", 14)) {
    return p1_json_get_handler(req, han_status_json());
  }

  if (0 == strncmp(req->uri, "/p1config.json", 14)) {
    return p1_json_get_handler(req, han_get_config());
  }

  if (0 == strncmp(req->uri, "/p1default.json", 15)) {
    return p1_json_get_handler(req, (char *) han_get_default_config());
  }

  if (0 == strncmp(req->uri, "/psensestatus.json", 18)) {
    return p1_json_get_handler(req, psense_status_json());
  }

  if (0 == strncmp(req->uri, "/psenseconfig.json", 18)) {
    return p1_json_get_handler(req, psense_get_config());
  }

  if ((0 == strncmp(req->uri, "/cfgpsense", 10)) &&
      (('\0' == req->uri[10]) || ('?' == req->uri[10]) || (0 == strcmp(req->uri + 10, ".html")))) {
    return psense_get_handler(req);
  }

  if ((0 == strncmp(req->uri, "/cfgp1", 6)) &&
      (('\0' == req->uri[6]) || ('?' == req->uri[6]) || (0 == strcmp(req->uri + 6, ".html")))) {
    return p1_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/power-months.json", 18)) {
    return power_months_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/power-hourly.json", 18)) {
    return power_hourly_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/power.json", 11)) {
    return power_json_get_handler(req);
  }

  if ((0 == strncmp(req->uri, "/power", 6)) &&
      (('\0' == req->uri[6]) || ('/' == req->uri[6]) || ('?' == req->uri[6]) ||
       (0 == strncmp(req->uri + 6, ".html", 5)))) {
    ESP_LOGV(TAG, "--------- power ---------\n");
    return power_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/logstream", 10)) {
    return logstream_get_handler(req);
  }

  if ((0 == strncmp(req->uri, "/logs", 5)) &&
      (('\0' == req->uri[5]) || ('/' == req->uri[5]) || ('?' == req->uri[5]))) {
    ESP_LOGV(TAG, "--------- logs ---------\n");
    return logs_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgmodule", 10)) {
    ESP_LOGV(TAG, "--------- cfgmodule ---------\n");
    return config_module_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgmodule", 12)) {
    ESP_LOGV(TAG, "--------- docfgmodule ---------\n");
    return do_config_module_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgwifi", 8)) {
    ESP_LOGV(TAG, "--------- cfgwifi ---------\n");
    return config_wifi_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgwifi", 10)) {
    ESP_LOGV(TAG, "--------- docfgwifi ---------\n");
    return do_config_wifi_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgfactorydefaults", 8)) {
    ESP_LOGV(TAG, "--------- docfgfactorydefaults ---------\n");
    return config_factory_defaults_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgbackup", 10)) {
    ESP_LOGV(TAG, "--------- cfgbackup ---------\n");
    return config_backup_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgrestore", 11)) {
    ESP_LOGV(TAG, "--------- cfgrestore ---------\n");
    return config_restore_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgfactorydefaults", 10)) {
    ESP_LOGV(TAG, "--------- docfgfactorydefaults ---------\n");
    return do_config_factory_defaults_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgvscplink", 11)) {
    ESP_LOGV(TAG, "--------- cfgvscplink ---------\n");
    return config_vscplink_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgvscplink", 13)) {
    ESP_LOGV(TAG, "--------- docfgvscplink ---------\n");
    return do_config_vscplink_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgopenbox", 11)) {
    return config_openbox_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgopenbox", 13)) {
    return do_config_openbox_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgmqtt", 8)) {
    ESP_LOGV(TAG, "--------- cfgmqtt ---------\n");
    return config_mqtt_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgmqtt", 10)) {
    ESP_LOGV(TAG, "--------- docfgmqtt ---------\n");
    return do_config_mqtt_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgwebsockets", 14)) {
    ESP_LOGV(TAG, "--------- cfgwebsockets ---------\n");
    return config_websockets_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgwebsockets", 16)) {
    ESP_LOGV(TAG, "--------- docfgwebsockets ---------\n");
    return do_config_websockets_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgweb", 7)) {
    ESP_LOGV(TAG, "--------- cfgweb ---------\n");
    return config_web_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgweb", 9)) {
    ESP_LOGV(TAG, "--------- docfgweb ---------\n");
    return do_config_web_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfglog", 7)) {
    ESP_LOGV(TAG, "--------- cfglog ---------\n");
    return config_log_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfglog", 9)) {
    ESP_LOGV(TAG, "--------- docfglog ---------\n");
    return do_config_log_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgmulticast", 13)) {
    ESP_LOGV(TAG, "--------- cfgmulticast ---------\n");
    return config_multicast_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgmulticast", 15)) {
    ESP_LOGV(TAG, "--------- docfgmulticast ---------\n");
    return do_config_multicast_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/cfgudp", 7)) {
    ESP_LOGV(TAG, "--------- cfgudp ---------\n");
    return config_udp_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/docfgudp", 9)) {
    ESP_LOGV(TAG, "--------- docfgudp ---------\n");
    return do_config_udp_get_handler(req);
  }

  // ---------------------------------------------------------------

  if (0 == strncmp(req->uri, "/info", 5)) {
    ESP_LOGV(TAG, "--------- info ---------\n");
    return info_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/reset", 6)) {
    ESP_LOGV(TAG, "--------- reset ---------\n");
    return reset_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/upgrade", 8)) {
    ESP_LOGV(TAG, "--------- Upgrade main ---------\n");
    return upgrade_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/upgrdsrv", 9)) {
    ESP_LOGV(TAG, "--------- Upgrade server ---------\n");
    return upgrdsrv_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/upgrdlocal", 11)) {
    ESP_LOGV(TAG, "--------- Upgrade local ---------\n");
    return upgrdlocal_post_handler(req);
  }

  if (0 == strncmp(req->uri, "/upgrdSibling", 13)) {
    ESP_LOGV(TAG, "--------- Upgrade sibling(s) from server ---------\n");
    return upgrdsibling_get_handler(req);
  }

  if (0 == strncmp(req->uri, "/upgrdSiblingLocal", 18)) {
    ESP_LOGV(TAG, "--------- Upgrade sibling(s) local ---------\n");
    return upgrdSiblingslocal_post_handler(req);
  }

  // Nothing matched: answer, or the browser waits for a reply forever
  ESP_LOGW(TAG, "No page for %s", req->uri);
  httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No such page");
  return ESP_OK;

  // ------------------------------------------------------------------------------------------

  // If name has trailing '/', respond with directory contents
  if (0 == strcmp(req->uri, "/")) {
    ESP_LOGD(TAG, "Set default uri");
    strcpy((char *) req->uri, "/index.html");
  }

  const char *filename = get_path_from_uri(filepath, "/spiffs", req->uri, sizeof(filepath));
  if (!filename) {
    ESP_LOGE(TAG, "Filename is too long");
    // Respond with 500 Internal Server Error
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Filename too long");
    return ESP_FAIL;
  }

  if (stat(filepath, &file_stat) == -1) {
    // If file not present on SPIFFS check if URI
    // corresponds to one of the hardcoded paths
    if (strcmp(filename, "/index.html") == 0) {
      // return index_html_get_handler(req);
    }
    else if (strcmp(filename, "/favicon.ico") == 0) {
      // return favicon_get_handler(req);
    }
    ESP_LOGE(TAG, "Failed to stat file : %s", filepath);
    // Respond with 404 Not Found
    httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "File does not exist");
    return ESP_FAIL;
  }

  fd = fopen(filepath, "r");
  if (!fd) {
    ESP_LOGE(TAG, "Failed to read existing file : %s", filepath);
    // Respond with 500 Internal Server Error
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to read existing file");
    return ESP_FAIL;
  }

  ESP_LOGD(TAG, "Sending file : %s (%ld bytes)...", filename, file_stat.st_size);
  set_content_type_from_file(req, filename);

  // Retrieve the pointer to chunk buffer for temporary storage
  char *chunk = (char *) req->user_ctx;
  size_t chunksize;
  do {
    // Read file in chunks into the chund buffer
    memset(chunk, 0, sizeof(req->user_ctx));
    chunksize = fread(chunk, 1, CHUNK_BUFSIZE, fd);

    if (chunksize > 0) {
      // Send the buffer contents as HTTP response chunk
      if (httpd_resp_send_chunk(req, chunk, chunksize) != ESP_OK) {
        fclose(fd);
        ESP_LOGE(TAG, "File sending failed!");
        // Abort sending file
        httpd_resp_sendstr_chunk(req, NULL);
        // Respond with 500 Internal Server Error
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to send file");
        return ESP_FAIL;
      }
    }

    // Keep looping till the whole file is sent
  } while (chunksize != 0);

  // Close file after sending complete
  fclose(fd);
  ESP_LOGD(TAG, "File sending complete");

  /* Respond with an empty chunk to signal HTTP response completion */
#ifdef CONFIG_EXAMPLE_HTTPD_CONN_CLOSE_HEADER
  httpd_resp_set_hdr(req, "Connection", "close");
#endif
  httpd_resp_send_chunk(req, NULL, 0);
  return ESP_OK;
}

///////////////////////////////////////////////////////////////////////////////
// start_webserver
//

httpd_handle_t
start_webserver(void)
{
  httpd_handle_t srv     = NULL;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  web_log_hook_init();
  cfg.server_port = g_persistent.webPort;

  // 4096 is to low for OTA
  cfg.stack_size = 1024 * 8;

  cfg.lru_purge_enable = true;
  // Use the URI wildcard matching function in order to
  // allow the same handler to respond to multiple different
  // target URIs which match the wildcard scheme
  cfg.uri_match_fn = httpd_uri_match_wildcard;

  cfg.max_uri_handlers = 20;
  cfg.max_open_sockets  = 7; 

  // extern const unsigned char servercert_start[] asm("_binary_servercert_pem_start");
  // extern const unsigned char servercert_end[] asm("_binary_servercert_pem_end");
  // cfg.servercert     = servercert_start;
  // cfg.servercert_len = servercert_end - servercert_start;

  // extern const unsigned char prvtkey_pem_start[] asm("_binary_prvtkey_pem_start");
  // extern const unsigned char prvtkey_pem_end[] asm("_binary_prvtkey_pem_end");
  // cfg.prvtkey_pem = prvtkey_pem_start;
  // cfg.prvtkey_len = prvtkey_pem_end - prvtkey_pem_start;

  // Start the httpd server
  ESP_LOGD(TAG, "Starting httpd server on port: '%d'", cfg.server_port);
  power_data_init();

  if (httpd_start(&srv, &cfg) == ESP_OK) {

    // Set URI handlers
    ESP_LOGD(TAG, "Registering URI handlers");

    // URI handler for getting uploaded files
    // httpd_uri_t file_spiffs = { .uri      = "/*", // Match all URIs of type /path/to/file
    //                             .method   = HTTP_GET,
    //                             .handler  = spiffs_get_handler,
    //                             .user_ctx = NULL };

    httpd_uri_t dflt = { .uri      = "/*", // Match all URIs of type /path/to/file
                         .method   = HTTP_GET,
                         .handler  = default_get_handler,
                         .user_ctx = NULL };

    httpd_register_uri_handler(srv, &hello);
    // httpd_register_uri_handler(srv, &echo);
    //  httpd_register_uri_handler(srv, &ctrl);
    //  httpd_register_uri_handler(srv, &mainpg);

    if (g_persistent.enableWebsock) {
      if (g_persistent.websockPort == g_persistent.webPort) {
        ESP_LOGW(TAG, "WebSocket port equals web port (%d); registering /ws1 on web server", g_persistent.webPort);
        if (ESP_OK != wss_register_handlers(srv)) {
          // We still continue letting just the webserver run
        }
        ESP_LOGI(TAG, "WebSocket server running on same port as web server");
        g_websocket_srv = NULL;
      }
      else {
        g_websocket_srv = wss_start_websocket_server();
      }
    }

    httpd_register_uri_handler(srv, &dflt);

    httpd_register_uri_handler(srv, &upgrdlocal);
    httpd_register_uri_handler(srv, &upgrdsiblinglocal);
    httpd_register_uri_handler(srv, &cfgrestorepost);
    httpd_register_uri_handler(srv, &p1post);
    httpd_register_uri_handler(srv, &p1resetpost);
    httpd_register_uri_handler(srv, &psensepost);
    httpd_register_uri_handler(srv, &psensetestpost);
    httpd_register_uri_handler(srv, &txfilterpost);

    // httpd_register_uri_handler(srv, &config);
    //  httpd_register_uri_handler(srv, &cfgModule);

    // httpd_register_uri_handler(srv, &info);
    // httpd_register_uri_handler(srv, &reset);

    // httpd_register_uri_handler(srv, &upgrade);
    // httpd_register_uri_handler(srv, &upgrade_local);

    // httpd_register_basic_auth(srv);
    // httpd_register_uri_handler(srv, &file_spiffs);

    return srv;
  }

  ESP_LOGD(TAG, "Error starting server!");
  return NULL;
}

///////////////////////////////////////////////////////////////////////////////
// stop_webserver
//

esp_err_t
stop_webserver(httpd_handle_t server)
{
  if (g_websocket_srv) {
    ESP_LOGD(TAG, "Stopping websocket server");
    httpd_stop(g_websocket_srv);
    g_websocket_srv = NULL;
  }

  // Stop the httpd server
  return httpd_stop(server);
}

///////////////////////////////////////////////////////////////////////////////
// disconnect_handler
//

static void __attribute__((unused))
disconnect_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
  httpd_handle_t *server = (httpd_handle_t *) arg;
  if (*server) {
    ESP_LOGD(TAG, "Stopping webserver");
    if (stop_webserver(*server) == ESP_OK) {
      *server = NULL;
    }
    else {
      ESP_LOGE(TAG, "Failed to stop http server");
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// connect_handler
//

static void __attribute__((unused))
connect_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
  httpd_handle_t *server = (httpd_handle_t *) arg;
  if (*server == NULL) {
    ESP_LOGD(TAG, "Starting webserver");
    *server = start_webserver();
  }
}
