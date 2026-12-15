/*
  File: han.c

  VSCP Smart meter i/f (VSCP-SMP1)

  HAN/P1 port reader. See han.h

  This file is part of the VSCP (https://www.vscp.org)

  The MIT License (MIT)
  Copyright (C) 2025-2026 Ake Hedman, the VSCP project <info@vscp.org>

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

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/time.h>
#include <time.h>

#include <cJSON.h>
#include <driver/uart.h>
#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <nvs.h>
#include <soc/soc_caps.h>

#include <vscp.h>
#include <vscp-class.h>
#include <vscp-type.h>
#include <vscp-firmware-helper.h>

#include "main.h"
#include "p1parser.h"
#include "powerdata.h"
#include "han.h"

#define TAG "han"
#define HAN_HDLC_MIN_FRAMES 3 // HDLC frame starts before the binary format is reported

#define HAN_UART        UART_NUM_1
#define HAN_RX_BUF      4096
#define HAN_TX_BUF      2048 // Repeater output buffer (one or two telegrams)
#define HAN_TASK_STACK  6144
#define HAN_HEAD        (VSCP_HEADER16_GUID_TYPE_STANDARD | 0x60) // Normal priority
#define TIME_VALID_S    1700000000LL
#define HAN_PACE_MAX    (HAN_MAX_ITEMS * 2) // Measurement events waiting to be spread out
#define HAN_PACE_USE    90                  // Percent of the period used, so a batch ends before the next
#define HAN_PACE_MIN_GAP_MS 50              // Default for "event-gap": shortest time between two paced events
#define HAN_PACE_STACK  4096

extern node_persistent_config_t g_persistent;

// Built in default configuration (main/web/p1-default.json)
extern const char p1_default_json_start[] asm("_binary_p1_default_json_start");

///////////////////////////////////////////////////////////////////////////////
// Configuration
//

#define HAN_MAX_UNITS 4
#define HAN_STORE_MAX 32

typedef struct {
  char token[P1_OBIS_MAX];
  char store[HAN_STORE_MAX];
  uint16_t vclass;
  uint16_t vtype;
  uint8_t sensorindex;
  uint8_t guid_lsb;
  uint8_t zone;
  uint8_t subzone;
  double factor;
  uint8_t nunits;
  char unit_name[HAN_MAX_UNITS][P1_UNIT_MAX];
  uint8_t unit_code[HAN_MAX_UNITS];
  bool average;     // Send the average over the event interval instead of the latest value
  bool unit_warned; // Runtime: warned about a unit not in "units"
  double sum;       // Runtime: sum of values since the last event (average)
  uint32_t count;   // Runtime: number of values in sum
} han_item_t;

typedef struct {
  bool on; // true: "on" alarm (ALARM), false: "off" alarm (ALARM RESET)
  char variable[HAN_STORE_MAX];
  char op; // '>', '<', 'G' (>=) or 'L' (<=)
  double value;
  bool oneshot;
  uint8_t alarm_byte;
  uint8_t zone;
  uint8_t subzone;
  int pair;    // Index of the matching "off"/"on" alarm, -1 if none
  bool active; // Runtime: condition is true
  bool fired;  // Runtime: event sent at least once
  bool raised; // Runtime, "on" alarm of a pair: Alarm sent, Alarm reset not yet
} han_alarm_t;

typedef struct {
  int baudrate;
  int bits;
  char parity;
  int stopbits;
  int rx_gpio;
  bool rx_invert;
  int repeat_gpio;    // Repeater output (echo of the meter data), -1 = off
  bool repeat_invert; // Invert the repeater output in the UART
  uint32_t event_interval; // Seconds
  uint32_t event_gap;      // Shortest time between two paced events (ms)
  int nitems;
  han_item_t items[HAN_MAX_ITEMS];
  int nalarms;
  han_alarm_t alarms[HAN_MAX_ALARMS];
} han_config_t;

static han_config_t s_cfg;
static SemaphoreHandle_t s_cfg_mutex  = NULL;
static volatile bool s_reconfigure    = true; // (Re)initialize the UART
static bool s_stored                  = false; // Configuration comes from NVS

///////////////////////////////////////////////////////////////////////////////
// Status
//

static SemaphoreHandle_t s_stat_mutex = NULL;
static struct {
  bool running;
  uint32_t telegrams;
  uint32_t nocrc;
  uint32_t crc_errors;
  uint32_t overflows;
  uint32_t events;
  uint32_t in_bytes;     // Bytes received since the input was (re)configured
  uint32_t in_telegrams; // Good telegrams since the input was (re)configured
  uint32_t in_hdlc;      // HDLC frame starts (7E Ax) since the input was (re)configured
  uint32_t rep_bytes;    // Bytes repeated since the input was (re)configured
  uint32_t rep_dropped;  // Bytes not repeated because the output buffer was full
  int64_t last_ms; // esp_timer ms of last good telegram, -1 = none
  char header[48];
  char last_error[96];
  char telegram[P1_TELEGRAM_MAX + 1];
} s_stat = { .last_ms = -1 };

static p1_parser_t s_parser; // Large, keep off the task stack

///////////////////////////////////////////////////////////////////////////////
// Config parsing
//

static bool
get_u8(const cJSON *obj, const char *key, uint8_t *out, uint8_t def, char *err, size_t n, const char *where)
{
  const cJSON *j = cJSON_GetObjectItemCaseSensitive(obj, key);
  if (NULL == j) {
    *out = def;
    return true;
  }
  if (!cJSON_IsNumber(j) || (j->valuedouble < 0) || (j->valuedouble > 255) ||
      (j->valuedouble != floor(j->valuedouble))) {
    snprintf(err, n, "%s: \"%s\" must be a whole number 0-255", where, key);
    return false;
  }
  *out = (uint8_t) j->valueint;
  return true;
}

static bool
get_int(const cJSON *obj, const char *key, int *out, int def, int min, int max, char *err, size_t n, const char *where)
{
  const cJSON *j = cJSON_GetObjectItemCaseSensitive(obj, key);
  if (NULL == j) {
    *out = def;
    return true;
  }
  if (!cJSON_IsNumber(j) || (j->valuedouble < min) || (j->valuedouble > max) ||
      (j->valuedouble != floor(j->valuedouble))) {
    snprintf(err, n, "%s: \"%s\" must be a whole number %d-%d", where, key, min, max);
    return false;
  }
  *out = j->valueint;
  return true;
}

static bool
get_str(const cJSON *obj, const char *key, char *out, size_t size, bool required, char *err, size_t n, const char *where)
{
  const cJSON *j = cJSON_GetObjectItemCaseSensitive(obj, key);
  if (NULL == j) {
    out[0] = '\0';
    if (required) {
      snprintf(err, n, "%s: \"%s\" is missing", where, key);
    }
    return !required;
  }
  if (!cJSON_IsString(j) || (NULL == j->valuestring) || (strlen(j->valuestring) >= size)) {
    snprintf(err, n, "%s: \"%s\" must be a text of at most %u characters", where, key, (unsigned) (size - 1));
    return false;
  }
  strcpy(out, j->valuestring);
  return true;
}

static bool
parse_item(const cJSON *j, han_item_t *it, char *err, size_t n, int index)
{
  char where[24];
  int v;
  snprintf(where, sizeof(where), "items[%d]", index);

  if (!cJSON_IsObject(j)) {
    snprintf(err, n, "%s: must be an object", where);
    return false;
  }

  memset(it, 0, sizeof(*it));
  if (!get_str(j, "token", it->token, sizeof(it->token), true, err, n, where) ||
      !get_str(j, "store", it->store, sizeof(it->store), false, err, n, where)) {
    return false;
  }
  if ('\0' == it->token[0]) {
    snprintf(err, n, "%s: \"token\" is empty", where);
    return false;
  }

  if (NULL == cJSON_GetObjectItemCaseSensitive(j, "vscp-class")) {
    snprintf(err, n, "%s: \"vscp-class\" is missing", where);
    return false;
  }
  if (!get_int(j, "vscp-class", &v, 0, 0, 1023 + 1024, err, n, where)) {
    return false;
  }
  it->vclass = (uint16_t) v;
  switch (it->vclass) {
    case VSCP_CLASS1_MEASUREMENT:
    case VSCP_CLASS1_MEASUREMENT64:
    case VSCP_CLASS1_MEASUREZONE:
    case VSCP_CLASS2_MEASUREMENT_STR:
    case VSCP_CLASS2_MEASUREMENT_FLOAT:
      break;
    default:
      snprintf(err, n, "%s: vscp-class %d is not supported (use 10, 60, 65, 1040 or 1060)", where, v);
      return false;
  }

  if (NULL == cJSON_GetObjectItemCaseSensitive(j, "vscp-type")) {
    snprintf(err, n, "%s: \"vscp-type\" is missing", where);
    return false;
  }
  if (!get_int(j, "vscp-type", &v, 0, 0, (it->vclass < 1024) ? 255 : 65535, err, n, where)) {
    return false;
  }
  it->vtype = (uint16_t) v;

  if (!get_u8(j, "sensorindex", &it->sensorindex, 0, err, n, where) ||
      !get_u8(j, "guid-lsb", &it->guid_lsb, 0, err, n, where) || !get_u8(j, "zone", &it->zone, 0, err, n, where) ||
      !get_u8(j, "subzone", &it->subzone, 0, err, n, where)) {
    return false;
  }
  // Average over the event interval: default on for instantaneous values
  // (OBIS group C.7.x: power, current, voltage), off for cumulative values
  // (C.8.x: energy), where an average makes no sense.
  {
    const char *c = strchr(it->token, ':');
    c             = (NULL != c) ? c + 1 : it->token;
    while (isdigit((unsigned char) *c)) {
      c++;
    }
    it->average = (0 == strncmp(c, ".7", 2));
  }
  const cJSON *ja = cJSON_GetObjectItemCaseSensitive(j, "average");
  if (NULL != ja) {
    if (!cJSON_IsBool(ja)) {
      snprintf(err, n, "%s: \"average\" must be true or false", where);
      return false;
    }
    it->average = cJSON_IsTrue(ja);
  }

  if ((VSCP_CLASS1_MEASUREMENT == it->vclass) && (it->sensorindex > 7)) {
    snprintf(err, n, "%s: sensorindex must be 0-7 for vscp-class 10", where);
    return false;
  }

  it->factor      = 1.0;
  const cJSON *jf = cJSON_GetObjectItemCaseSensitive(j, "factor");
  if (NULL != jf) {
    if (!cJSON_IsNumber(jf) || !isfinite(jf->valuedouble)) {
      snprintf(err, n, "%s: \"factor\" must be a number", where);
      return false;
    }
    it->factor = jf->valuedouble;
  }

  const cJSON *ju = cJSON_GetObjectItemCaseSensitive(j, "units");
  if (NULL != ju) {
    if (!cJSON_IsObject(ju)) {
      snprintf(err, n, "%s: \"units\" must be an object like {\"kWh\": 1}", where);
      return false;
    }
    const cJSON *u;
    cJSON_ArrayForEach(u, ju)
    {
      if (it->nunits >= HAN_MAX_UNITS) {
        snprintf(err, n, "%s: at most %d units", where, HAN_MAX_UNITS);
        return false;
      }
      if ((strlen(u->string) >= P1_UNIT_MAX) || !cJSON_IsNumber(u) || (u->valuedouble < 0) ||
          (u->valuedouble > 255)) {
        snprintf(err, n, "%s: units \"%s\" must map to a unit code 0-255", where, u->string);
        return false;
      }
      if (((VSCP_CLASS1_MEASUREMENT == it->vclass) || (VSCP_CLASS1_MEASUREZONE == it->vclass)) &&
          (u->valueint > 3)) {
        snprintf(err, n, "%s: unit code must be 0-3 for vscp-class %d", where, it->vclass);
        return false;
      }
      strcpy(it->unit_name[it->nunits], u->string);
      it->unit_code[it->nunits] = (uint8_t) u->valueint;
      it->nunits++;
    }
  }

  return true;
}

static bool
parse_alarm(const cJSON *j, han_alarm_t *al, const han_config_t *cfg, char *err, size_t n, int index)
{
  char where[24];
  char str[16];
  snprintf(where, sizeof(where), "alarms[%d]", index);

  if (!cJSON_IsObject(j)) {
    snprintf(err, n, "%s: must be an object", where);
    return false;
  }

  memset(al, 0, sizeof(*al));

  if (!get_str(j, "type", str, sizeof(str), true, err, n, where)) {
    return false;
  }
  if (0 == strcasecmp(str, "on")) {
    al->on = true;
  }
  else if (0 != strcasecmp(str, "off")) {
    snprintf(err, n, "%s: \"type\" must be \"on\" or \"off\"", where);
    return false;
  }

  if (!get_str(j, "variable", al->variable, sizeof(al->variable), true, err, n, where)) {
    return false;
  }
  bool found = false;
  for (int i = 0; i < cfg->nitems; i++) {
    found |= (0 == strcmp(cfg->items[i].store, al->variable));
  }
  if (!found) {
    snprintf(err, n, "%s: no item has \"store\": \"%s\"", where, al->variable);
    return false;
  }

  if (!get_str(j, "op", str, sizeof(str), true, err, n, where)) {
    return false;
  }
  if ((0 == strcmp(str, ">")) || (0 == strcasecmp(str, "gt"))) {
    al->op = '>';
  }
  else if ((0 == strcmp(str, "<")) || (0 == strcasecmp(str, "lt"))) {
    al->op = '<';
  }
  else if ((0 == strcmp(str, ">=")) || (0 == strcasecmp(str, "ge"))) {
    al->op = 'G';
  }
  else if ((0 == strcmp(str, "<=")) || (0 == strcasecmp(str, "le"))) {
    al->op = 'L';
  }
  else {
    snprintf(err, n, "%s: \"op\" must be \">\", \">=\", \"<\" or \"<=\"", where);
    return false;
  }

  const cJSON *jv = cJSON_GetObjectItemCaseSensitive(j, "value");
  if ((NULL == jv) || !cJSON_IsNumber(jv)) {
    snprintf(err, n, "%s: \"value\" must be a number", where);
    return false;
  }
  al->value = jv->valuedouble;

  const cJSON *jo = cJSON_GetObjectItemCaseSensitive(j, "one-shot");
  if (NULL != jo) {
    if (!cJSON_IsBool(jo)) {
      snprintf(err, n, "%s: \"one-shot\" must be true or false", where);
      return false;
    }
    al->oneshot = cJSON_IsTrue(jo);
  }

  return get_u8(j, "alarm-byte", &al->alarm_byte, 0, err, n, where) &&
         get_u8(j, "zone", &al->zone, 0, err, n, where) && get_u8(j, "subzone", &al->subzone, 0, err, n, where);
}

// true for ">" and ">=" (alarm on high values)
static bool
op_high(char op)
{
  return ('>' == op) || ('G' == op);
}

// true for ">=" and "<=" (the limit itself is included)
static bool
op_inclusive(char op)
{
  return ('G' == op) || ('L' == op);
}

static const char *
op_text(char op)
{
  switch (op) {
    case 'G':
      return ">=";
    case 'L':
      return "<=";
    case '<':
      return "<";
    default:
      return ">";
  }
}

// Condition of an alarm for a value
static bool
op_true(char op, double value, double limit)
{
  switch (op) {
    case 'G':
      return value >= limit;
    case 'L':
      return value <= limit;
    case '<':
      return value < limit;
    default:
      return value > limit;
  }
}

// Pair each "on" alarm with an "off" alarm on the same variable and alarm
// byte. A pair sends one Alarm reset for each Alarm. Pairs whose "op" is the
// same, or whose limits overlap, are left unpaired. Returns false and a
// description in err (if given) when there is such a pair.
static bool
pair_alarms(han_config_t *cfg, char *err, size_t n)
{
  bool ok = true;
  for (int i = 0; i < cfg->nalarms; i++) {
    cfg->alarms[i].pair = -1;
  }
  for (int i = 0; i < cfg->nalarms; i++) {
    han_alarm_t *on = &cfg->alarms[i];
    if (!on->on) {
      continue;
    }
    for (int k = 0; k < cfg->nalarms; k++) {
      han_alarm_t *off = &cfg->alarms[k];
      if (off->on || (off->pair >= 0) || (off->alarm_byte != on->alarm_byte) ||
          (0 != strcmp(off->variable, on->variable))) {
        continue;
      }
      const char *problem = NULL;
      bool high = op_high(on->op);
      if (op_high(off->op) == high) {
        problem = "need opposite \"op\"";
      }
      // The "off" limit must be on the normal side of the "on" limit,
      // or both conditions could be true at once. Equal limits are fine
      // unless both include the limit (">=" with "<=").
      else if (high ? (off->value > on->value) : (off->value < on->value)) {
        problem = high ? "the \"off\" value must not be above the \"on\" value"
                       : "the \"off\" value must not be below the \"on\" value";
      }
      else if ((off->value == on->value) && op_inclusive(on->op) && op_inclusive(off->op)) {
        problem = "\">=\" and \"<=\" with the same value are both true at that value";
      }
      if (NULL != problem) {
        if (ok && (NULL != err)) {
          snprintf(err,
                   n,
                   "alarms[%d] and alarms[%d] (\"%s\", alarm-byte %u): %s",
                   i,
                   k,
                   on->variable,
                   on->alarm_byte,
                   problem);
        }
        ok = false;
        break;
      }
      on->pair  = k;
      off->pair = i;
      break;
    }
  }
  return ok;
}

static bool
parse_config(const char *json, han_config_t *cfg, char *err, size_t n)
{
  memset(cfg, 0, sizeof(*cfg));
  cfg->baudrate       = 115200;
  cfg->bits           = 8;
  cfg->parity         = 'N';
  cfg->stopbits       = 1;
  cfg->rx_gpio        = 20;
  cfg->repeat_gpio    = -1;
  cfg->event_interval = 0;
  cfg->event_gap      = HAN_PACE_MIN_GAP_MS;

  cJSON *root = cJSON_Parse(json);
  if (NULL == root) {
    const char *at = cJSON_GetErrorPtr();
    int line       = 1;
    if (NULL != at) {
      for (const char *p = json; (p < at) && *p; p++) {
        line += ('\n' == *p);
      }
    }
    snprintf(err, n, "Not valid JSON (near line %d)", line);
    return false;
  }

  bool ok = false;
  if (!cJSON_IsObject(root)) {
    snprintf(err, n, "The configuration must be a JSON object");
    goto done;
  }

  const cJSON *ser = cJSON_GetObjectItemCaseSensitive(root, "serial");
  if (NULL != ser) {
    char parity[4];
    if (!cJSON_IsObject(ser) ||
        !get_int(ser, "baudrate", &cfg->baudrate, 115200, 300, 921600, err, n, "serial") ||
        !get_int(ser, "bits", &cfg->bits, 8, 5, 8, err, n, "serial") ||
        !get_int(ser, "stopbits", &cfg->stopbits, 1, 1, 2, err, n, "serial") ||
        !get_int(ser, "rx-gpio", &cfg->rx_gpio, 20, 0, SOC_GPIO_PIN_COUNT - 1, err, n, "serial") ||
        !get_str(ser, "parity", parity, sizeof(parity), false, err, n, "serial")) {
      if ('\0' == err[0]) {
        snprintf(err, n, "\"serial\" must be an object");
      }
      goto done;
    }
    if ('\0' != parity[0]) {
      cfg->parity = (char) toupper((unsigned char) parity[0]);
      if (((cfg->parity != 'N') && (cfg->parity != 'E') && (cfg->parity != 'O')) || ('\0' != parity[1])) {
        snprintf(err, n, "serial: \"parity\" must be \"N\", \"E\" or \"O\"");
        goto done;
      }
    }
    const cJSON *inv = cJSON_GetObjectItemCaseSensitive(ser, "rx-invert");
    if (NULL != inv) {
      if (!cJSON_IsBool(inv)) {
        snprintf(err, n, "serial: \"rx-invert\" must be true or false");
        goto done;
      }
      cfg->rx_invert = cJSON_IsTrue(inv);
    }
    if (!get_int(ser, "repeat-gpio", &cfg->repeat_gpio, -1, -1, SOC_GPIO_PIN_COUNT - 1, err, n, "serial")) {
      goto done;
    }
    if ((cfg->repeat_gpio >= 0) && !GPIO_IS_VALID_OUTPUT_GPIO(cfg->repeat_gpio)) {
      snprintf(err, n, "serial: GPIO%d can't be used as \"repeat-gpio\"", cfg->repeat_gpio);
      goto done;
    }
    if (cfg->repeat_gpio == cfg->rx_gpio) {
      snprintf(err, n, "serial: \"repeat-gpio\" must differ from \"rx-gpio\"");
      goto done;
    }
    const cJSON *rinv = cJSON_GetObjectItemCaseSensitive(ser, "repeat-invert");
    if (NULL != rinv) {
      if (!cJSON_IsBool(rinv)) {
        snprintf(err, n, "serial: \"repeat-invert\" must be true or false");
        goto done;
      }
      cfg->repeat_invert = cJSON_IsTrue(rinv);
    }
  }

  int interval;
  if (!get_int(root, "event-interval", &interval, 0, 0, 3600, err, n, "config")) {
    goto done;
  }
  cfg->event_interval = (uint32_t) interval;

  int gap;
  if (!get_int(root, "event-gap", &gap, HAN_PACE_MIN_GAP_MS, 0, 5000, err, n, "config")) {
    goto done;
  }
  cfg->event_gap = (uint32_t) gap;

  const cJSON *items = cJSON_GetObjectItemCaseSensitive(root, "items");
  if (NULL != items) {
    if (!cJSON_IsArray(items)) {
      snprintf(err, n, "\"items\" must be an array");
      goto done;
    }
    const cJSON *it;
    cJSON_ArrayForEach(it, items)
    {
      if (cfg->nitems >= HAN_MAX_ITEMS) {
        snprintf(err, n, "At most %d items", HAN_MAX_ITEMS);
        goto done;
      }
      if (!parse_item(it, &cfg->items[cfg->nitems], err, n, cfg->nitems)) {
        goto done;
      }
      cfg->nitems++;
    }
  }

  const cJSON *alarms = cJSON_GetObjectItemCaseSensitive(root, "alarms");
  if (NULL != alarms) {
    if (!cJSON_IsArray(alarms)) {
      snprintf(err, n, "\"alarms\" must be an array");
      goto done;
    }
    const cJSON *al;
    cJSON_ArrayForEach(al, alarms)
    {
      if (cfg->nalarms >= HAN_MAX_ALARMS) {
        snprintf(err, n, "At most %d alarms", HAN_MAX_ALARMS);
        goto done;
      }
      if (!parse_alarm(al, &cfg->alarms[cfg->nalarms], cfg, err, n, cfg->nalarms)) {
        goto done;
      }
      cfg->nalarms++;
    }
  }
  pair_alarms(cfg, NULL, 0); // Lenient here, so a stored configuration still loads

  ok = true;

done:
  cJSON_Delete(root);
  return ok;
}

///////////////////////////////////////////////////////////////////////////////
// Events
//

static void
put_be(uint8_t *dst, const void *src, size_t len)
{
  const uint8_t *s = (const uint8_t *) src;
  for (size_t i = 0; i < len; i++) {
    dst[i] = s[len - 1 - i]; // ESP32 is little endian, VSCP is big endian
  }
}

static void
init_event(vscp_event_t *ev, uint16_t vclass, uint16_t vtype, uint8_t guid_lsb)
{
  memset(ev, 0, sizeof(*ev));
  ev->head       = HAN_HEAD;
  ev->vscp_class = vclass;
  ev->vscp_type  = vtype;
  ev->timestamp  = (uint32_t) esp_timer_get_time();
  memcpy(ev->GUID, g_persistent.guid, 16);
  ev->GUID[15] = guid_lsb;

  time_t now = time(NULL);
  if (now >= TIME_VALID_S) {
    struct tm tm;
    gmtime_r(&now, &tm); // VSCP time is UTC
    ev->year   = (uint16_t) (tm.tm_year + 1900);
    ev->month  = (uint8_t) (tm.tm_mon + 1);
    ev->day    = (uint8_t) tm.tm_mday;
    ev->hour   = (uint8_t) tm.tm_hour;
    ev->minute = (uint8_t) tm.tm_min;
    ev->second = (uint8_t) tm.tm_sec;
  }
}

static void
send_event(vscp_event_t *ev)
{
  dispatch_event_to_transports(ev);
  if ((NULL != s_stat_mutex) && (pdTRUE == xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(50)))) {
    s_stat.events++;
    xSemaphoreGive(s_stat_mutex);
  }
}

///////////////////////////////////////////////////////////////////////////////
// Pacing
//
// WiFi transmission draws the highest current, and the P1 port gives at most
// 250 mA. Instead of sending all measurement events of a telegram at once,
// they are queued here and sent evenly spread over the event period (the
// event interval, or the telegram interval when that is longer), at least
// HAN_PACE_MIN_GAP_MS apart. Each event keeps the time stamp of its reading.
// A new reading replaces an older one of the same item that has not been
// sent yet, so the queue stays bounded and never sends stale values. Alarms
// are not paced.
//

typedef struct {
  vscp_event_t *ev;
  int key;      // Item index
  uint32_t gen; // Batch the event belongs to
} pace_entry_t;

static SemaphoreHandle_t s_pace_mutex = NULL;
static TaskHandle_t s_pace_task       = NULL;
static pace_entry_t s_pace[HAN_PACE_MAX];
static int s_pace_n        = 0; // Events in the queue
static int s_pace_next     = 0; // Next event to send
static int64_t s_pace_t0   = 0; // Start of the schedule (us)
static int64_t s_pace_slot = 0; // Time between two events (us)
static uint32_t s_pace_gen = 0; // Current batch

// Start a new batch. Events not sent yet stay queued (moved to the front).
static void
pace_begin(void)
{
  xSemaphoreTake(s_pace_mutex, portMAX_DELAY);
  int n = 0;
  for (int i = s_pace_next; i < s_pace_n; i++) {
    s_pace[n++] = s_pace[i];
  }
  s_pace_n    = n;
  s_pace_next = 0;
  s_pace_gen++;
  xSemaphoreGive(s_pace_mutex);
}

// Queue a copy of the measurement event of item "key". An event of the same
// item left over from an earlier batch is replaced by the newer reading. (An
// item whose token matches several lines gives several events per batch:
// those are all kept.)
static void
pace_add(const vscp_event_t *ev, int key)
{
  vscp_event_t *pnew = vscp_fwhlp_mkEventCopy(ev);
  if (NULL == pnew) {
    send_event((vscp_event_t *) ev); // Out of memory: send without pacing
    return;
  }

  vscp_event_t *old = NULL;
  xSemaphoreTake(s_pace_mutex, portMAX_DELAY);
  int i;
  for (i = s_pace_next; i < s_pace_n; i++) {
    if ((s_pace[i].key == key) && (s_pace[i].gen != s_pace_gen)) {
      break;
    }
  }
  if (i < s_pace_n) {
    old           = s_pace[i].ev; // Stale reading
    s_pace[i].ev  = pnew;
    s_pace[i].gen = s_pace_gen;
    pnew          = NULL;
  }
  else if (s_pace_n < HAN_PACE_MAX) {
    s_pace[s_pace_n].ev  = pnew;
    s_pace[s_pace_n].key = key;
    s_pace[s_pace_n].gen = s_pace_gen;
    s_pace_n++;
    pnew = NULL;
  }
  xSemaphoreGive(s_pace_mutex);

  if (NULL != old) {
    vscp_fwhlp_deleteEvent(&old);
  }
  if (NULL != pnew) { // Queue full
    send_event(pnew);
    vscp_fwhlp_deleteEvent(&pnew);
  }
}

// Spread the queued events over period_ms, at least gap_ms apart. The first
// event goes at once.
static void
pace_commit(int64_t period_ms, int64_t gap_ms)
{
  xSemaphoreTake(s_pace_mutex, portMAX_DELAY);
  int n       = s_pace_n - s_pace_next;
  s_pace_t0   = esp_timer_get_time();
  s_pace_slot = (n > 1) ? (period_ms * 1000 * HAN_PACE_USE / 100) / n : 0;
  if (s_pace_slot < gap_ms * 1000) {
    s_pace_slot = gap_ms * 1000;
  }
  xSemaphoreGive(s_pace_mutex);
  xTaskNotifyGive(s_pace_task);
}

static void
pace_task(void *pvParameters)
{
  while (true) {
    vscp_event_t *ev = NULL;
    TickType_t wait  = portMAX_DELAY;

    xSemaphoreTake(s_pace_mutex, portMAX_DELAY);
    if (s_pace_next < s_pace_n) {
      int64_t due = s_pace_t0 + (int64_t) s_pace_next * s_pace_slot;
      int64_t now = esp_timer_get_time();
      if (now >= due) {
        ev = s_pace[s_pace_next++].ev;
      }
      else {
        wait = pdMS_TO_TICKS((due - now + 999) / 1000);
        if (0 == wait) {
          wait = 1;
        }
      }
    }
    xSemaphoreGive(s_pace_mutex);

    if (NULL != ev) {
      send_event(ev);
      vscp_fwhlp_deleteEvent(&ev);
      continue;
    }
    ulTaskNotifyTake(pdTRUE, wait);
  }
}

static uint8_t
unit_code(han_item_t *it, const char *unit)
{
  for (int i = 0; i < it->nunits; i++) {
    if (0 == strcasecmp(it->unit_name[i], unit)) { // Meters write "kvarh", configs "kVArh"
      return it->unit_code[i];
    }
  }
  if (!it->unit_warned) {
    it->unit_warned = true;
    ESP_LOGW(TAG, "%s: unit \"%s\" not in \"units\", using unit code 0", it->token, unit);
  }
  return 0;
}

static void
send_measurement(han_config_t *cfg, han_item_t *it, double value, const char *unit)
{
  uint8_t data[48];
  uint16_t size = 0;
  uint8_t code  = unit_code(it, unit);
  float f       = (float) value;

  switch (it->vclass) {

    case VSCP_CLASS1_MEASUREMENT:
      data[0] = VSCP_DATACODING_SINGLE | ((code & 3) << 3) | (it->sensorindex & 7);
      put_be(data + 1, &f, 4);
      size = 5;
      break;

    case VSCP_CLASS1_MEASUREMENT64:
      put_be(data, &value, 8);
      size = 8;
      break;

    case VSCP_CLASS1_MEASUREZONE:
      data[0] = it->sensorindex;
      data[1] = it->zone;
      data[2] = it->subzone;
      data[3] = VSCP_DATACODING_SINGLE | ((code & 3) << 3);
      put_be(data + 4, &f, 4);
      size = 8;
      break;

    case VSCP_CLASS2_MEASUREMENT_STR: {
      data[0] = it->sensorindex;
      data[1] = it->zone;
      data[2] = it->subzone;
      data[3] = code;
      int n   = snprintf((char *) data + 4, sizeof(data) - 4, "%.3f", value);
      if ((n <= 0) || ((size_t) n >= sizeof(data) - 4)) {
        return;
      }
      // Drop trailing zeros: "1780.000" -> "1780", "232.400" -> "232.4"
      char *s = (char *) data + 4;
      while ((n > 1) && ('0' == s[n - 1])) {
        n--;
      }
      if ('.' == s[n - 1]) {
        n--;
      }
      size = (uint16_t) (4 + n);
    } break;

    case VSCP_CLASS2_MEASUREMENT_FLOAT:
      data[0] = it->sensorindex;
      data[1] = it->zone;
      data[2] = it->subzone;
      data[3] = code;
      put_be(data + 4, &value, 8);
      size = 12;
      break;

    default:
      return;
  }

  vscp_event_t ev;
  init_event(&ev, it->vclass, it->vtype, it->guid_lsb);
  ev.sizeData = size;
  ev.pdata    = data;
  pace_add(&ev, (int) (it - cfg->items));
}

// Alarms on store name "store" with the new value. Call with config lock held.
//
// An alarm on its own is sent when its condition becomes true, and again
// after the condition has been false. An "on" alarm paired with an "off"
// alarm (see pair_alarms) is sent once, and not again until the "off" alarm
// has sent Alarm reset; the "off" alarm is sent only after an Alarm.
static void
check_alarms(han_config_t *cfg, const han_item_t *it, double value)
{
  for (int i = 0; i < cfg->nalarms; i++) {
    han_alarm_t *al = &cfg->alarms[i];
    if (0 != strcmp(al->variable, it->store)) {
      continue;
    }

    bool cond = op_true(al->op, value, al->value);
    if (!cond) {
      al->active = false; // Re-arm
      continue;
    }
    if (al->active || (al->oneshot && al->fired)) {
      continue; // Only on the change into the condition
    }
    al->active = true;

    if (al->pair >= 0) {
      han_alarm_t *on = al->on ? al : &cfg->alarms[al->pair];
      if (al->on == on->raised) {
        continue; // Alarm already sent, or no Alarm to reset
      }
      on->raised = al->on;
    }
    al->fired = true;

    uint8_t data[3] = { al->alarm_byte, al->zone, al->subzone };
    vscp_event_t ev;
    init_event(&ev, VSCP_CLASS1_ALARM, al->on ? VSCP_TYPE_ALARM_ALARM : VSCP_TYPE_ALARM_RESET, it->guid_lsb);
    ev.sizeData = sizeof(data);
    ev.pdata    = data;
    send_event(&ev);
    ESP_LOGI(TAG,
             "Alarm %s: %s %.3f %s %.3f",
             al->on ? "on" : "off",
             al->variable,
             value,
             op_text(al->op),
             al->value);
  }
}

///////////////////////////////////////////////////////////////////////////////
// Telegram handling
//

// OBIS codes shown on the power page, in power_channel_t order
static const char *const s_power_obis[POWER_CH_COUNT] = {
  "1-0:1.8.0",  "1-0:2.8.0",  "1-0:3.8.0",  "1-0:4.8.0",  "1-0:1.7.0",  "1-0:2.7.0",  "1-0:3.7.0",
  "1-0:4.7.0",  "1-0:21.7.0", "1-0:41.7.0", "1-0:61.7.0", "1-0:22.7.0", "1-0:42.7.0", "1-0:62.7.0",
  "1-0:23.7.0", "1-0:43.7.0", "1-0:63.7.0", "1-0:24.7.0", "1-0:44.7.0", "1-0:64.7.0", "1-0:32.7.0",
  "1-0:52.7.0", "1-0:72.7.0", "1-0:31.7.0", "1-0:51.7.0", "1-0:71.7.0"
};

typedef struct {
  han_config_t *cfg;
  bool send;          // Send measurement events for this telegram
  char meter_id[48];  // 0-0:96.1.0 / 0-0:96.1.1 if present
  char stamp[16];     // 0-0:1.0.0 if present
  bool have_total[2]; // 1.8.0 / 2.8.0 seen
  double tariff[2];   // Sum of 1.8.1+1.8.2 / 2.8.1+2.8.2 (Dutch DSMR meters)
  bool have_tariff[2];
} telegram_ctx_t;

// Value in the power page's units (kWh, kW, kvar, kvarh, V, A)
static double
display_value(const p1_line_t *l)
{
  const char *u = l->unit;
  if ((0 == strcasecmp(u, "W")) || (0 == strcasecmp(u, "Wh")) || (0 == strcasecmp(u, "var")) ||
      (0 == strcasecmp(u, "varh"))) {
    return l->number / 1000.0;
  }
  return l->number;
}

static void
on_line(const p1_line_t *l, void *pctx)
{
  telegram_ctx_t *ctx = (telegram_ctx_t *) pctx;

  if ((0 == strcmp(l->obis, "0-0:96.1.0")) || (0 == strcmp(l->obis, "0-0:96.1.1"))) {
    strncpy(ctx->meter_id, l->value, sizeof(ctx->meter_id) - 1);
  }
  else if (0 == strcmp(l->obis, "0-0:1.0.0")) {
    strncpy(ctx->stamp, l->value, sizeof(ctx->stamp) - 1);
  }

  if (!l->is_number) {
    return;
  }

  // Power page
  for (int ch = 0; ch < POWER_CH_COUNT; ch++) {
    if (0 == strcmp(l->obis, s_power_obis[ch])) {
      power_data_set((power_channel_t) ch, display_value(l));
      if (ch <= POWER_CH_ENERGY_ACT_EXPORT) {
        ctx->have_total[ch] = true;
      }
      break;
    }
  }
  for (int d = 0; d < 2; d++) {
    char t1[16], t2[16];
    snprintf(t1, sizeof(t1), "1-0:%d.8.1", d + 1);
    snprintf(t2, sizeof(t2), "1-0:%d.8.2", d + 1);
    if ((0 == strcmp(l->obis, t1)) || (0 == strcmp(l->obis, t2))) {
      ctx->tariff[d] += display_value(l);
      ctx->have_tariff[d] = true;
    }
  }

  // Configured items (prefix match on token, as the driver does)
  for (int i = 0; i < ctx->cfg->nitems; i++) {
    han_item_t *it = &ctx->cfg->items[i];
    if (0 != strncmp(l->obis, it->token, strlen(it->token))) {
      continue;
    }
    double value = l->number * it->factor;
    if (it->average) {
      it->sum += value;
      it->count++;
    }
    if (ctx->send) {
      if (it->average && (it->count > 0)) {
        send_measurement(ctx->cfg, it, it->sum / (double) it->count, l->unit);
        it->sum   = 0;
        it->count = 0;
      }
      else {
        send_measurement(ctx->cfg, it, value, l->unit);
      }
    }
    if ('\0' != it->store[0]) {
      check_alarms(ctx->cfg, it, value);
    }
  }
}

// Set the clock from the meter's time stamp (YYMMDDhhmmssX, local time,
// X = W winter / S summer) if SNTP has not set it.
static void
set_time_from_meter(const char *stamp)
{
  if ((time(NULL) >= TIME_VALID_S) || (13 != strlen(stamp))) {
    return;
  }
  for (int i = 0; i < 12; i++) {
    if (!isdigit((unsigned char) stamp[i])) {
      return;
    }
  }

  struct tm tm = { 0 };
  int v[6];
  for (int i = 0; i < 6; i++) {
    v[i] = (stamp[2 * i] - '0') * 10 + (stamp[2 * i + 1] - '0');
  }
  tm.tm_year  = 100 + v[0];
  tm.tm_mon   = v[1] - 1;
  tm.tm_mday  = v[2];
  tm.tm_hour  = v[3];
  tm.tm_min   = v[4];
  tm.tm_sec   = v[5];
  tm.tm_isdst = ('S' == stamp[12]) ? 1 : (('W' == stamp[12]) ? 0 : -1);

  time_t t = mktime(&tm);
  if (t >= TIME_VALID_S) {
    struct timeval tv = { .tv_sec = t, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    ESP_LOGI(TAG, "Clock set from meter time stamp %s", stamp);
  }
}

static void
handle_telegram(const p1_parser_t *p)
{
  static int64_t s_last_events_ms   = -1000000;
  static int64_t s_last_telegram_ms = -1;
  int64_t now_ms                    = esp_timer_get_time() / 1000;
  telegram_ctx_t ctx              = { 0 };
  char header[48];

  if (pdTRUE != xSemaphoreTake(s_cfg_mutex, pdMS_TO_TICKS(500))) {
    return;
  }

  ctx.cfg  = &s_cfg;
  ctx.send = (0 == s_cfg.event_interval) || ((now_ms - s_last_events_ms) >= (int64_t) s_cfg.event_interval * 1000);
  if (ctx.send) {
    s_last_events_ms = now_ms;
    pace_begin();
  }

  // Period the events are spread over: the event interval, or the time
  // between telegrams when that is longer (1 s until it is known, at most 60 s)
  int64_t tel_ms = (s_last_telegram_ms >= 0) ? (now_ms - s_last_telegram_ms) : 1000;
  if ((tel_ms <= 0) || (tel_ms > 60000)) {
    tel_ms = 1000;
  }
  s_last_telegram_ms = now_ms;
  int64_t period_ms  = (int64_t) s_cfg.event_interval * 1000;
  if (period_ms < tel_ms) {
    period_ms = tel_ms;
  }
  int64_t gap_ms = (int64_t) s_cfg.event_gap;

  p1_for_each_line(p->buf, p->len, on_line, &ctx, header, sizeof(header));
  xSemaphoreGive(s_cfg_mutex);

  if (ctx.send) {
    pace_commit(period_ms, gap_ms);
  }

  // Dutch meters only report per tariff
  for (int d = 0; d < 2; d++) {
    if (!ctx.have_total[d] && ctx.have_tariff[d]) {
      power_data_set((0 == d) ? POWER_CH_ENERGY_ACT_IMPORT : POWER_CH_ENERGY_ACT_EXPORT, ctx.tariff[d]);
    }
  }

  set_time_from_meter(ctx.stamp);
  power_data_commit(('\0' != ctx.meter_id[0]) ? ctx.meter_id : header);

  if (pdTRUE == xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(50))) {
    s_stat.last_ms = now_ms;
    strncpy(s_stat.header, header, sizeof(s_stat.header) - 1);
    memcpy(s_stat.telegram, p->buf, p->len + 1);
    xSemaphoreGive(s_stat_mutex);
  }
}

static void
count_error(p1_result_t r, const p1_parser_t *p)
{
  if (pdTRUE != xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(50))) {
    return;
  }
  if (P1_ERR_CRC == r) {
    s_stat.crc_errors++;
    snprintf(s_stat.last_error,
             sizeof(s_stat.last_error),
             "CRC error: meter %04X, calculated %04X",
             p->crc_meter,
             p->crc_calc);
  }
  else {
    s_stat.overflows++;
    snprintf(s_stat.last_error, sizeof(s_stat.last_error), "Telegram longer than %d bytes", P1_TELEGRAM_MAX);
  }
  xSemaphoreGive(s_stat_mutex);
}

///////////////////////////////////////////////////////////////////////////////
// UART
//

static bool
uart_setup(void)
{
  if (uart_is_driver_installed(HAN_UART)) {
    uart_driver_delete(HAN_UART);
  }

  xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
  uart_config_t uc = {
    .baud_rate  = s_cfg.baudrate,
    .data_bits  = (uart_word_length_t) (UART_DATA_5_BITS + (s_cfg.bits - 5)),
    .parity     = ('E' == s_cfg.parity) ? UART_PARITY_EVEN : (('O' == s_cfg.parity) ? UART_PARITY_ODD : UART_PARITY_DISABLE),
    .stop_bits  = (2 == s_cfg.stopbits) ? UART_STOP_BITS_2 : UART_STOP_BITS_1,
    .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    .source_clk = UART_SCLK_DEFAULT,
  };
  int rx_gpio     = s_cfg.rx_gpio;
  bool invert     = s_cfg.rx_invert;
  int rep_gpio    = s_cfg.repeat_gpio;
  bool rep_invert = s_cfg.repeat_invert;
  xSemaphoreGive(s_cfg_mutex);

  // Release the previous repeater pin when it is turned off or moved, so it
  // no longer carries the UART's TX signal
  static int s_active_rep_gpio = -1;
  if ((s_active_rep_gpio >= 0) && (s_active_rep_gpio != rep_gpio)) {
    gpio_reset_pin((gpio_num_t) s_active_rep_gpio);
  }
  s_active_rep_gpio = rep_gpio;

  // The repeater uses the same UART's transmitter: same speed and format as
  // the meter. A TX buffer keeps uart_write_bytes() from blocking the reader.
  esp_err_t rv = uart_driver_install(HAN_UART, HAN_RX_BUF, (rep_gpio >= 0) ? HAN_TX_BUF : 0, 0, NULL, 0);
  if (ESP_OK == rv) {
    rv = uart_param_config(HAN_UART, &uc);
  }
  if (ESP_OK == rv) {
    rv = uart_set_pin(HAN_UART,
                      (rep_gpio >= 0) ? rep_gpio : UART_PIN_NO_CHANGE,
                      rx_gpio,
                      UART_PIN_NO_CHANGE,
                      UART_PIN_NO_CHANGE);
  }
  if (ESP_OK == rv) {
    uint32_t inv = (invert ? UART_SIGNAL_RXD_INV : 0) | (((rep_gpio >= 0) && rep_invert) ? UART_SIGNAL_TXD_INV : 0);
    rv           = uart_set_line_inverse(HAN_UART, inv ? inv : UART_SIGNAL_INV_DISABLE);
  }

  if (ESP_OK != rv) {
    ESP_LOGE(TAG, "UART setup failed: %s", esp_err_to_name(rv));
    if (pdTRUE == xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(50))) {
      snprintf(s_stat.last_error, sizeof(s_stat.last_error), "UART setup failed: %s", esp_err_to_name(rv));
      xSemaphoreGive(s_stat_mutex);
    }
    return false;
  }

  ESP_LOGI(TAG,
           "Reading meter on GPIO%d, %d %d%c%d%s",
           rx_gpio,
           uc.baud_rate,
           s_cfg.bits,
           s_cfg.parity,
           s_cfg.stopbits,
           invert ? ", inverted" : "");
  if (rep_gpio >= 0) {
    ESP_LOGI(TAG, "Repeating meter data on GPIO%d%s", rep_gpio, rep_invert ? ", inverted" : "");
  }
  p1_parser_init(&s_parser);

  // Count from scratch with the new settings (used to tell whether they work)
  if (pdTRUE == xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(50))) {
    s_stat.in_bytes     = 0;
    s_stat.in_telegrams = 0;
    s_stat.in_hdlc      = 0;
    s_stat.rep_bytes    = 0;
    s_stat.rep_dropped  = 0;
    xSemaphoreGive(s_stat_mutex);
  }
  return true;
}

static void
han_task(void *pvParameters)
{
  uint8_t buf[128];
  bool uart_ok       = false;
  bool invalidated   = true;
  uint8_t prev       = 0;     // Last byte of the previous read, for 7E Ax across reads
  bool hdlc_reported = false; // Binary format warning logged since the input was set up
  bool repeat        = false; // Repeater output active

  while (true) {

    if (s_reconfigure) {
      s_reconfigure = false;
      uart_ok       = uart_setup();
      prev          = 0;
      if (pdTRUE == xSemaphoreTake(s_cfg_mutex, portMAX_DELAY)) {
        repeat = uart_ok && (s_cfg.repeat_gpio >= 0);
        xSemaphoreGive(s_cfg_mutex);
      }
      hdlc_reported = false;
    }

    if (!uart_ok) {
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    int n = uart_read_bytes(HAN_UART, buf, sizeof(buf), pdMS_TO_TICKS(200));

    // Repeater: pass the meter data on unchanged, before parsing, so a second
    // P1 device sees it with as little delay as possible. Never block: if the
    // output can't keep up, drop and count.
    if (repeat && (n > 0)) {
      size_t room    = 0;
      uint32_t sent  = 0;
      if ((ESP_OK == uart_get_tx_buffer_free_size(HAN_UART, &room)) && (room >= (size_t) n)) {
        int w = uart_write_bytes(HAN_UART, buf, (size_t) n);
        sent  = (w > 0) ? (uint32_t) w : 0;
      }
      if (pdTRUE == xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(50))) {
        s_stat.rep_bytes += sent;
        s_stat.rep_dropped += (uint32_t) n - sent;
        xSemaphoreGive(s_stat_mutex);
      }
    }

    if (n > 0) {
      // Some meters (e.g. Aidon 6442SE/653X in Sweden) send binary DLMS/COSEM
      // in HDLC frames instead of ASCII telegrams. Each frame starts with the
      // flag 0x7E followed by the frame format byte 0xAx. '~' (0x7E) does not
      // occur in ASCII telegrams, so this tells the user why nothing is parsed.
      uint32_t hdlc = 0;
      for (int i = 0; i < n; i++) {
        if ((0x7E == prev) && (0xA0 == (buf[i] & 0xF0))) {
          hdlc++;
        }
        prev = buf[i];
      }
      if (pdTRUE == xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(50))) {
        s_stat.in_bytes += (uint32_t) n;
        s_stat.in_hdlc += hdlc;
        bool warn = !hdlc_reported && (s_stat.in_hdlc >= HAN_HDLC_MIN_FRAMES) && (0 == s_stat.in_telegrams);
        xSemaphoreGive(s_stat_mutex);
        if (warn) {
          hdlc_reported = true;
          ESP_LOGW(TAG,
                   "The meter sends binary HDLC frames (DLMS/COSEM), not ASCII P1 telegrams. "
                   "This format is not supported: ask the grid company to switch the port to ASCII P1.");
        }
      }
    }
    for (int i = 0; i < n; i++) {
      p1_result_t r = p1_parser_feed(&s_parser, buf[i]);
      if ((P1_TELEGRAM == r) || (P1_TELEGRAM_NOCRC == r)) {
        if (pdTRUE == xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(50))) {
          s_stat.telegrams++;
          s_stat.in_telegrams++;
          s_stat.nocrc += (P1_TELEGRAM_NOCRC == r);
          xSemaphoreGive(s_stat_mutex);
        }
        handle_telegram(&s_parser);
        invalidated = false;
      }
      else if ((P1_ERR_CRC == r) || (P1_ERR_OVERFLOW == r)) {
        count_error(r, &s_parser);
      }
    }

    // No telegrams for a while: meter disconnected
    if (!invalidated) {
      int64_t last = -1;
      if (pdTRUE == xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(50))) {
        last = s_stat.last_ms;
        xSemaphoreGive(s_stat_mutex);
      }
      if ((last >= 0) && ((esp_timer_get_time() / 1000 - last) > HAN_NO_DATA_MS)) {
        ESP_LOGW(TAG, "No telegram from the meter for %d s", HAN_NO_DATA_MS / 1000);
        power_data_invalidate();
        invalidated = true;
      }
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// Storage
//

// Read the stored configuration. Caller frees. NULL if none.
static char *
load_stored(void)
{
  nvs_handle_t h;
  if (ESP_OK != nvs_open(HAN_NVS_NAMESPACE, NVS_READONLY, &h)) {
    return NULL;
  }
  size_t len = 0;
  char *json = NULL;
  if ((ESP_OK == nvs_get_blob(h, HAN_NVS_KEY, NULL, &len)) && (len > 0) && (len <= HAN_CONFIG_MAX + 1)) {
    json = (char *) malloc(len + 1);
    if ((NULL != json) && (ESP_OK != nvs_get_blob(h, HAN_NVS_KEY, json, &len))) {
      free(json);
      json = NULL;
    }
    if (NULL != json) {
      json[len] = '\0';
    }
  }
  nvs_close(h);
  return json;
}

// Copy a parsed configuration into use. Serial changes reinitialize the UART.
static void
apply_config(const han_config_t *cfg)
{
  xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
  bool serial_changed = (cfg->baudrate != s_cfg.baudrate) || (cfg->bits != s_cfg.bits) ||
                        (cfg->parity != s_cfg.parity) || (cfg->stopbits != s_cfg.stopbits) ||
                        (cfg->rx_gpio != s_cfg.rx_gpio) || (cfg->rx_invert != s_cfg.rx_invert) ||
                        (cfg->repeat_gpio != s_cfg.repeat_gpio) || (cfg->repeat_invert != s_cfg.repeat_invert);
  memcpy(&s_cfg, cfg, sizeof(s_cfg));
  xSemaphoreGive(s_cfg_mutex);

  if (serial_changed) {
    s_reconfigure = true;
  }
}

///////////////////////////////////////////////////////////////////////////////
// Public API
//

const char *
han_get_default_config(void)
{
  return p1_default_json_start;
}

char *
han_get_config(void)
{
  char *json = load_stored();
  return (NULL != json) ? json : strdup(p1_default_json_start);
}

esp_err_t
han_set_config(const char *json, char *err, size_t err_size)
{
  err[0] = '\0';
  if (strlen(json) > HAN_CONFIG_MAX) {
    snprintf(err, err_size, "Configuration is larger than %d bytes", HAN_CONFIG_MAX);
    return ESP_ERR_INVALID_ARG;
  }

  han_config_t *cfg = (han_config_t *) malloc(sizeof(han_config_t));
  if (NULL == cfg) {
    snprintf(err, err_size, "Out of memory");
    return ESP_ERR_NO_MEM;
  }
  if (!parse_config(json, cfg, err, err_size) || !pair_alarms(cfg, err, err_size)) {
    free(cfg);
    return ESP_ERR_INVALID_ARG;
  }

  nvs_handle_t h;
  esp_err_t rv = nvs_open(HAN_NVS_NAMESPACE, NVS_READWRITE, &h);
  if (ESP_OK == rv) {
    rv = nvs_set_blob(h, HAN_NVS_KEY, json, strlen(json));
    if (ESP_OK == rv) {
      rv = nvs_commit(h);
    }
    nvs_close(h);
  }
  if (ESP_OK != rv) {
    snprintf(err, err_size, "Could not save: %s", esp_err_to_name(rv));
    free(cfg);
    return rv;
  }

  s_stored = true;
  apply_config(cfg);
  free(cfg);
  ESP_LOGI(TAG, "New configuration saved and applied");
  return ESP_OK;
}

esp_err_t
han_reset_config(void)
{
  nvs_handle_t h;
  if (ESP_OK == nvs_open(HAN_NVS_NAMESPACE, NVS_READWRITE, &h)) {
    nvs_erase_key(h, HAN_NVS_KEY);
    nvs_commit(h);
    nvs_close(h);
  }

  han_config_t *cfg = (han_config_t *) malloc(sizeof(han_config_t));
  char err[96];
  if ((NULL == cfg) || !parse_config(p1_default_json_start, cfg, err, sizeof(err))) {
    free(cfg);
    return ESP_FAIL;
  }
  s_stored = false;
  apply_config(cfg);
  free(cfg);
  return ESP_OK;
}

char *
han_status_json(void)
{
  cJSON *root = cJSON_CreateObject();
  if (NULL == root) {
    return NULL;
  }

  if ((NULL != s_stat_mutex) && (pdTRUE == xSemaphoreTake(s_stat_mutex, pdMS_TO_TICKS(200)))) {
    int64_t now = esp_timer_get_time() / 1000;
    cJSON_AddBoolToObject(root, "running", s_stat.running);
    cJSON_AddNumberToObject(root, "telegrams", s_stat.telegrams);
    cJSON_AddNumberToObject(root, "nocrc", s_stat.nocrc);
    cJSON_AddNumberToObject(root, "crc-errors", s_stat.crc_errors);
    cJSON_AddNumberToObject(root, "overflows", s_stat.overflows);
    cJSON_AddNumberToObject(root, "events", s_stat.events);
    cJSON_AddNumberToObject(root, "input-bytes", s_stat.in_bytes);
    cJSON_AddNumberToObject(root, "input-telegrams", s_stat.in_telegrams);
    cJSON_AddNumberToObject(root, "input-hdlc-frames", s_stat.in_hdlc);
    cJSON_AddNumberToObject(root, "repeat-bytes", s_stat.rep_bytes);
    cJSON_AddNumberToObject(root, "repeat-dropped", s_stat.rep_dropped);
    cJSON_AddNumberToObject(root, "age", (s_stat.last_ms < 0) ? -1 : (double) (now - s_stat.last_ms));
    cJSON_AddStringToObject(root, "header", s_stat.header);
    cJSON_AddStringToObject(root, "last-error", s_stat.last_error);
    cJSON_AddStringToObject(root, "telegram", s_stat.telegram);
    xSemaphoreGive(s_stat_mutex);
  }

  if ((NULL != s_cfg_mutex) && (pdTRUE == xSemaphoreTake(s_cfg_mutex, pdMS_TO_TICKS(200)))) {
    cJSON_AddBoolToObject(root, "stored", s_stored);
    cJSON_AddNumberToObject(root, "rx-gpio", s_cfg.rx_gpio);
    cJSON_AddNumberToObject(root, "baudrate", s_cfg.baudrate);
    cJSON_AddNumberToObject(root, "bits", s_cfg.bits);
    char parity[2] = { s_cfg.parity, '\0' };
    cJSON_AddStringToObject(root, "parity", parity);
    cJSON_AddNumberToObject(root, "stopbits", s_cfg.stopbits);
    cJSON_AddBoolToObject(root, "rx-invert", s_cfg.rx_invert);
    cJSON_AddNumberToObject(root, "repeat-gpio", s_cfg.repeat_gpio);
    cJSON_AddBoolToObject(root, "repeat-invert", s_cfg.repeat_invert);

    // Node GUID; P1 events use it with the last byte set to the item's guid-lsb
    char strguid[48];
    vscp_fwhlp_writeGuidToString(strguid, g_persistent.guid);
    cJSON_AddStringToObject(root, "guid", strguid);
    const char *problem = node_guid_check(g_persistent.guid);
    if (NULL != problem) {
      cJSON_AddStringToObject(root, "guid-problem", problem);
    }
    cJSON_AddNumberToObject(root, "items", s_cfg.nitems);
    cJSON_AddNumberToObject(root, "alarms", s_cfg.nalarms);
    xSemaphoreGive(s_cfg_mutex);
  }

  char *json = cJSON_PrintUnformatted(root);
  cJSON_Delete(root);
  return json;
}

esp_err_t
han_start(void)
{
  if (NULL != s_cfg_mutex) {
    return ESP_OK; // Already running
  }

  s_cfg_mutex  = xSemaphoreCreateMutex();
  s_stat_mutex = xSemaphoreCreateMutex();
  s_pace_mutex = xSemaphoreCreateMutex();
  if ((NULL == s_cfg_mutex) || (NULL == s_stat_mutex) || (NULL == s_pace_mutex)) {
    return ESP_ERR_NO_MEM;
  }
  if (pdPASS != xTaskCreate(pace_task, "han_pace", HAN_PACE_STACK, NULL, 5, &s_pace_task)) {
    return ESP_ERR_NO_MEM;
  }

  power_data_init();

  // Stored configuration, or the default if there is none or it is broken
  char err[128] = "";
  char *json    = load_stored();
  if ((NULL != json) && parse_config(json, &s_cfg, err, sizeof(err))) {
    s_stored = true;
  }
  else {
    if (NULL != json) {
      ESP_LOGE(TAG, "Stored configuration not valid (%s), using default", err);
    }
    if (!parse_config(p1_default_json_start, &s_cfg, err, sizeof(err))) {
      ESP_LOGE(TAG, "Default configuration not valid: %s", err);
    }
  }
  free(json);

  ESP_LOGI(TAG,
           "%d items, %d alarms, events every %lu s (%s configuration)",
           s_cfg.nitems,
           s_cfg.nalarms,
           (unsigned long) s_cfg.event_interval,
           s_stored ? "stored" : "default");

  if (pdPASS != xTaskCreate(han_task, "han", HAN_TASK_STACK, NULL, 5, NULL)) {
    return ESP_ERR_NO_MEM;
  }
  s_stat.running = true;
  return ESP_OK;
}
