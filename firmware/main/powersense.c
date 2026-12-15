/*
  File: powersense.c

  VSCP Smart meter i/f (VSCP-SMP1)

  Power sensing: phase current and voltage limits with VSCP events and
  Modbus TCP register writes. See powersense.h.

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

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include <cJSON.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <lwip/netdb.h>
#include <lwip/sockets.h>
#include <nvs.h>

#include <vscp.h>
#include <vscp-class.h>
#include <vscp-type.h>

#include "main.h"
#include "powerdata.h"
#include "powersense.h"

#define TAG "psense"

#define PSENSE_HEAD        (VSCP_HEADER16_GUID_TYPE_STANDARD | 0x60) // Normal priority
#define PSENSE_TICK_MS     1000
#define PSENSE_TASK_STACK  4096
#define PSENSE_STALE_MS    60000 // Readings older than this are not used
#define PSENSE_NAME_MAX    32
#define PSENSE_MSG_MAX     96
#define MODBUS_TIMEOUT_MS  3000
#define TIME_VALID_S       1700000000LL
#define PHASE_MAX          3 // "max": highest of L1, L2, L3
#define PHASE_MIN          4 // "min": lowest of L1, L2, L3
#define MEASURE_CURRENT    0
#define MEASURE_VOLTAGE    1

extern node_persistent_config_t g_persistent;

// Three rules, one per phase, all disabled. 25 A limits, no Modbus server set.
static const char s_default_json[] =
  "{\"modbus\":{\"host\":\"\",\"port\":502,\"unit\":1,\"multiple\":false},"
  "\"rules\":["
  "{\"enable\":false,\"name\":\"L1\",\"phase\":\"L1\","
  "\"over\":{\"limit\":25,\"time\":10,\"event\":{\"enable\":true,\"class\":1,\"type\":2,\"data\":[1,0,0]},"
  "\"write\":{\"enable\":false,\"type\":\"holding\",\"register\":0,\"value\":1}},"
  "\"under\":{\"limit\":25,\"time\":30,\"event\":{\"enable\":true,\"class\":1,\"type\":13,\"data\":[1,0,0]},"
  "\"write\":{\"enable\":false,\"type\":\"holding\",\"register\":0,\"value\":0}}}"
  ","
  "{\"enable\":false,\"name\":\"L2\",\"phase\":\"L2\","
  "\"over\":{\"limit\":25,\"time\":10,\"event\":{\"enable\":true,\"class\":1,\"type\":2,\"data\":[2,0,0]},"
  "\"write\":{\"enable\":false,\"type\":\"holding\",\"register\":1,\"value\":1}},"
  "\"under\":{\"limit\":25,\"time\":30,\"event\":{\"enable\":true,\"class\":1,\"type\":13,\"data\":[2,0,0]},"
  "\"write\":{\"enable\":false,\"type\":\"holding\",\"register\":1,\"value\":0}}}"
  ","
  "{\"enable\":false,\"name\":\"L3\",\"phase\":\"L3\","
  "\"over\":{\"limit\":25,\"time\":10,\"event\":{\"enable\":true,\"class\":1,\"type\":2,\"data\":[3,0,0]},"
  "\"write\":{\"enable\":false,\"type\":\"holding\",\"register\":2,\"value\":1}},"
  "\"under\":{\"limit\":25,\"time\":30,\"event\":{\"enable\":true,\"class\":1,\"type\":13,\"data\":[3,0,0]},"
  "\"write\":{\"enable\":false,\"type\":\"holding\",\"register\":2,\"value\":0}}}"
  "]}";

///////////////////////////////////////////////////////////////////////////////
// Configuration
//

typedef struct {
  bool enable;
  uint16_t vclass;
  uint16_t vtype;
  uint8_t ndata;
  uint8_t data[PSENSE_MAX_DATA];
  uint16_t repeat_s; // Alarm event only: resend every repeat_s seconds while in alarm, 0 = once
} ps_event_t;

typedef struct {
  bool enable;
  uint8_t type; // psense_reg_type_t
  uint16_t reg;
  int32_t value; // Holding register: -32768 .. 65535, written as 16 bits. Coil: 0 or 1
} ps_write_t;

typedef struct {
  double limit;    // A or V
  uint32_t time_s; // Seconds the limit must be passed
  ps_event_t event;
  ps_write_t write;
} ps_edge_t;

// Modbus TCP server, common for all rules
typedef struct {
  char host[PSENSE_HOST_MAX]; // IPv4 address, "" = not set
  uint16_t port;
  uint8_t unit;
  bool multiple; // Use function 15/16 (write multiple) instead of 5/6
} ps_modbus_t;

typedef struct {
  bool enable;
  char name[PSENSE_NAME_MAX];
  int phase;        // 0..2 = L1..L3, PHASE_MAX = highest, PHASE_MIN = lowest
  int measure;      // MEASURE_CURRENT or MEASURE_VOLTAGE
  bool alarm_under; // false: "over" raises the alarm and "under" ends it. true: the other way round
  ps_edge_t over;   // Value above over.limit
  ps_edge_t under;  // Value at or below under.limit
} ps_rule_t;

typedef struct {
  ps_modbus_t modbus;
  int nrules;
  ps_rule_t rules[PSENSE_MAX_RULES];
} ps_config_t;

// Runtime state of a rule
typedef struct {
  bool alarm;        // State: true = alarm (OVER, or UNDER for alarm_under rules), false = NORMAL
  int64_t since_ms;  // When the pending condition was first seen, -1 = none
  bool have_value;
  double value;
  uint32_t over_count;
  uint32_t under_count;
  int64_t last_ms;   // Time of the last transition, -1 = none
  int64_t sent_ms;   // Time the alarm event was last sent (repeat timing)
  uint32_t repeats;  // Repeated alarm events sent in the current alarm period
  char modbus[PSENSE_MSG_MAX];
} ps_state_t;

static ps_config_t s_cfg;
static ps_state_t s_state[PSENSE_MAX_RULES];
static uint32_t s_gen              = 0; // Incremented when a new configuration is applied
static int64_t s_age_ms            = -1;
static SemaphoreHandle_t s_mutex   = NULL;

static const char *const s_phase_name[]   = { "L1", "L2", "L3", "max", "min" };
static const char *const s_measure_name[] = { "current", "voltage" };
static const char *const s_measure_unit[] = { "A", "V" };

// The edge that raises the alarm, and the one that ends it
static const ps_edge_t *
alarm_edge(const ps_rule_t *r)
{
  return r->alarm_under ? &r->under : &r->over;
}

static const ps_edge_t *
normal_edge(const ps_rule_t *r)
{
  return r->alarm_under ? &r->over : &r->under;
}

///////////////////////////////////////////////////////////////////////////////
// JSON helpers
//

static bool
get_num(const cJSON *obj,
        const char *key,
        double *out,
        double def,
        double min,
        double max,
        char *err,
        size_t n,
        const char *where)
{
  const cJSON *j = cJSON_GetObjectItemCaseSensitive(obj, key);
  if (NULL == j) {
    *out = def;
    return true;
  }
  if (!cJSON_IsNumber(j) || !isfinite(j->valuedouble) || (j->valuedouble < min) || (j->valuedouble > max)) {
    snprintf(err, n, "%s: \"%s\" must be a number %g..%g", where, key, min, max);
    return false;
  }
  *out = j->valuedouble;
  return true;
}

static bool
get_int(const cJSON *obj,
        const char *key,
        int32_t *out,
        int32_t def,
        int32_t min,
        int32_t max,
        char *err,
        size_t n,
        const char *where)
{
  double v;
  if (!get_num(obj, key, &v, def, min, max, err, n, where)) {
    return false;
  }
  if (v != floor(v)) {
    snprintf(err, n, "%s: \"%s\" must be a whole number", where, key);
    return false;
  }
  *out = (int32_t) v;
  return true;
}

static bool
get_bool(const cJSON *obj, const char *key, bool *out, bool def, char *err, size_t n, const char *where)
{
  const cJSON *j = cJSON_GetObjectItemCaseSensitive(obj, key);
  if (NULL == j) {
    *out = def;
    return true;
  }
  if (!cJSON_IsBool(j)) {
    snprintf(err, n, "%s: \"%s\" must be true or false", where, key);
    return false;
  }
  *out = cJSON_IsTrue(j);
  return true;
}

static bool
get_str(const cJSON *obj, const char *key, char *out, size_t size, const char *def, char *err, size_t n, const char *where)
{
  const cJSON *j = cJSON_GetObjectItemCaseSensitive(obj, key);
  if (NULL == j) {
    snprintf(out, size, "%s", def);
    return true;
  }
  if (!cJSON_IsString(j) || (strlen(j->valuestring) >= size)) {
    snprintf(err, n, "%s: \"%s\" must be a string of at most %u characters", where, key, (unsigned) (size - 1));
    return false;
  }
  strcpy(out, j->valuestring);
  return true;
}

// Object member that must be an object if present. *out is NULL if missing.
static bool
get_obj(const cJSON *obj, const char *key, const cJSON **out, char *err, size_t n, const char *where)
{
  *out = cJSON_GetObjectItemCaseSensitive(obj, key);
  if ((NULL != *out) && !cJSON_IsObject(*out)) {
    snprintf(err, n, "%s: \"%s\" must be an object", where, key);
    return false;
  }
  return true;
}

static bool
parse_event(const cJSON *j, ps_event_t *ev, char *err, size_t n, const char *where)
{
  int32_t v;
  memset(ev, 0, sizeof(*ev));
  if (NULL == j) {
    return true; // Disabled
  }
  if (!get_bool(j, "enable", &ev->enable, false, err, n, where)) {
    return false;
  }
  if (!get_int(j, "class", &v, VSCP_CLASS1_ALARM, 0, 0xffff, err, n, where)) {
    return false;
  }
  ev->vclass = (uint16_t) v;
  if (!get_int(j, "type", &v, 0, 0, 0xffff, err, n, where)) {
    return false;
  }
  ev->vtype = (uint16_t) v;
  if (!get_int(j, "repeat", &v, 0, 0, PSENSE_MAX_REPEAT_S, err, n, where)) {
    return false;
  }
  ev->repeat_s = (uint16_t) v;

  const cJSON *data = cJSON_GetObjectItemCaseSensitive(j, "data");
  if (NULL == data) {
    return true;
  }
  if (!cJSON_IsArray(data) || (cJSON_GetArraySize(data) > PSENSE_MAX_DATA)) {
    snprintf(err, n, "%s: \"data\" must be an array of at most %d bytes", where, PSENSE_MAX_DATA);
    return false;
  }
  const cJSON *b;
  cJSON_ArrayForEach(b, data)
  {
    if (!cJSON_IsNumber(b) || (b->valuedouble < 0) || (b->valuedouble > 255) || (b->valuedouble != floor(b->valuedouble))) {
      snprintf(err, n, "%s: \"data\" values must be 0..255", where);
      return false;
    }
    ev->data[ev->ndata++] = (uint8_t) b->valuedouble;
  }
  return true;
}

static bool
parse_edge(const cJSON *j, ps_edge_t *e, char *err, size_t n, const char *where)
{
  char sub[48];
  int32_t v;
  memset(e, 0, sizeof(*e));
  if (NULL == j) {
    snprintf(err, n, "%s is missing", where);
    return false;
  }
  if (!get_num(j, "limit", &e->limit, 0, 0, 10000, err, n, where)) {
    return false;
  }
  if (!get_int(j, "time", &v, 0, 0, PSENSE_MAX_TIME_S, err, n, where)) {
    return false;
  }
  e->time_s = (uint32_t) v;

  const cJSON *o;
  snprintf(sub, sizeof(sub), "%s.event", where);
  if (!get_obj(j, "event", &o, err, n, where) || !parse_event(o, &e->event, err, n, sub)) {
    return false;
  }

  snprintf(sub, sizeof(sub), "%s.write", where);
  if (!get_obj(j, "write", &o, err, n, where)) {
    return false;
  }
  if (NULL != o) {
    char type[12];
    if (!get_bool(o, "enable", &e->write.enable, false, err, n, sub) ||
        !get_str(o, "type", type, sizeof(type), "holding", err, n, sub) ||
        !get_int(o, "register", &v, 0, 0, 0xffff, err, n, sub)) {
      return false;
    }
    if (0 == strcasecmp(type, "holding")) {
      e->write.type = PSENSE_REG_HOLDING;
    }
    else if (0 == strcasecmp(type, "coil")) {
      e->write.type = PSENSE_REG_COIL;
    }
    else {
      snprintf(err, n, "%s: \"type\" must be \"holding\" or \"coil\"", sub);
      return false;
    }
    e->write.reg = (uint16_t) v;
    if (PSENSE_REG_COIL == e->write.type) {
      if (!get_int(o, "value", &e->write.value, 0, 0, 1, err, n, sub)) {
        return false;
      }
    }
    else if (!get_int(o, "value", &e->write.value, 0, -32768, 0xffff, err, n, sub)) {
      return false;
    }
  }
  return true;
}

static bool
parse_rule(const cJSON *j, ps_rule_t *r, char *err, size_t n, int index)
{
  char where[32], sub[48];
  char phase[8], measure[12], alarm[8];

  snprintf(where, sizeof(where), "rules[%d]", index);
  memset(r, 0, sizeof(*r));
  if (!cJSON_IsObject(j)) {
    snprintf(err, n, "%s must be an object", where);
    return false;
  }

  if (!get_bool(j, "enable", &r->enable, true, err, n, where) ||
      !get_str(j, "name", r->name, sizeof(r->name), "", err, n, where) ||
      !get_str(j, "phase", phase, sizeof(phase), "L1", err, n, where) ||
      !get_str(j, "measure", measure, sizeof(measure), "current", err, n, where) ||
      !get_str(j, "alarm", alarm, sizeof(alarm), "over", err, n, where)) {
    return false;
  }
  r->phase = -1;
  for (int i = 0; i <= PHASE_MIN; i++) {
    if (0 == strcasecmp(phase, s_phase_name[i])) {
      r->phase = i;
    }
  }
  if (r->phase < 0) {
    snprintf(err, n, "%s: \"phase\" must be L1, L2, L3, max or min", where);
    return false;
  }
  if (0 == strcasecmp(measure, "current")) {
    r->measure = MEASURE_CURRENT;
  }
  else if (0 == strcasecmp(measure, "voltage")) {
    r->measure = MEASURE_VOLTAGE;
  }
  else {
    snprintf(err, n, "%s: \"measure\" must be \"current\" or \"voltage\"", where);
    return false;
  }
  if (0 == strcasecmp(alarm, "under")) {
    r->alarm_under = true;
  }
  else if (0 != strcasecmp(alarm, "over")) {
    snprintf(err, n, "%s: \"alarm\" must be \"over\" or \"under\"", where);
    return false;
  }

  snprintf(sub, sizeof(sub), "%s.over", where);
  if (!parse_edge(cJSON_GetObjectItemCaseSensitive(j, "over"), &r->over, err, n, sub)) {
    return false;
  }
  snprintf(sub, sizeof(sub), "%s.under", where);
  if (!parse_edge(cJSON_GetObjectItemCaseSensitive(j, "under"), &r->under, err, n, sub)) {
    return false;
  }

  if (r->under.limit > r->over.limit) {
    snprintf(err,
             n,
             "%s: the under limit (%g %s) must not be above the over limit (%g %s)",
             where,
             r->under.limit,
             s_measure_unit[r->measure],
             r->over.limit,
             s_measure_unit[r->measure]);
    return false;
  }
  return true;
}

static bool
parse_modbus(const cJSON *mb, ps_modbus_t *m, char *err, size_t n)
{
  const char *where = "modbus";
  int32_t v;
  memset(m, 0, sizeof(*m));
  m->port = 502;
  m->unit = 1;
  if (NULL == mb) {
    return true;
  }
  if (!get_str(mb, "host", m->host, sizeof(m->host), "", err, n, where)) {
    return false;
  }
  struct in_addr addr;
  if (('\0' != m->host[0]) && (1 != inet_pton(AF_INET, m->host, &addr))) {
    snprintf(err, n, "modbus: \"host\" must be an IPv4 address such as 192.168.1.20");
    return false;
  }
  if (!get_int(mb, "port", &v, 502, 1, 65535, err, n, where)) {
    return false;
  }
  m->port = (uint16_t) v;
  if (!get_int(mb, "unit", &v, 1, 0, 255, err, n, where)) {
    return false;
  }
  m->unit = (uint8_t) v;
  return get_bool(mb, "multiple", &m->multiple, false, err, n, where);
}

static bool
parse_config(const char *json, ps_config_t *cfg, char *err, size_t n)
{
  memset(cfg, 0, sizeof(*cfg));
  cJSON *root = cJSON_Parse(json);
  if (NULL == root) {
    snprintf(err, n, "Not valid JSON");
    return false;
  }

  bool ok            = true;
  const cJSON *mb    = cJSON_GetObjectItemCaseSensitive(root, "modbus");
  const cJSON *rules = cJSON_GetObjectItemCaseSensitive(root, "rules");
  if ((NULL != mb) && !cJSON_IsObject(mb)) {
    snprintf(err, n, "\"modbus\" must be an object");
    ok = false;
  }
  else if (!parse_modbus(mb, &cfg->modbus, err, n)) {
    ok = false;
  }
  else if ((NULL != rules) && !cJSON_IsArray(rules)) {
    snprintf(err, n, "\"rules\" must be an array");
    ok = false;
  }
  else if (cJSON_GetArraySize(rules) > PSENSE_MAX_RULES) {
    snprintf(err, n, "At most %d rules", PSENSE_MAX_RULES);
    ok = false;
  }
  else {
    const cJSON *r;
    cJSON_ArrayForEach(r, rules)
    {
      if (!parse_rule(r, &cfg->rules[cfg->nrules], err, n, cfg->nrules)) {
        ok = false;
        break;
      }
      cfg->nrules++;
    }
  }

  for (int i = 0; ok && (i < cfg->nrules); i++) {
    const ps_rule_t *r = &cfg->rules[i];
    if ((r->over.write.enable || r->under.write.enable) && ('\0' == cfg->modbus.host[0])) {
      snprintf(err, n, "rules[%d]: a Modbus write is enabled but no Modbus server IP address is set", i);
      ok = false;
    }
  }

  cJSON_Delete(root);
  return ok;
}

///////////////////////////////////////////////////////////////////////////////
// Storage
//

static char *
load_stored(void)
{
  nvs_handle_t h;
  if (ESP_OK != nvs_open(PSENSE_NVS_NAMESPACE, NVS_READONLY, &h)) {
    return NULL;
  }
  size_t len = 0;
  char *json = NULL;
  if ((ESP_OK == nvs_get_blob(h, PSENSE_NVS_KEY, NULL, &len)) && (len > 0) && (len <= PSENSE_CONFIG_MAX)) {
    json = (char *) malloc(len + 1);
    if ((NULL != json) && (ESP_OK != nvs_get_blob(h, PSENSE_NVS_KEY, json, &len))) {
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

// Put a parsed configuration in use. A rule keeps its state (alarm/NORMAL and
// counters) if the rule at the same position watches the same phase and
// quantity, with the alarm on the same side.
static void
apply_config(const ps_config_t *cfg)
{
  xSemaphoreTake(s_mutex, portMAX_DELAY);
  for (int i = 0; i < PSENSE_MAX_RULES; i++) {
    bool keep = (i < cfg->nrules) && (i < s_cfg.nrules) && (cfg->rules[i].phase == s_cfg.rules[i].phase) &&
                (cfg->rules[i].measure == s_cfg.rules[i].measure) &&
                (cfg->rules[i].alarm_under == s_cfg.rules[i].alarm_under);
    if (!keep) {
      memset(&s_state[i], 0, sizeof(s_state[i]));
      s_state[i].last_ms = -1;
    }
    s_state[i].since_ms = -1; // Limits or times may have changed, start timing over
    if ((i < cfg->nrules) && !cfg->rules[i].enable) {
      s_state[i].alarm = false;
    }
  }
  memcpy(&s_cfg, cfg, sizeof(s_cfg));
  s_gen++;
  xSemaphoreGive(s_mutex);
}

///////////////////////////////////////////////////////////////////////////////
// Modbus TCP
//

static bool
recv_all(int sock, uint8_t *buf, size_t len)
{
  size_t got = 0;
  while (got < len) {
    int r = recv(sock, buf + got, len - got, 0);
    if (r <= 0) {
      return false;
    }
    got += (size_t) r;
  }
  return true;
}

static int
tcp_connect(const char *host, int port, char *err, size_t err_size)
{
  struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
  struct addrinfo *res  = NULL;
  char portstr[8];
  snprintf(portstr, sizeof(portstr), "%d", port);

  if ((0 != getaddrinfo(host, portstr, &hints, &res)) || (NULL == res)) {
    snprintf(err, err_size, "Cannot resolve %s", host);
    return -1;
  }

  int sock = socket(res->ai_family, res->ai_socktype, 0);
  if (sock < 0) {
    freeaddrinfo(res);
    snprintf(err, err_size, "No socket (errno %d)", errno);
    return -1;
  }

  // Connect with a timeout
  int flags = fcntl(sock, F_GETFL, 0);
  fcntl(sock, F_SETFL, flags | O_NONBLOCK);
  int rv = connect(sock, res->ai_addr, res->ai_addrlen);
  freeaddrinfo(res);
  if ((rv < 0) && (EINPROGRESS != errno)) {
    snprintf(err, err_size, "Connect failed (errno %d)", errno);
    close(sock);
    return -1;
  }
  if (rv < 0) {
    fd_set wfds;
    FD_ZERO(&wfds);
    FD_SET(sock, &wfds);
    struct timeval tv = { .tv_sec = MODBUS_TIMEOUT_MS / 1000, .tv_usec = (MODBUS_TIMEOUT_MS % 1000) * 1000 };
    int soerr         = 0;
    socklen_t len     = sizeof(soerr);
    if ((select(sock + 1, NULL, &wfds, NULL, &tv) <= 0) ||
        (0 != getsockopt(sock, SOL_SOCKET, SO_ERROR, &soerr, &len)) || (0 != soerr)) {
      snprintf(err, err_size, "Cannot connect to %s:%d", host, port);
      close(sock);
      return -1;
    }
  }
  fcntl(sock, F_SETFL, flags);

  struct timeval tv = { .tv_sec = MODBUS_TIMEOUT_MS / 1000, .tv_usec = (MODBUS_TIMEOUT_MS % 1000) * 1000 };
  setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  return sock;
}

esp_err_t
psense_modbus_write(const char *host,
                    int port,
                    int unit,
                    psense_reg_type_t type,
                    bool multiple,
                    int reg,
                    int value,
                    char *err,
                    size_t err_size)
{
  static uint16_t s_tid = 0;
  err[0]                = '\0';

  if ((NULL == host) || ('\0' == host[0])) {
    snprintf(err, err_size, "No host");
    return ESP_ERR_INVALID_ARG;
  }
  bool coil = (PSENSE_REG_COIL == type);
  if (((PSENSE_REG_HOLDING != type) && !coil) || (reg < 0) || (reg > 0xffff) || (unit < 0) || (unit > 255) ||
      (port < 1) || (port > 65535)) {
    snprintf(err, err_size, "Invalid parameters");
    return ESP_ERR_INVALID_ARG;
  }
  if (coil ? ((value < 0) || (value > 1)) : ((value < -32768) || (value > 0xffff))) {
    snprintf(err, err_size, coil ? "A coil value must be 0 or 1" : "Value must be -32768..65535");
    return ESP_ERR_INVALID_ARG;
  }

  // 5 write single coil, 6 write single register, 15 write multiple coils, 16 write multiple registers
  int fc       = coil ? (multiple ? 15 : 5) : (multiple ? 16 : 6);
  uint16_t tid = ++s_tid;
  uint16_t val = (uint16_t) (value & 0xffff);
  uint8_t req[16];
  size_t len = 0;

  // MBAP header (length is filled in below)
  req[len++] = tid >> 8;
  req[len++] = tid & 0xff;
  req[len++] = 0; // Protocol id
  req[len++] = 0;
  req[len++] = 0; // Length
  req[len++] = 0;
  req[len++] = (uint8_t) unit;
  // PDU
  req[len++] = (uint8_t) fc;
  req[len++] = reg >> 8;
  req[len++] = reg & 0xff;
  switch (fc) {
    case 5: // ON = 0xFF00, OFF = 0x0000
      req[len++] = val ? 0xff : 0x00;
      req[len++] = 0x00;
      break;
    case 15:
      req[len++] = 0; // Quantity = 1
      req[len++] = 1;
      req[len++] = 1; // Byte count
      req[len++] = val ? 0x01 : 0x00;
      break;
    case 16:
      req[len++] = 0; // Quantity = 1
      req[len++] = 1;
      req[len++] = 2; // Byte count
      // fall through
    default:
      req[len++] = val >> 8;
      req[len++] = val & 0xff;
      break;
  }
  req[4]     = (uint8_t) ((len - 6) >> 8);
  req[5]     = (uint8_t) ((len - 6) & 0xff);

  int sock = tcp_connect(host, port, err, err_size);
  if (sock < 0) {
    return ESP_FAIL;
  }

  esp_err_t rv = ESP_FAIL;
  uint8_t hdr[7], pdu[8];
  if (send(sock, req, len, 0) != (int) len) {
    snprintf(err, err_size, "Send failed");
  }
  else if (!recv_all(sock, hdr, sizeof(hdr))) {
    snprintf(err, err_size, "No response from %s", host);
  }
  else {
    uint16_t rlen = ((uint16_t) hdr[4] << 8) | hdr[5];
    if ((((uint16_t) hdr[0] << 8 | hdr[1]) != tid) || (rlen < 2) || (rlen - 1 > sizeof(pdu))) {
      snprintf(err, err_size, "Malformed response");
    }
    else if (!recv_all(sock, pdu, rlen - 1)) {
      snprintf(err, err_size, "Short response");
    }
    else if (pdu[0] == (fc | 0x80)) {
      static const char *const ex[] = { "", "illegal function", "illegal data address", "illegal data value",
                                        "server device failure" };
      snprintf(err, err_size, "Exception %d%s%s", pdu[1], (pdu[1] < 5) ? ": " : "", (pdu[1] < 5) ? ex[pdu[1]] : "");
    }
    else if (pdu[0] != fc) {
      snprintf(err, err_size, "Unexpected function code %d in response", pdu[0]);
    }
    else {
      rv = ESP_OK;
    }
  }

  shutdown(sock, SHUT_RDWR);
  close(sock);
  return rv;
}

///////////////////////////////////////////////////////////////////////////////
// Actions
//

typedef struct {
  int rule;
  uint32_t gen;
  bool over;   // The over edge (true) or the under edge (false)
  bool repeat; // Only resend the alarm event (no transition)
  char name[PSENSE_NAME_MAX];
  const char *unit;
  double value;
  ps_modbus_t modbus;
  ps_edge_t edge;
} ps_action_t;

static void
send_event(const ps_event_t *e)
{
  vscp_event_t ev;
  memset(&ev, 0, sizeof(ev));
  ev.head       = PSENSE_HEAD;
  ev.vscp_class = e->vclass;
  ev.vscp_type  = e->vtype;
  ev.timestamp  = (uint32_t) esp_timer_get_time();
  memcpy(ev.GUID, g_persistent.guid, 16);

  time_t now = time(NULL);
  if (now >= TIME_VALID_S) {
    struct tm tm;
    gmtime_r(&now, &tm); // VSCP time is UTC
    ev.year   = (uint16_t) (tm.tm_year + 1900);
    ev.month  = (uint8_t) (tm.tm_mon + 1);
    ev.day    = (uint8_t) tm.tm_mday;
    ev.hour   = (uint8_t) tm.tm_hour;
    ev.minute = (uint8_t) tm.tm_min;
    ev.second = (uint8_t) tm.tm_sec;
  }

  uint8_t data[PSENSE_MAX_DATA];
  memcpy(data, e->data, e->ndata);
  ev.sizeData = e->ndata;
  ev.pdata    = (e->ndata > 0) ? data : NULL;
  dispatch_event_to_transports(&ev);
}

static void
run_action(const ps_action_t *a)
{
  const char *what = a->over ? "over" : "under";

  if (a->repeat) {
    ESP_LOGD(TAG, "Rule %d (%s): repeat %s event (%.2f %s)", a->rule, a->name, what, a->value, a->unit);
    send_event(&a->edge.event);
    return;
  }

  ESP_LOGI(TAG,
           "Rule %d (%s): %s %.2f %s for %lu s (%.2f %s)",
           a->rule,
           a->name,
           what,
           a->edge.limit,
           a->unit,
           (unsigned long) a->edge.time_s,
           a->value,
           a->unit);

  if (a->edge.event.enable) {
    send_event(&a->edge.event);
  }

  if (a->edge.write.enable) {
    char err[64];
    char msg[PSENSE_MSG_MAX];
    const ps_write_t *w = &a->edge.write;
    esp_err_t rv = psense_modbus_write(a->modbus.host, a->modbus.port, a->modbus.unit, (psense_reg_type_t) w->type,
                                       a->modbus.multiple, w->reg, (int) w->value, err, sizeof(err));
    if (ESP_OK == rv) {
      snprintf(msg, sizeof(msg), "%s: wrote %ld to %s %u", what, (long) w->value,
               (PSENSE_REG_COIL == w->type) ? "coil" : "holding register", w->reg);
    }
    else {
      snprintf(msg, sizeof(msg), "%s: %s", what, err);
      ESP_LOGW(TAG, "Rule %d (%s): Modbus write failed: %s", a->rule, a->name, err);
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (a->gen == s_gen) {
      strcpy(s_state[a->rule].modbus, msg);
    }
    xSemaphoreGive(s_mutex);
  }
}

///////////////////////////////////////////////////////////////////////////////
// Sensing task
//

// Current or voltage for a phase, or the highest or lowest of the three
// phases. false if no valid reading.
static bool
phase_value(int measure, int phase, double *value, int64_t *age_ms)
{
  static const power_channel_t ch[2][3] = {
    { POWER_CH_CURRENT_L1, POWER_CH_CURRENT_L2, POWER_CH_CURRENT_L3 },
    { POWER_CH_VOLTAGE_L1, POWER_CH_VOLTAGE_L2, POWER_CH_VOLTAGE_L3 },
  };
  if (phase < PHASE_MAX) {
    return power_data_get(ch[measure][phase], value, age_ms);
  }
  bool any = false;
  for (int i = 0; i < 3; i++) {
    double v;
    if (power_data_get(ch[measure][i], &v, age_ms) &&
        (!any || ((PHASE_MAX == phase) ? (v > *value) : (v < *value)))) {
      *value = v;
      any    = true;
    }
  }
  return any;
}

// Time a rule's reading against its limits. Returns true when the rule
// changes state (state and counters are updated). Call with the lock held.
//
// The over edge is passed when the value is above over.limit, the under edge
// when it is at or below under.limit, so an under limit of 0 catches a
// reading of exactly zero (a blown fuse).
static bool
evaluate(const ps_rule_t *r, ps_state_t *s, int64_t now_ms)
{
  if (!r->enable || !s->have_value) {
    s->since_ms = -1; // No timing without a reading
    return false;
  }

  const ps_edge_t *e = s->alarm ? normal_edge(r) : alarm_edge(r);
  bool cond          = (e == &r->over) ? (s->value > e->limit) : (s->value <= e->limit);
  if (!cond) {
    s->since_ms = -1;
    return false;
  }
  if (s->since_ms < 0) {
    s->since_ms = now_ms;
  }
  if ((now_ms - s->since_ms) < (int64_t) e->time_s * 1000) {
    return false;
  }

  s->alarm    = !s->alarm;
  s->since_ms = -1;
  s->last_ms  = now_ms;
  if (e == &r->over) {
    s->over_count++;
  }
  else {
    s->under_count++;
  }
  if (s->alarm) {
    s->sent_ms = now_ms; // The transition sends the first alarm event
    s->repeats = 0;
  }
  return true;
}

static void
psense_task(void *pvParameters)
{
  static ps_action_t actions[PSENSE_MAX_RULES]; // Static: keeps the task stack small
  TickType_t wake = xTaskGetTickCount();

  for (;;) {
    xTaskDelayUntil(&wake, pdMS_TO_TICKS(PSENSE_TICK_MS)); // Steady 1 s for repeated events

    int nactions   = 0;
    int64_t now_ms = esp_timer_get_time() / 1000;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_age_ms = -1;
    for (int i = 0; i < s_cfg.nrules; i++) {
      const ps_rule_t *r = &s_cfg.rules[i];
      ps_state_t *s      = &s_state[i];
      int64_t age        = -1;
      double v           = 0;

      s->have_value = phase_value(r->measure, r->phase, &v, &age) && (age >= 0) && (age < PSENSE_STALE_MS);
      s->value      = v;
      if (age >= 0) {
        s_age_ms = age;
      }

      bool transition    = evaluate(r, s, now_ms);
      const ps_edge_t *ae = alarm_edge(r);

      // While in alarm, resend the alarm event every repeat_s seconds. This
      // goes on without a valid reading too: the alarm is active until the
      // rule is back to NORMAL.
      bool repeat = !transition && r->enable && s->alarm && ae->event.enable && (ae->event.repeat_s > 0) &&
                    ((now_ms - s->sent_ms) >= ((int64_t) ae->event.repeat_s * 1000 - PSENSE_TICK_MS / 2));
      if (!transition && !repeat) {
        continue;
      }
      if (repeat) {
        s->sent_ms = now_ms;
        s->repeats++;
      }

      ps_action_t *a = &actions[nactions++];
      a->rule        = i;
      a->gen         = s_gen;
      a->edge        = s->alarm ? *ae : *normal_edge(r); // State after the transition
      a->over        = (s->alarm != r->alarm_under);    // Alarm of an over rule, or end of an under rule
      a->repeat      = repeat;
      a->value       = v;
      a->unit        = s_measure_unit[r->measure];
      a->modbus      = s_cfg.modbus;
      strcpy(a->name, r->name);
    }
    xSemaphoreGive(s_mutex);

    // Events and (blocking) Modbus writes outside the lock
    for (int i = 0; i < nactions; i++) {
      run_action(&actions[i]);
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// Public API
//

char *
psense_get_config(void)
{
  char *json = load_stored();
  return (NULL != json) ? json : strdup(s_default_json);
}

esp_err_t
psense_set_config(const char *json, char *err, size_t err_size)
{
  err[0] = '\0';
  if (strlen(json) > PSENSE_CONFIG_MAX) {
    snprintf(err, err_size, "Configuration is larger than %d bytes", PSENSE_CONFIG_MAX);
    return ESP_ERR_INVALID_ARG;
  }
  if (NULL == s_mutex) {
    snprintf(err, err_size, "Power sensing is not running");
    return ESP_ERR_INVALID_STATE;
  }

  ps_config_t *cfg = (ps_config_t *) malloc(sizeof(ps_config_t));
  if (NULL == cfg) {
    snprintf(err, err_size, "Out of memory");
    return ESP_ERR_NO_MEM;
  }
  if (!parse_config(json, cfg, err, err_size)) {
    free(cfg);
    return ESP_ERR_INVALID_ARG;
  }

  nvs_handle_t h;
  esp_err_t rv = nvs_open(PSENSE_NVS_NAMESPACE, NVS_READWRITE, &h);
  if (ESP_OK == rv) {
    rv = nvs_set_blob(h, PSENSE_NVS_KEY, json, strlen(json));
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

  apply_config(cfg);
  free(cfg);
  ESP_LOGI(TAG, "New configuration saved and applied");
  return ESP_OK;
}

char *
psense_status_json(void)
{
  cJSON *root = cJSON_CreateObject();
  if ((NULL == root) || (NULL == s_mutex)) {
    cJSON_Delete(root);
    return NULL;
  }
  cJSON *rules = cJSON_AddArrayToObject(root, "rules");

  int64_t now_ms = esp_timer_get_time() / 1000;
  xSemaphoreTake(s_mutex, portMAX_DELAY);
  cJSON_AddNumberToObject(root, "age", (double) s_age_ms);
  for (int i = 0; i < s_cfg.nrules; i++) {
    const ps_rule_t *r  = &s_cfg.rules[i];
    const ps_state_t *s = &s_state[i];
    cJSON *o            = cJSON_CreateObject();
    if (NULL == o) {
      break;
    }
    cJSON_AddItemToArray(rules, o);
    cJSON_AddStringToObject(o, "name", r->name);
    cJSON_AddBoolToObject(o, "enable", r->enable);
    cJSON_AddStringToObject(o, "phase", s_phase_name[r->phase]);
    cJSON_AddStringToObject(o, "measure", s_measure_name[r->measure]);
    cJSON_AddStringToObject(o, "unit", s_measure_unit[r->measure]);
    cJSON_AddStringToObject(o, "alarm", r->alarm_under ? "under" : "over");
    if (s->have_value) {
      cJSON_AddNumberToObject(o, "value", round(s->value * 1000.0) / 1000.0);
    }
    else {
      cJSON_AddNullToObject(o, "value");
    }
    const ps_edge_t *pe = s->alarm ? normal_edge(r) : alarm_edge(r); // The edge being timed
    cJSON_AddStringToObject(o, "state", s->alarm ? (r->alarm_under ? "under" : "over") : "normal");
    if (r->enable && (s->since_ms >= 0)) {
      cJSON_AddStringToObject(o, "pending", (pe == &r->over) ? "over" : "under");
      cJSON_AddNumberToObject(o, "pending-s", (double) ((now_ms - s->since_ms) / 1000));
      cJSON_AddNumberToObject(o, "need-s", pe->time_s);
    }
    else {
      cJSON_AddNullToObject(o, "pending");
    }
    cJSON_AddNumberToObject(o, "over-count", s->over_count);
    cJSON_AddNumberToObject(o, "under-count", s->under_count);
    cJSON_AddNumberToObject(o, "repeats", s->alarm ? s->repeats : 0);
    cJSON_AddNumberToObject(o, "last-ago", (s->last_ms < 0) ? -1 : (double) ((now_ms - s->last_ms) / 1000));
    cJSON_AddStringToObject(o, "modbus", s->modbus);
  }
  xSemaphoreGive(s_mutex);

  char *json = cJSON_PrintUnformatted(root);
  cJSON_Delete(root);
  return json;
}

esp_err_t
psense_start(void)
{
  if (NULL != s_mutex) {
    return ESP_OK; // Already running
  }
  s_mutex = xSemaphoreCreateMutex();
  if (NULL == s_mutex) {
    return ESP_ERR_NO_MEM;
  }

  power_data_init();

  ps_config_t *cfg = (ps_config_t *) calloc(1, sizeof(ps_config_t));
  if (NULL == cfg) {
    return ESP_ERR_NO_MEM;
  }

  char err[128] = "";
  char *json    = load_stored();
  bool stored   = (NULL != json) && parse_config(json, cfg, err, sizeof(err));
  if (!stored) {
    if (NULL != json) {
      ESP_LOGE(TAG, "Stored configuration not valid (%s), using default", err);
    }
    if (!parse_config(s_default_json, cfg, err, sizeof(err))) {
      ESP_LOGE(TAG, "Default configuration not valid: %s", err);
    }
  }
  free(json);

  apply_config(cfg);
  int enabled = 0;
  for (int i = 0; i < cfg->nrules; i++) {
    enabled += cfg->rules[i].enable ? 1 : 0;
  }
  ESP_LOGI(TAG, "%d rules, %d enabled (%s configuration)", cfg->nrules, enabled, stored ? "stored" : "default");
  free(cfg);

  if (pdPASS != xTaskCreate(psense_task, "psense", PSENSE_TASK_STACK, NULL, 4, NULL)) {
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}
