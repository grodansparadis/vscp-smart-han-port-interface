/*
  File: linkclient.c

  VSCP Smart meter i/f (VSCP-SMP1)

  VSCP tcp/ip link protocol client. See linkclient.h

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
#include <stdbool.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <time.h>

#include <cJSON.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <lwip/netdb.h>
#include <lwip/sockets.h>

#include <vscp.h>
#include <vscp-firmware-helper.h>

#include "main.h"
#include "linkclient.h"

#define TAG "linkcli"

#define LC_LINE_MAX    (512 * 4 + 160) // Longest event line (512 data bytes)
#define TASK_STACK  4096

extern node_persistent_config_t g_persistent;
extern transport_t tr_linkclient;

static volatile bool s_restart = false;
static SemaphoreHandle_t s_mutex = NULL;

static struct {
  bool connected;
  char server[80];
  uint32_t sent;
  uint32_t received;
  uint32_t errors;
  uint32_t connects;
  char last_error[96];
} s_stat;

// Socket state (task only)
static int s_sock = -1;
static char s_rbuf[LC_LINE_MAX]; // Received bytes not yet returned as lines
static size_t s_rlen = 0;
static char s_line[LC_LINE_MAX];  // Last line read
static char s_out[LC_LINE_MAX];   // Line being sent

///////////////////////////////////////////////////////////////////////////////
// Status helpers
//

static void
set_error(const char *fmt, ...)
{
  char msg[96];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(msg, sizeof(msg), fmt, ap);
  va_end(ap);
  ESP_LOGW(TAG, "%s", msg);

  if (pdTRUE == xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100))) {
    s_stat.errors++;
    strncpy(s_stat.last_error, msg, sizeof(s_stat.last_error) - 1);
    xSemaphoreGive(s_mutex);
  }
}

static void
set_connected(bool connected, const char *server)
{
  if (pdTRUE == xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100))) {
    s_stat.connected = connected;
    if (NULL != server) {
      strncpy(s_stat.server, server, sizeof(s_stat.server) - 1);
    }
    if (connected) {
      s_stat.connects++;
      s_stat.last_error[0] = '\0';
    }
    xSemaphoreGive(s_mutex);
  }
}

static void
count(uint32_t *counter)
{
  if (pdTRUE == xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100))) {
    (*counter)++;
    xSemaphoreGive(s_mutex);
  }
}

///////////////////////////////////////////////////////////////////////////////
// linkclient_format_event
//

int
linkclient_format_event(char *buf, size_t size, const vscp_event_t *pev)
{
  char guid[48];
  char date[32] = "";
  uint16_t head;
  uint32_t timestamp;
  int n;

  if ((NULL == buf) || (NULL == pev)) {
    return -1;
  }

  // The link protocol line has a date and a 32-bit microsecond time stamp.
  // Events with a nanosecond Unix time stamp are converted to that form.
  head = pev->head & (uint16_t) ~VSCP_HEADER16_FRAME_VERSION_MASK;
  if ((pev->head & VSCP_HEADER16_FRAME_VERSION_MASK) == VSCP_HEADER16_FRAME_VERSION_UNIX_NS) {
    time_t secs = (time_t) (pev->timestamp_ns / 1000000000ULL);
    struct tm tm;
    if (secs && (NULL != gmtime_r(&secs, &tm))) {
      strftime(date, sizeof(date), "%Y-%m-%dT%H:%M:%S", &tm);
    }
    timestamp = (uint32_t) (pev->timestamp_ns / 1000ULL);
  }
  else {
    if (pev->year && pev->month && pev->day) {
      snprintf(date,
               sizeof(date),
               "%04u-%02u-%02uT%02u:%02u:%02u",
               pev->year,
               pev->month,
               pev->day,
               pev->hour,
               pev->minute,
               pev->second);
    }
    timestamp = pev->timestamp;
  }
  vscp_fwhlp_writeGuidToString(guid, pev->GUID);

  // Without a date the time stamp field is left empty: newer servers read a
  // time stamp without a date as nanoseconds since 1970.
  char tsbuf[12] = "";
  if ('\0' != date[0]) {
    snprintf(tsbuf, sizeof(tsbuf), "%lu", (unsigned long) timestamp);
  }

  n = snprintf(buf,
               size,
               "%u,%u,%u,%lu,%s,%s,%s",
               (unsigned) head,
               (unsigned) pev->vscp_class,
               (unsigned) pev->vscp_type,
               (unsigned long) pev->obid,
               date,
               tsbuf,
               guid);
  if ((n < 0) || ((size_t) n >= size)) {
    return -1;
  }

  size_t pos = (size_t) n;
  for (uint16_t i = 0; (NULL != pev->pdata) && (i < pev->sizeData); i++) {
    n = snprintf(buf + pos, size - pos, ",%u", (unsigned) pev->pdata[i]);
    if ((n < 0) || ((size_t) n >= size - pos)) {
      return -1;
    }
    pos += (size_t) n;
  }

  return (int) pos;
}

///////////////////////////////////////////////////////////////////////////////
// linkclient_parse_event
//

// Next comma separated field. Returns NULL when there are no more.
static char *
next_field(char **pp)
{
  char *start = *pp;
  if (NULL == start) {
    return NULL;
  }
  char *comma = strchr(start, ',');
  if (NULL != comma) {
    *comma = '\0';
    *pp    = comma + 1;
  }
  else {
    *pp = NULL;
  }
  while (' ' == *start) {
    start++;
  }
  return start;
}

static bool
parse_uint(const char *s, int base, unsigned long long max, unsigned long long *out)
{
  char *end;
  if ('\0' == *s) {
    return false;
  }
  errno                  = 0;
  unsigned long long val = strtoull(s, &end, base);
  while (' ' == *end) {
    end++;
  }
  if (errno || ('\0' != *end) || (val > max) || ('-' == *s)) {
    return false;
  }
  *out = val;
  return true;
}

int
linkclient_parse_event(vscp_event_t *pev, const char *line)
{
  static char work[LC_LINE_MAX]; // Only used by the client task (and tests)
  static uint8_t data[512];
  unsigned long long v;
  char *p = work;
  char *f;

  if ((NULL == pev) || (NULL == line) || (strlen(line) >= sizeof(work))) {
    return -1;
  }
  strcpy(work, line);
  memset(pev, 0, sizeof(*pev));

  // head, class, type, obid (numbers may be decimal or 0x hex)
  if ((NULL == (f = next_field(&p))) || !parse_uint(f, 0, 0xffff, &v)) {
    return -1;
  }
  pev->head = (uint16_t) v & (uint16_t) ~VSCP_HEADER16_FRAME_VERSION_MASK;
  if ((NULL == (f = next_field(&p))) || !parse_uint(f, 0, 0xffff, &v)) {
    return -1;
  }
  pev->vscp_class = (uint16_t) v;
  if ((NULL == (f = next_field(&p))) || !parse_uint(f, 0, 0xffff, &v)) {
    return -1;
  }
  pev->vscp_type = (uint16_t) v;
  if (NULL == (f = next_field(&p))) {
    return -1;
  }
  pev->obid = ('\0' == *f) ? 0 : (parse_uint(f, 0, 0xffffffffULL, &v) ? (uint32_t) v : 0);

  // Date YYYY-MM-DDTHH:MM:SS, optional, with or without a trailing Z.
  // Read as decimal (08 and 09 are not octal).
  if (NULL == (f = next_field(&p))) {
    return -1;
  }
  bool has_date = false;
  if ('\0' != *f) {
    unsigned y, mo, d, h, mi, sec;
    if (6 != sscanf(f, "%4u-%2u-%2uT%2u:%2u:%2u", &y, &mo, &d, &h, &mi, &sec) || (mo < 1) || (mo > 12) || (d < 1) ||
        (d > 31) || (h > 23) || (mi > 59) || (sec > 60)) {
      return -1;
    }
    pev->year   = (uint16_t) y;
    pev->month  = (uint8_t) mo;
    pev->day    = (uint8_t) d;
    pev->hour   = (uint8_t) h;
    pev->minute = (uint8_t) mi;
    pev->second = (uint8_t) sec;
    has_date    = true;
  }

  // Time stamp: microseconds. Without a date a large value is a nanosecond
  // Unix time (newer servers); that gives both date and time stamp.
  if (NULL == (f = next_field(&p))) {
    return -1;
  }
  if ('\0' != *f) {
    if (!parse_uint(f, 10, ~0ULL, &v)) {
      return -1;
    }
    if (!has_date && (v > 0xffffffffULL)) {
      time_t secs = (time_t) (v / 1000000000ULL);
      struct tm tm;
      if (NULL != gmtime_r(&secs, &tm)) {
        pev->year   = (uint16_t) (tm.tm_year + 1900);
        pev->month  = (uint8_t) (tm.tm_mon + 1);
        pev->day    = (uint8_t) tm.tm_mday;
        pev->hour   = (uint8_t) tm.tm_hour;
        pev->minute = (uint8_t) tm.tm_min;
        pev->second = (uint8_t) tm.tm_sec;
      }
      pev->timestamp = (uint32_t) (v / 1000ULL);
    }
    else {
      pev->timestamp = (uint32_t) v;
    }
  }

  // GUID, empty means all zero
  if (NULL == (f = next_field(&p))) {
    return -1;
  }
  if (('\0' != *f) && ('-' != *f)) {
    for (int i = 0; i < 16; i++) {
      char *end;
      unsigned long b = strtoul(f, &end, 16);
      if ((end == f) || (b > 0xff) || ((i < 15) && (':' != *end)) || ((15 == i) && ('\0' != *end) && (' ' != *end))) {
        return -1;
      }
      pev->GUID[i] = (uint8_t) b;
      f            = end + 1;
    }
  }

  // Data bytes. An empty trailing field (a trailing comma) is ignored.
  uint16_t n = 0;
  while (NULL != (f = next_field(&p))) {
    if (('\0' == *f) && (NULL == p)) {
      break;
    }
    if ((n >= sizeof(data)) || !parse_uint(f, 0, 0xff, &v)) {
      return -1;
    }
    data[n++] = (uint8_t) v;
  }
  if (n) {
    pev->pdata = (uint8_t *) malloc(n);
    if (NULL == pev->pdata) {
      return -1;
    }
    memcpy(pev->pdata, data, n);
    pev->sizeData = n;
  }

  return 0;
}

///////////////////////////////////////////////////////////////////////////////
// Socket helpers
//

static void
disconnect(void)
{
  if (s_sock >= 0) {
    shutdown(s_sock, SHUT_RDWR);
    close(s_sock);
  }
  s_sock = -1;
  s_rlen = 0;
  set_connected(false, NULL);
}

// Read one line (CR/LF removed) into s_line. Returns false on timeout or error.
static bool
read_line(int timeout_ms)
{
  int64_t end = esp_timer_get_time() / 1000 + timeout_ms;

  while (true) {
    char *nl = memchr(s_rbuf, '\n', s_rlen);
    if (NULL != nl) {
      size_t len = (size_t) (nl - s_rbuf);
      size_t n   = (len < sizeof(s_line) - 1) ? len : sizeof(s_line) - 1;
      memcpy(s_line, s_rbuf, n);
      s_line[n] = '\0';
      while (n && (('\r' == s_line[n - 1]) || (' ' == s_line[n - 1]))) {
        s_line[--n] = '\0';
      }
      s_rlen -= len + 1;
      memmove(s_rbuf, nl + 1, s_rlen);
      return true;
    }

    if (s_rlen >= sizeof(s_rbuf)) {
      s_rlen = 0; // Line too long, drop it
    }

    int64_t left = end - esp_timer_get_time() / 1000;
    if (left <= 0) {
      return false;
    }

    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(s_sock, &rfds);
    struct timeval tv = { .tv_sec = left / 1000, .tv_usec = (left % 1000) * 1000 };
    int rv            = select(s_sock + 1, &rfds, NULL, NULL, &tv);
    if (rv <= 0) {
      return false;
    }

    int n = recv(s_sock, s_rbuf + s_rlen, sizeof(s_rbuf) - s_rlen, 0);
    if (n <= 0) {
      return false; // Closed or error
    }
    s_rlen += (size_t) n;
  }
}

static bool
send_line(const char *line)
{
  size_t len = strlen(line);
  const char *p = line;
  while (len) {
    int n = send(s_sock, p, len, 0);
    if (n <= 0) {
      return false;
    }
    p += n;
    len -= (size_t) n;
  }
  return 2 == send(s_sock, "\r\n", 2, 0);
}

// Read lines until "+OK..." (true) or "-OK..." (false). Other lines are
// passed to on_line (may be NULL). *io_error is set if the connection failed.
static bool
wait_reply(void (*on_line)(const char *line), bool *io_error)
{
  *io_error = false;
  while (true) {
    if (!read_line(LINKCLIENT_TIMEOUT_MS)) {
      *io_error = true;
      return false;
    }
    if (0 == strncmp(s_line, "+OK", 3)) {
      return true;
    }
    if (0 == strncmp(s_line, "-OK", 3)) {
      return false;
    }
    if ((NULL != on_line) && ('\0' != s_line[0])) {
      on_line(s_line);
    }
  }
}

// Send a command and wait for the reply
static bool
command(const char *cmd, void (*on_line)(const char *line), bool *io_error)
{
  if (!send_line(cmd)) {
    *io_error = true;
    return false;
  }
  return wait_reply(on_line, io_error);
}

static bool
connect_server(const char *host, uint16_t port)
{
  char portstr[8];
  struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
  struct addrinfo *res  = NULL;

  snprintf(portstr, sizeof(portstr), "%u", port);
  if ((0 != getaddrinfo(host, portstr, &hints, &res)) || (NULL == res)) {
    set_error("Cannot resolve %s", host);
    return false;
  }

  s_sock = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
  if (s_sock < 0) {
    freeaddrinfo(res);
    set_error("Cannot create socket (%d)", errno);
    return false;
  }

  // Connect with timeout
  int flags = fcntl(s_sock, F_GETFL, 0);
  fcntl(s_sock, F_SETFL, flags | O_NONBLOCK);
  int rv = connect(s_sock, res->ai_addr, res->ai_addrlen);
  freeaddrinfo(res);

  if ((0 != rv) && (EINPROGRESS == errno)) {
    fd_set wfds;
    FD_ZERO(&wfds);
    FD_SET(s_sock, &wfds);
    struct timeval tv = { .tv_sec = LINKCLIENT_TIMEOUT_MS / 1000, .tv_usec = 0 };
    if (1 == select(s_sock + 1, NULL, &wfds, NULL, &tv)) {
      int err       = 0;
      socklen_t len = sizeof(err);
      getsockopt(s_sock, SOL_SOCKET, SO_ERROR, &err, &len);
      rv = err ? -1 : 0;
    }
    else {
      rv = -1;
    }
  }
  fcntl(s_sock, F_SETFL, flags);

  if (0 != rv) {
    set_error("Cannot connect to %s:%u", host, port);
    close(s_sock);
    s_sock = -1;
    return false;
  }

  int one = 1;
  setsockopt(s_sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  struct timeval stv = { .tv_sec = LINKCLIENT_TIMEOUT_MS / 1000, .tv_usec = 0 };
  setsockopt(s_sock, SOL_SOCKET, SO_SNDTIMEO, &stv, sizeof(stv));
  return true;
}

// Greeting and login. Returns false if the session cannot be used.
static bool
login(void)
{
  bool io_error;
  char cmd[80];

  // The server greets with one or more lines ending in +OK
  if (!wait_reply(NULL, &io_error)) {
    set_error("No greeting from the server");
    return false;
  }

  if ('\0' == g_persistent.linkCliUser[0]) {
    return true; // Server without login
  }

  snprintf(cmd, sizeof(cmd), "user %s", g_persistent.linkCliUser);
  if (!command(cmd, NULL, &io_error)) {
    set_error(io_error ? "Connection lost during login" : "Server refused user name");
    return false;
  }

  snprintf(cmd, sizeof(cmd), "pass %s", g_persistent.linkCliPw);
  if (!command(cmd, NULL, &io_error)) {
    set_error(io_error ? "Connection lost during login" : "Login failed (user name or password)");
    return false;
  }

  return true;
}

///////////////////////////////////////////////////////////////////////////////
// Receive
//

static void
on_event_line(const char *line)
{
  vscp_event_t ev;
  memset(&ev, 0, sizeof(ev));
  if (0 == linkclient_parse_event(&ev, line)) {
    count(&s_stat.received);
    handle_incoming_event(&ev, CH_LINK_CLIENT);
  }
  else {
    ESP_LOGD(TAG, "Not an event: %s", line);
  }
  if (NULL != ev.pdata) {
    free(ev.pdata);
  }
}

///////////////////////////////////////////////////////////////////////////////
// Task
//

static void
linkclient_task(void *pvParameters)
{
  uint32_t retry_ms = LINKCLIENT_RETRY_MIN_MS;
  char server[80];

  while (true) {

    s_restart = false;

    if (!g_persistent.enableLinkCli || ('\0' == g_persistent.linkCliHost[0])) {
      transport_flush_queue(tr_linkclient.event_queue);
      tr_linkclient.open = 0;
      vTaskDelay(pdMS_TO_TICKS(2000));
      continue;
    }

    snprintf(server, sizeof(server), "%s:%u", g_persistent.linkCliHost, g_persistent.linkCliPort);
    set_connected(false, server);

    if (!connect_server(g_persistent.linkCliHost, g_persistent.linkCliPort) || !login()) {
      disconnect();
      // Wait before the next try, but react to new settings at once
      for (uint32_t t = 0; (t < retry_ms) && !s_restart; t += 250) {
        vTaskDelay(pdMS_TO_TICKS(250));
      }
      retry_ms = (retry_ms * 2 > LINKCLIENT_RETRY_MAX_MS) ? LINKCLIENT_RETRY_MAX_MS : retry_ms * 2;
      continue;
    }

    ESP_LOGI(TAG, "Connected to %s", server);
    set_connected(true, server);
    tr_linkclient.open = 1;
    retry_ms           = LINKCLIENT_RETRY_MIN_MS;

    int64_t last_tx   = esp_timer_get_time() / 1000;
    int64_t last_poll = 0;
    bool io_error     = false;

    while (!s_restart && !io_error && g_persistent.enableLinkCli) {

      // Events from the node
      vscp_event_t *pev = NULL;
      if (pdTRUE == xQueueReceive(tr_linkclient.event_queue, &pev, pdMS_TO_TICKS(200))) {
        int n = linkclient_format_event(s_out + 5, sizeof(s_out) - 5, pev);
        vscp_fwhlp_deleteEvent(&pev);
        if (n < 0) {
          set_error("Event too large to send");
          continue;
        }
        memcpy(s_out, "send ", 5);
        if (command(s_out, NULL, &io_error)) {
          count(&s_stat.sent);
        }
        else if (!io_error) {
          set_error("Server refused event: %.60s", s_line);
        }
        last_tx = esp_timer_get_time() / 1000;
        continue;
      }

      int64_t now = esp_timer_get_time() / 1000;

      // Events from the server
      if (g_persistent.linkCliRx && ((now - last_poll) >= LINKCLIENT_RX_POLL_MS)) {
        last_poll = now;
        last_tx   = now;
        char cmd[16];
        snprintf(cmd, sizeof(cmd), "retr %d", LINKCLIENT_RX_BATCH);
        command(cmd, on_event_line, &io_error); // -OK means no events
        continue;
      }

      // Keep the connection alive
      if ((now - last_tx) >= LINKCLIENT_KEEPALIVE_MS) {
        last_tx = now;
        if (!command("noop", NULL, &io_error) && !io_error) {
          set_error("Server refused NOOP");
        }
      }
    }

    if (io_error) {
      set_error("Connection to %s lost", server);
    }
    else if (s_sock >= 0) {
      bool ignore;
      command("quit", NULL, &ignore); // Polite close on restart or disable
    }

    tr_linkclient.open = 0;
    disconnect();
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

///////////////////////////////////////////////////////////////////////////////
// Public API
//

void
linkclient_restart(void)
{
  s_restart = true;
}

char *
linkclient_status_json(void)
{
  cJSON *root = cJSON_CreateObject();
  if (NULL == root) {
    return NULL;
  }

  cJSON_AddBoolToObject(root, "enabled", g_persistent.enableLinkCli);
  if ((NULL != s_mutex) && (pdTRUE == xSemaphoreTake(s_mutex, pdMS_TO_TICKS(200)))) {
    cJSON_AddBoolToObject(root, "connected", s_stat.connected);
    cJSON_AddStringToObject(root, "server", s_stat.server);
    cJSON_AddNumberToObject(root, "sent", s_stat.sent);
    cJSON_AddNumberToObject(root, "received", s_stat.received);
    cJSON_AddNumberToObject(root, "errors", s_stat.errors);
    cJSON_AddNumberToObject(root, "connects", s_stat.connects);
    cJSON_AddNumberToObject(root, "overruns", tr_linkclient.overruns);
    cJSON_AddStringToObject(root, "last-error", s_stat.last_error);
    xSemaphoreGive(s_mutex);
  }

  char *json = cJSON_PrintUnformatted(root);
  cJSON_Delete(root);
  return json;
}

esp_err_t
linkclient_start(void)
{
  if (NULL != s_mutex) {
    return ESP_OK;
  }

  s_mutex = xSemaphoreCreateMutex();
  if (NULL == s_mutex) {
    return ESP_ERR_NO_MEM;
  }

  if (NULL == tr_linkclient.event_queue) {
    tr_linkclient.event_queue = xQueueCreate(LINKCLIENT_QUEUE_LEN, sizeof(vscp_event_t *));
    if (NULL == tr_linkclient.event_queue) {
      return ESP_ERR_NO_MEM;
    }
  }

  if (pdPASS != xTaskCreate(linkclient_task, "linkcli", TASK_STACK, NULL, 5, NULL)) {
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}
