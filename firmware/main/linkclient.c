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

#include <ctype.h>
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

#include <esp_crt_bundle.h>
#include <mbedtls/ssl.h>
#include <mbedtls/x509_crt.h>
#include <psa/crypto.h>

#include <vscp.h>
#include <vscp-firmware-helper.h>

#include "main.h"
#include "linkclient.h"

#define TAG "linkcli"

#define LC_LINE_MAX    (512 * 4 + 160) // Longest event line (512 data bytes)
#define TASK_STACK  8192 // TLS handshake needs more than plain TCP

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
  bool tls;                         // Connected with TLS
  char fingerprint[LINKCLI_FP_MAX]; // SHA-256 of the server certificate, last TLS handshake
} s_stat;

// TLS state (task only)
static bool s_tls_on = false; // This connection uses TLS
static mbedtls_ssl_context s_ssl;
static mbedtls_ssl_config s_conf;
static char s_peer_fp[LINKCLI_FP_MAX]; // Fingerprint seen in the handshake
static bool s_fp_mismatch = false;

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

static void tls_end(bool notify);

static void
disconnect(void)
{
  tls_end(s_sock >= 0);
  if (s_sock >= 0) {
    shutdown(s_sock, SHUT_RDWR);
    close(s_sock);
  }
  s_sock = -1;
  s_rlen = 0;
  set_connected(false, NULL);
}

///////////////////////////////////////////////////////////////////////////////
// TLS
//

// mbedTLS I/O on the connected socket. The socket has send and receive
// timeouts, so a call never blocks for long.
static int
bio_send(void *ctx, const unsigned char *buf, size_t len)
{
  int n = send(*(int *) ctx, buf, len, 0);
  if (n < 0) {
    return ((EAGAIN == errno) || (EWOULDBLOCK == errno)) ? MBEDTLS_ERR_SSL_WANT_WRITE : MBEDTLS_ERR_SSL_INTERNAL_ERROR;
  }
  return n;
}

static int
bio_recv(void *ctx, unsigned char *buf, size_t len)
{
  int n = recv(*(int *) ctx, buf, len, 0);
  if (n < 0) {
    return ((EAGAIN == errno) || (EWOULDBLOCK == errno)) ? MBEDTLS_ERR_SSL_WANT_READ : MBEDTLS_ERR_SSL_INTERNAL_ERROR;
  }
  if (0 == n) {
    return MBEDTLS_ERR_SSL_CONN_EOF;
  }
  return n;
}

// "AA:BB:..." from 32 bytes
static void
fp_format(char *out, const uint8_t *hash)
{
  for (int i = 0; i < 32; i++) {
    sprintf(out + 3 * i, "%02X%s", hash[i], (i < 31) ? ":" : "");
  }
}

// Compare a typed fingerprint with a formatted one: hex digits only, case
// does not matter (":", spaces and "SHA256 Fingerprint=" are ignored)
static bool
fp_equal(const char *typed, const char *seen)
{
  char a[65], b[65];
  size_t na = 0, nb = 0;
  const char *t = strchr(typed, '=');
  for (t = t ? t + 1 : typed; *t && (na < 64); t++) {
    if (isxdigit((unsigned char) *t)) {
      a[na++] = (char) toupper((unsigned char) *t);
    }
  }
  for (const char *p = seen; *p && (nb < 64); p++) {
    if (isxdigit((unsigned char) *p)) {
      b[nb++] = *p;
    }
  }
  return (64 == na) && (64 == nb) && (0 == memcmp(a, b, 64));
}

// Certificate check for the fingerprint and "don't check" modes. Called for
// each certificate of the server's chain, the server's own last (depth 0).
// The chain, names and dates don't matter here: only the pinned fingerprint.
static int
verify_cb(void *ctx, mbedtls_x509_crt *crt, int depth, uint32_t *flags)
{
  (void) ctx;
  *flags = 0;
  if (0 != depth) {
    return 0;
  }

  uint8_t hash[32];
  size_t hlen = 0;
  if ((PSA_SUCCESS != psa_hash_compute(PSA_ALG_SHA_256, crt->raw.p, crt->raw.len, hash, sizeof(hash), &hlen)) ||
      (32 != hlen)) {
    *flags = MBEDTLS_X509_BADCERT_OTHER;
    return 0;
  }
  fp_format(s_peer_fp, hash);

  if ((LINKCLI_CHECK_FINGERPRINT == g_persistent.linkCliCheck) && !fp_equal(g_persistent.linkCliFp, s_peer_fp)) {
    s_fp_mismatch = true;
    *flags        = MBEDTLS_X509_BADCERT_OTHER;
  }
  return 0;
}

static void
tls_end(bool notify)
{
  if (!s_tls_on) {
    return;
  }
  if (notify) {
    mbedtls_ssl_close_notify(&s_ssl);
  }
  mbedtls_ssl_free(&s_ssl);
  mbedtls_ssl_config_free(&s_conf);
  s_tls_on = false;
}

// TLS handshake on the connected socket. Returns false (reason set) if the
// server can't be used.
static bool
tls_start(const char *host)
{
  int ret;
  int check = g_persistent.linkCliCheck;

  // Fingerprint mode without a saved fingerprint: the handshake still runs,
  // so the server's fingerprint is learned and shown, and then refused.

  if (PSA_SUCCESS != psa_crypto_init()) {
    set_error("TLS: crypto init failed");
    return false;
  }

  mbedtls_ssl_init(&s_ssl);
  mbedtls_ssl_config_init(&s_conf);
  s_tls_on      = true; // From here tls_end() frees
  s_peer_fp[0]  = '\0';
  s_fp_mismatch = false;

  if (0 != (ret = mbedtls_ssl_config_defaults(&s_conf,
                                              MBEDTLS_SSL_IS_CLIENT,
                                              MBEDTLS_SSL_TRANSPORT_STREAM,
                                              MBEDTLS_SSL_PRESET_DEFAULT))) {
    set_error("TLS: setup failed (-0x%04X)", (unsigned) -ret);
    return false;
  }

  if (LINKCLI_CHECK_CA == check) {
    // Signed by a public certificate authority, name must match the host
    mbedtls_ssl_conf_authmode(&s_conf, MBEDTLS_SSL_VERIFY_REQUIRED);
    if (ESP_OK != esp_crt_bundle_attach(&s_conf)) {
      set_error("TLS: no certificate bundle");
      return false;
    }
  }
  else {
    // Fingerprint, or no check: verify_cb records the fingerprint and the
    // decision is made below, after the handshake. (REQUIRED can't be used:
    // mbedTLS refuses it without a CA chain, MBEDTLS_ERR_SSL_CA_CHAIN_REQUIRED.)
    mbedtls_ssl_conf_authmode(&s_conf, MBEDTLS_SSL_VERIFY_OPTIONAL);
    mbedtls_ssl_conf_verify(&s_conf, verify_cb, NULL);
  }

  if ((0 != (ret = mbedtls_ssl_setup(&s_ssl, &s_conf))) || (0 != (ret = mbedtls_ssl_set_hostname(&s_ssl, host)))) {
    set_error("TLS: setup failed (-0x%04X)", (unsigned) -ret);
    return false;
  }
  mbedtls_ssl_set_bio(&s_ssl, &s_sock, bio_send, bio_recv, NULL);

  int64_t end = esp_timer_get_time() / 1000 + 2 * LINKCLIENT_TIMEOUT_MS;
  while (0 != (ret = mbedtls_ssl_handshake(&s_ssl))) {
    if (((MBEDTLS_ERR_SSL_WANT_READ != ret) && (MBEDTLS_ERR_SSL_WANT_WRITE != ret)) ||
        (esp_timer_get_time() / 1000 > end)) {
      break;
    }
  }

  // Fingerprint check: the server's certificate must have been seen and match
  if ((0 == ret) && (LINKCLI_CHECK_FINGERPRINT == check) && (s_fp_mismatch || ('\0' == s_peer_fp[0]))) {
    s_fp_mismatch = true;
    ret           = MBEDTLS_ERR_X509_CERT_VERIFY_FAILED;
  }

  // Keep the fingerprint for the status, also when the check failed
  if ((NULL != s_mutex) && (pdTRUE == xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)))) {
    strcpy(s_stat.fingerprint, s_peer_fp);
    xSemaphoreGive(s_mutex);
  }

  if (0 != ret) {
    if (s_fp_mismatch) {
      if ('\0' == g_persistent.linkCliFp[0]) {
        set_error("TLS: no fingerprint set. The server's is shown below: check it and save it");
      }
      else {
        set_error("TLS: the server's fingerprint doesn't match the one saved");
      }
    }
    else if (MBEDTLS_ERR_X509_CERT_VERIFY_FAILED == ret) {
      // Short reasons: mbedTLS's own texts don't fit the status
      uint32_t v = mbedtls_ssl_get_verify_result(&s_ssl);
      set_error("TLS: certificate not accepted: %s",
                (v & MBEDTLS_X509_BADCERT_NOT_TRUSTED) ? "not signed by a known authority (self-signed?)"
                : (v & MBEDTLS_X509_BADCERT_CN_MISMATCH) ? "issued for another server name"
                : (v & MBEDTLS_X509_BADCERT_EXPIRED)     ? "expired"
                : (v & MBEDTLS_X509_BADCERT_FUTURE)      ? "not valid yet (is the clock set?)"
                : (v & MBEDTLS_X509_BADCERT_REVOKED)     ? "revoked"
                                                         : "invalid");
    }
    else {
      set_error("TLS handshake failed (-0x%04X)", (unsigned) -ret);
    }
    return false;
  }

  if (LINKCLI_CHECK_NONE == check) {
    ESP_LOGW(TAG, "TLS without checking the server (fingerprint %s)", s_peer_fp);
  }
  return true;
}

static int
conn_send(const void *buf, size_t len)
{
  if (!s_tls_on) {
    return send(s_sock, buf, len, 0);
  }
  int64_t end = esp_timer_get_time() / 1000 + LINKCLIENT_TIMEOUT_MS;
  for (;;) {
    int n = mbedtls_ssl_write(&s_ssl, buf, len);
    if (n >= 0) {
      return n;
    }
    if (((MBEDTLS_ERR_SSL_WANT_READ != n) && (MBEDTLS_ERR_SSL_WANT_WRITE != n)) || (esp_timer_get_time() / 1000 > end)) {
      return -1;
    }
  }
}

// Bytes read, 0 if nothing yet (TLS), -1 on error or close
static int
conn_recv(void *buf, size_t len)
{
  if (!s_tls_on) {
    int n = recv(s_sock, buf, len, 0);
    return (n > 0) ? n : -1;
  }
  int n = mbedtls_ssl_read(&s_ssl, buf, len);
  if (n > 0) {
    return n;
  }
  if ((MBEDTLS_ERR_SSL_WANT_READ == n) || (MBEDTLS_ERR_SSL_WANT_WRITE == n)
#ifdef MBEDTLS_ERR_SSL_RECEIVED_NEW_SESSION_TICKET
      || (MBEDTLS_ERR_SSL_RECEIVED_NEW_SESSION_TICKET == n)
#endif
  ) {
    return 0;
  }
  return -1; // 0 = closed, or an error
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

    // TLS may hold decrypted bytes already: no need to wait for the socket
    if (!s_tls_on || (0 == mbedtls_ssl_get_bytes_avail(&s_ssl))) {
      fd_set rfds;
      FD_ZERO(&rfds);
      FD_SET(s_sock, &rfds);
      struct timeval tv = { .tv_sec = left / 1000, .tv_usec = (left % 1000) * 1000 };
      int rv            = select(s_sock + 1, &rfds, NULL, NULL, &tv);
      if (rv <= 0) {
        return false;
      }
    }

    int n = conn_recv(s_rbuf + s_rlen, sizeof(s_rbuf) - s_rlen);
    if (n < 0) {
      return false; // Closed or error
    }
    s_rlen += (size_t) n; // 0: a TLS record without application data yet
  }
}

static bool
send_all(const char *p, size_t len)
{
  while (len) {
    int n = conn_send(p, len);
    if (n <= 0) {
      return false;
    }
    p += n;
    len -= (size_t) n;
  }
  return true;
}

static bool
send_line(const char *line)
{
  return send_all(line, strlen(line)) && send_all("\r\n", 2);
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
  setsockopt(s_sock, SOL_SOCKET, SO_RCVTIMEO, &stv, sizeof(stv)); // TLS reads must not hang

  if (g_persistent.linkCliTls && !tls_start(host)) {
    return false; // disconnect() closes the socket
  }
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
    cJSON_AddBoolToObject(root, "tls", g_persistent.linkCliTls);
    cJSON_AddStringToObject(root,
                            "check",
                            (LINKCLI_CHECK_CA == g_persistent.linkCliCheck)     ? "ca"
                            : (LINKCLI_CHECK_NONE == g_persistent.linkCliCheck) ? "none"
                                                                                : "fingerprint");
    cJSON_AddStringToObject(root, "server-fingerprint", g_persistent.linkCliTls ? s_stat.fingerprint : "");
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
