/*
  File: powerdata.c

  VSCP Smart meter i/f (VSCP-SMP1)

  Latest readings from the HAN port, shared between the meter reader and
  the web interface (/power page and /power.json).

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

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <sys/time.h>

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "powerdata.h"
#include "energyhist.h"

#define POWER_METER_ID_MAX 32

static SemaphoreHandle_t s_mutex = NULL;
static portMUX_TYPE s_init_lock  = portMUX_INITIALIZER_UNLOCKED;

static double s_value[POWER_CH_COUNT];
static bool s_valid[POWER_CH_COUNT];
static uint32_t s_seq       = 0;
static int64_t s_last_us    = -1;
static char s_meter_id[POWER_METER_ID_MAX + 1];

/*
  Hourly import and export energy, built from changes in the cumulative active
  import and export registers (POWER_CH_ENERGY_ACT_IMPORT/EXPORT). Index 0 is
  import, 1 is export (energy_dir_t in energyhist.h). Ring indexed by hour number since
  the epoch, so each slot is reused after POWER_HOURLY_SLOTS hours. Hours are
  whole UTC hours, which line up with local hours in whole-hour time zones.
*/
#define HOUR_MS              3600000LL
#define POWER_HOURLY_SLOTS   (POWER_HOURLY_HOURS + 1)
#define POWER_HOURLY_MAX_GAP (5 * 60 * 1000LL) // Longer gaps are not attributed to any hour
#define POWER_TIME_VALID_S   1700000000LL      // Before this the clock has not been set

typedef struct {
  int64_t start;                // Epoch ms of hour start, 0 = unused
  double energy[ENERGY_DIRS];   // kWh
  uint32_t dur_ms[ENERGY_DIRS]; // Covered time within the hour
} hour_bucket_t;

static const power_channel_t s_energy_ch[ENERGY_DIRS] = { POWER_CH_ENERGY_ACT_IMPORT, POWER_CH_ENERGY_ACT_EXPORT };

static hour_bucket_t s_hours[POWER_HOURLY_SLOTS];
static double s_prev_kwh[ENERGY_DIRS];
static int64_t s_prev_ms[ENERGY_DIRS] = { -1, -1 };

static int64_t
epoch_ms(void)
{
  struct timeval tv;
  gettimeofday(&tv, NULL);
  if (tv.tv_sec < POWER_TIME_VALID_S) {
    return -1;
  }
  return (int64_t) tv.tv_sec * 1000LL + tv.tv_usec / 1000;
}

// Call with lock held
static void
record_energy(energy_dir_t dir, int64_t t, double v)
{
  int64_t prev_t = s_prev_ms[dir];
  double prev_v  = s_prev_kwh[dir];

  if ((prev_t >= 0) && (t <= prev_t)) {
    // Clock stepped backwards (e.g. SNTP correction), start over
    s_prev_ms[dir] = -1;
    return;
  }

  s_prev_ms[dir]  = t;
  s_prev_kwh[dir] = v;

  // No previous reading, counter reset or long gap: nothing to attribute
  if ((prev_t < 0) || (v < prev_v) || ((t - prev_t) > POWER_HOURLY_MAX_GAP)) {
    return;
  }

  int64_t elapsed = t - prev_t;
  double energy   = v - prev_v;

  for (int64_t start = prev_t; start < t;) {
    int64_t hour       = start - (start % HOUR_MS);
    int64_t end        = (hour + HOUR_MS < t) ? hour + HOUR_MS : t;
    hour_bucket_t *b   = &s_hours[(hour / HOUR_MS) % POWER_HOURLY_SLOTS];
    if (b->start != hour) {
      memset(b, 0, sizeof(*b));
      b->start = hour;
    }
    b->energy[dir] += energy * (double) (end - start) / (double) elapsed;
    b->dur_ms[dir] += (uint32_t) (end - start);
    start = end;
  }
}

///////////////////////////////////////////////////////////////////////////////
// power_data_init
//

void
power_data_init(void)
{
  energy_hist_init();

  if (NULL != s_mutex) {
    return;
  }

  SemaphoreHandle_t m = xSemaphoreCreateMutex();
  if (NULL == m) {
    return;
  }

  taskENTER_CRITICAL(&s_init_lock);
  if (NULL == s_mutex) {
    s_mutex = m;
    m       = NULL;
  }
  taskEXIT_CRITICAL(&s_init_lock);

  if (NULL != m) {
    vSemaphoreDelete(m); // Lost the race
  }
}

static bool
lock(void)
{
  power_data_init();
  return (NULL != s_mutex) && (pdTRUE == xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)));
}

static void
unlock(void)
{
  xSemaphoreGive(s_mutex);
}

///////////////////////////////////////////////////////////////////////////////
// power_data_set
//

void
power_data_set(power_channel_t ch, double value)
{
  if (((int) ch < 0) || ((int) ch >= POWER_CH_COUNT) || !isfinite(value)) {
    return;
  }

  if (!lock()) {
    return;
  }
  s_value[ch] = value;
  s_valid[ch] = true;
  unlock();
}

///////////////////////////////////////////////////////////////////////////////
// power_data_get
//

bool
power_data_get(power_channel_t ch, double *value, int64_t *age_ms)
{
  if (((int) ch < 0) || ((int) ch >= POWER_CH_COUNT) || (NULL == value) || !lock()) {
    return false;
  }
  bool valid     = s_valid[ch] && (s_last_us >= 0);
  *value         = s_value[ch];
  int64_t last_us = s_last_us;
  unlock();

  if (NULL != age_ms) {
    *age_ms = (last_us < 0) ? -1 : (esp_timer_get_time() - last_us) / 1000;
  }
  return valid;
}

///////////////////////////////////////////////////////////////////////////////
// power_data_commit
//

void
power_data_commit(const char *meter_id)
{
  if (!lock()) {
    return;
  }
  s_seq++;
  s_last_us = esp_timer_get_time();

  int64_t now = epoch_ms();
  bool have[ENERGY_DIRS];
  double kwh[ENERGY_DIRS];
  for (int d = 0; d < ENERGY_DIRS; d++) {
    have[d] = (now >= 0) && s_valid[s_energy_ch[d]];
    kwh[d]  = s_value[s_energy_ch[d]];
    if (have[d]) {
      record_energy((energy_dir_t) d, now, kwh[d]);
    }
  }
  if (NULL != meter_id) {
    strncpy(s_meter_id, meter_id, POWER_METER_ID_MAX);
    s_meter_id[POWER_METER_ID_MAX] = '\0';
  }
  unlock();

  // Monthly/yearly history (may write NVS, so outside the lock)
  for (int d = 0; d < ENERGY_DIRS; d++) {
    if (have[d]) {
      energy_hist_update((time_t) (now / 1000), (energy_dir_t) d, kwh[d]);
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// power_data_invalidate
//

void
power_data_invalidate(void)
{
  if (!lock()) {
    return;
  }
  memset(s_valid, 0, sizeof(s_valid));
  s_last_us = -1;
  for (int d = 0; d < ENERGY_DIRS; d++) {
    s_prev_ms[d] = -1;
  }
  unlock();
}

///////////////////////////////////////////////////////////////////////////////
// power_data_to_json
//

int
power_data_to_json(char *buf, size_t size)
{
  if ((NULL == buf) || (0 == size)) {
    return -1;
  }

  int64_t now_us = esp_timer_get_time();
  double value[POWER_CH_COUNT];
  bool valid[POWER_CH_COUNT];
  uint32_t seq;
  int64_t last_us;
  char meter_id[POWER_METER_ID_MAX + 1];

  if (lock()) {
    memcpy(value, s_value, sizeof(value));
    memcpy(valid, s_valid, sizeof(valid));
    seq     = s_seq;
    last_us = s_last_us;
    memcpy(meter_id, s_meter_id, sizeof(meter_id));
    unlock();
  }
  else {
    memset(valid, 0, sizeof(valid));
    seq         = 0;
    last_us     = -1;
    meter_id[0] = '\0';
  }

  // Meter id comes from the meter, keep only safe characters for JSON
  for (char *p = meter_id; *p; p++) {
    if ((*p < 0x20) || (*p > 0x7e) || ('"' == *p) || ('\\' == *p)) {
      *p = '_';
    }
  }

  bool any_valid = false;
  for (int i = 0; i < POWER_CH_COUNT; i++) {
    any_valid |= valid[i];
  }

  long long age = (last_us < 0) ? -1 : (long long) ((now_us - last_us) / 1000);

  size_t pos = 0;
  int n      = snprintf(buf,
                   size,
                   "{\"ok\":%s,\"seq\":%lu,\"age\":%lld,\"uptime\":%lld,\"meter\":\"%s\",\"v\":[",
                   (any_valid && (last_us >= 0)) ? "true" : "false",
                   (unsigned long) seq,
                   age,
                   (long long) (now_us / 1000),
                   meter_id);
  if ((n < 0) || ((size_t) n >= size)) {
    return -1;
  }
  pos += (size_t) n;

  for (int i = 0; i < POWER_CH_COUNT; i++) {
    const char *sep = (i < POWER_CH_COUNT - 1) ? "," : "]}";
    if (valid[i]) {
      n = snprintf(buf + pos, size - pos, "%.3f%s", value[i], sep);
    }
    else {
      n = snprintf(buf + pos, size - pos, "null%s", sep);
    }
    if ((n < 0) || ((size_t) n >= size - pos)) {
      return -1;
    }
    pos += (size_t) n;
  }

  return (int) pos;
}

///////////////////////////////////////////////////////////////////////////////
// power_hourly_to_json
//

int
power_hourly_to_json(char *buf, size_t size)
{
  if ((NULL == buf) || (0 == size)) {
    return -1;
  }

  hour_bucket_t hours[POWER_HOURLY_SLOTS];
  int64_t now = epoch_ms();

  if (lock()) {
    memcpy(hours, s_hours, sizeof(hours));
    unlock();
  }
  else {
    memset(hours, 0, sizeof(hours));
  }

  size_t pos = 0;
  int n      = snprintf(buf,
                   size,
                   "{\"synced\":%s,\"now\":%lld,\"hours\":[",
                   (now >= 0) ? "true" : "false",
                   (long long) ((now >= 0) ? now : 0));
  if ((n < 0) || ((size_t) n >= size)) {
    return -1;
  }
  pos += (size_t) n;

  if (now >= 0) {
    int64_t cur   = now - (now % HOUR_MS);
    int64_t first = cur - (POWER_HOURLY_HOURS - 1) * HOUR_MS;
    bool comma    = false;
    // Oldest first
    for (int64_t h = first; h <= cur; h += HOUR_MS) {
      const hour_bucket_t *b = &hours[(h / HOUR_MS) % POWER_HOURLY_SLOTS];
      if (b->start != h) {
        continue;
      }
      n = snprintf(buf + pos,
                   size - pos,
                   "%s[%lld,%.4f,%lu,%.4f,%lu]",
                   comma ? "," : "",
                   (long long) b->start,
                   b->energy[ENERGY_IMPORT],
                   (unsigned long) b->dur_ms[ENERGY_IMPORT],
                   b->energy[ENERGY_EXPORT],
                   (unsigned long) b->dur_ms[ENERGY_EXPORT]);
      if ((n < 0) || ((size_t) n >= size - pos)) {
        return -1;
      }
      pos += (size_t) n;
      comma = true;
    }
  }

  n = snprintf(buf + pos, size - pos, "]}");
  if ((n < 0) || ((size_t) n >= size - pos)) {
    return -1;
  }
  pos += (size_t) n;

  return (int) pos;
}
