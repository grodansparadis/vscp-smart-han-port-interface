/*
  File: energyhist.c

  VSCP Smart meter i/f (VSCP-SMP1)

  Monthly and yearly energy usage, kept in NVS so it survives restarts.
  See energyhist.h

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
#include <stdbool.h>
#include <stddef.h>
#include <math.h>

#include <esp_log.h>
#include <nvs.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "energyhist.h"

#define TAG "energyhist"

#define TIME_VALID       1700000000LL // Before this the clock has not been set
#define CONTIGUOUS_S     (3 * 3600)   // Readings closer than this count as continuous
#define BLOB_VERSION     2 // 1: import only, m[12]
#define FLAG_REGISTER_RESET 0x01

typedef struct {
  double first_kwh; // Register at first reading in the month
  double last_kwh;  // Register at latest reading in the month
  double carried;   // Usage before a register reset within the month
  uint32_t first_t; // Epoch s of first reading, 0 = no data
  uint32_t last_t;  // Epoch s of latest reading
  uint32_t flags;
} month_rec_t;

typedef struct {
  uint32_t version;
  month_rec_t m[12][ENERGY_DIRS];
} year_blob_t;

// Size of a version 1 blob (import only)
#define BLOB_V1_SIZE (offsetof(year_blob_t, m) + 12 * sizeof(month_rec_t))

typedef struct {
  int year; // 0 = slot not loaded
  uint32_t saved_t;
  year_blob_t blob;
} year_slot_t;

static year_slot_t s_years[ENERGY_HIST_YEARS];
static SemaphoreHandle_t s_mutex = NULL;
static portMUX_TYPE s_init_lock  = portMUX_INITIALIZER_UNLOCKED;

///////////////////////////////////////////////////////////////////////////////
// energy_hist_init
//

void
energy_hist_init(void)
{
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
  energy_hist_init();
  return (NULL != s_mutex) && (pdTRUE == xSemaphoreTake(s_mutex, pdMS_TO_TICKS(500)));
}

static void
unlock(void)
{
  xSemaphoreGive(s_mutex);
}

static void
year_key(int year, char *key, size_t size)
{
  snprintf(key, size, "y%d", year);
}

// Write a year to NVS. Call with lock held.
static void
save_year(year_slot_t *slot, uint32_t now)
{
  nvs_handle_t h;
  char key[16];

  year_key(slot->year, key, sizeof(key));
  if (ESP_OK != nvs_open(ENERGY_HIST_NVS_NAMESPACE, NVS_READWRITE, &h)) {
    ESP_LOGW(TAG, "Failed to open NVS");
    return;
  }

  slot->blob.version = BLOB_VERSION;
  esp_err_t rv       = nvs_set_blob(h, key, &slot->blob, sizeof(slot->blob));
  if (ESP_OK == rv) {
    rv = nvs_commit(h);
  }
  nvs_close(h);

  if (ESP_OK != rv) {
    ESP_LOGW(TAG, "Failed to save %s: %s", key, esp_err_to_name(rv));
    return;
  }
  slot->saved_t = now;
}

// Remove a year from NVS. Call with lock held.
static void
erase_year(int year)
{
  nvs_handle_t h;
  char key[16];

  year_key(year, key, sizeof(key));
  if (ESP_OK == nvs_open(ENERGY_HIST_NVS_NAMESPACE, NVS_READWRITE, &h)) {
    if (ESP_OK == nvs_erase_key(h, key)) {
      nvs_commit(h);
      ESP_LOGI(TAG, "Removed old history %s", key);
    }
    nvs_close(h);
  }
}

// Get a year, loading it from NVS when needed. Call with lock held.
// Returns the slot; *found is set false if the year has no stored data.
static year_slot_t *
get_year(int year, bool *found)
{
  year_slot_t *slot = &s_years[year % ENERGY_HIST_YEARS];

  if (slot->year == year) {
    if (NULL != found) {
      *found = true;
    }
    return slot;
  }

  memset(slot, 0, sizeof(*slot));
  slot->year = year;

  bool ok = false;
  nvs_handle_t h;
  char key[16];
  year_key(year, key, sizeof(key));
  if (ESP_OK == nvs_open(ENERGY_HIST_NVS_NAMESPACE, NVS_READONLY, &h)) {
    size_t len = sizeof(slot->blob);
    if (ESP_OK == nvs_get_blob(h, key, &slot->blob, &len)) {
      if ((sizeof(slot->blob) == len) && (BLOB_VERSION == slot->blob.version)) {
        ok = true;
      }
      else if ((BLOB_V1_SIZE == len) && (1 == slot->blob.version)) {
        // Import only: move into the import column (rewritten on next save)
        month_rec_t v1[12];
        memcpy(v1, slot->blob.m, sizeof(v1));
        memset(slot->blob.m, 0, sizeof(slot->blob.m));
        for (int i = 0; i < 12; i++) {
          slot->blob.m[i][ENERGY_IMPORT] = v1[i];
        }
        slot->blob.version = BLOB_VERSION;
        ok                 = true;
      }
    }
    if (!ok) {
      memset(&slot->blob, 0, sizeof(slot->blob));
    }
    nvs_close(h);
  }

  if (NULL != found) {
    *found = ok;
  }
  return slot;
}

///////////////////////////////////////////////////////////////////////////////
// energy_hist_update
//

void
energy_hist_update(time_t now, energy_dir_t dir, double kwh)
{
  if (((int) dir < 0) || ((int) dir >= ENERGY_DIRS) || (now < TIME_VALID) || !isfinite(kwh) || (kwh < 0)) {
    return;
  }

  struct tm tm;
  localtime_r(&now, &tm);
  int year = tm.tm_year + 1900;
  int mon  = tm.tm_mon;

  if (!lock()) {
    return;
  }

  bool found;
  year_slot_t *slot = get_year(year, &found);
  month_rec_t *rec  = &slot->blob.m[mon][dir];

  if (!found && (0 == rec->first_t)) {
    // First data for a new year: drop the year that falls out of the window
    erase_year(year - ENERGY_HIST_YEARS);
  }

  if (0 == rec->first_t) {
    // First reading in this month
    rec->first_kwh = kwh;
    rec->last_kwh  = kwh;
    rec->carried   = 0;
    rec->first_t   = (uint32_t) now;
    rec->last_t    = (uint32_t) now;
    rec->flags     = 0;
    save_year(slot, (uint32_t) now);

    // Store the final reading of the previous month too
    int py = (0 == mon) ? year - 1 : year;
    int pm = (0 == mon) ? 11 : mon - 1;
    if (s_years[py % ENERGY_HIST_YEARS].year == py) {
      year_slot_t *ps = &s_years[py % ENERGY_HIST_YEARS];
      if ((ps != slot) && (0 != ps->blob.m[pm][dir].first_t) && (ps->saved_t < ps->blob.m[pm][dir].last_t)) {
        save_year(ps, (uint32_t) now);
      }
    }
  }
  else {
    if (kwh < rec->last_kwh) {
      // Register went backwards: meter reset or replaced
      rec->carried += rec->last_kwh - rec->first_kwh;
      rec->first_kwh = kwh;
      rec->flags |= FLAG_REGISTER_RESET;
      ESP_LOGW(TAG,
               "%s register went backwards (%.3f -> %.3f)",
               (ENERGY_IMPORT == dir) ? "Import" : "Export",
               rec->last_kwh,
               kwh);
    }
    rec->last_kwh = kwh;
    rec->last_t   = (uint32_t) now;

    if (((uint32_t) now - slot->saved_t) >= ENERGY_HIST_SAVE_INTERVAL) {
      save_year(slot, (uint32_t) now);
    }
  }

  unlock();
}

// Epoch s of local month start
static time_t
month_start(int year, int mon)
{
  struct tm tm = { 0 };
  tm.tm_year   = year - 1900 + mon / 12;
  tm.tm_mon    = mon % 12;
  tm.tm_mday   = 1;
  tm.tm_isdst  = -1;
  return mktime(&tm);
}

// Energy for one month and direction. Call with lock held. All years in the
// window map to different slots, so the pointers stay valid.
// Returns false if there is no data.
static bool
month_energy(int y, int m, energy_dir_t dir, int cur_year, int cur_mon, double *used, bool *partial)
{
  const month_rec_t *rec = &get_year(y, NULL)->blob.m[m][dir];
  if (0 == rec->first_t) {
    return false;
  }

  bool current = (y == cur_year) && (m == cur_mon);
  double end   = rec->last_kwh;
  *partial     = (rec->first_t > month_start(y, m) + CONTIGUOUS_S) || (rec->flags & FLAG_REGISTER_RESET);

  if (!current) {
    // Use the first reading of the next month as end value if continuous
    int ny                  = (11 == m) ? y + 1 : y;
    int nm                  = (11 == m) ? 0 : m + 1;
    const month_rec_t *next = &get_year(ny, NULL)->blob.m[nm][dir];
    if ((0 != next->first_t) && ((next->first_t - rec->last_t) <= CONTIGUOUS_S) &&
        (next->first_kwh >= rec->last_kwh)) {
      end = next->first_kwh;
    }
    else if (rec->last_t < month_start(y, m + 1) - CONTIGUOUS_S) {
      *partial = true;
    }
  }

  *used = rec->carried + end - rec->first_kwh;
  if (*used < 0) {
    *used = 0;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// energy_hist_to_json
//

int
energy_hist_to_json(char *buf, size_t size)
{
  if ((NULL == buf) || (0 == size)) {
    return -1;
  }

  time_t now = time(NULL);
  bool synced = (now >= TIME_VALID);
  struct tm tm;
  localtime_r(&now, &tm);
  int cur_year = tm.tm_year + 1900;
  int cur_mon  = tm.tm_mon;

  size_t pos = 0;
  int n      = snprintf(buf,
                   size,
                   "{\"synced\":%s,\"y\":%d,\"m\":%d,\"months\":[",
                   synced ? "true" : "false",
                   synced ? cur_year : 0,
                   synced ? cur_mon + 1 : 0);
  if ((n < 0) || ((size_t) n >= size)) {
    return -1;
  }
  pos += (size_t) n;

  if (synced && lock()) {
    bool comma = false;
    for (int y = cur_year - ENERGY_HIST_YEARS + 1; y <= cur_year; y++) {
      for (int m = 0; m < 12; m++) {
        double used[ENERGY_DIRS];
        bool partial[ENERGY_DIRS];
        bool any = false;
        char col[ENERGY_DIRS][24];

        for (int d = 0; d < ENERGY_DIRS; d++) {
          bool has = month_energy(y, m, (energy_dir_t) d, cur_year, cur_mon, &used[d], &partial[d]);
          any |= has;
          if (has) {
            snprintf(col[d], sizeof(col[d]), "%.3f,%d", used[d], partial[d] ? 1 : 0);
          }
          else {
            strcpy(col[d], "null,0");
          }
        }
        if (!any) {
          continue;
        }

        n = snprintf(buf + pos,
                     size - pos,
                     "%s[%d,%d,%s,%s]",
                     comma ? "," : "",
                     y,
                     m + 1,
                     col[ENERGY_IMPORT],
                     col[ENERGY_EXPORT]);
        if ((n < 0) || ((size_t) n >= size - pos)) {
          unlock();
          return -1;
        }
        pos += (size_t) n;
        comma = true;
      }
    }
    unlock();
  }

  n = snprintf(buf + pos, size - pos, "]}");
  if ((n < 0) || ((size_t) n >= size - pos)) {
    return -1;
  }
  pos += (size_t) n;

  return (int) pos;
}
