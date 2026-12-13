/*
  File: openbox.c

  VSCP Smart meter i/f (VSCP-SMP1)

  Open box alert from a linear Hall sensor. See openbox.h.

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
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "openbox.h"

///////////////////////////////////////////////////////////////////////////////
// openbox_filter
//
// Pure logic, no ESP-IDF calls (also built on the host for testing).
//

openbox_state_t
openbox_filter(openbox_filter_t *f, int mv, int null_mv, int threshold_mv)
{
  int dev = abs(mv - null_mv);

  // Hysteresis: a closed box opens below threshold - hyst, an open box
  // closes above threshold + hyst. Before the first decision, threshold.
  int limit = threshold_mv;
  if (OPENBOX_CLOSED == f->state) {
    limit = threshold_mv - OPENBOX_HYST_MV;
  }
  else if (OPENBOX_OPEN == f->state) {
    limit = threshold_mv + OPENBOX_HYST_MV;
  }
  openbox_state_t now = (dev < limit) ? OPENBOX_OPEN : OPENBOX_CLOSED;

  if (now == f->state) {
    f->candidate = now;
    f->count     = 0;
    return OPENBOX_UNKNOWN;
  }
  if (now != f->candidate) {
    f->candidate = now;
    f->count     = 0;
  }
  if (++f->count < OPENBOX_DEBOUNCE) {
    return OPENBOX_UNKNOWN;
  }
  f->state = now;
  f->count = 0;
  return now;
}

const char *
openbox_state_str(openbox_state_t state)
{
  switch (state) {
    case OPENBOX_CLOSED:
      return "closed";
    case OPENBOX_OPEN:
      return "open";
    default:
      return "unknown";
  }
}

#ifndef OPENBOX_HOST_TEST

#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <vscp.h>
#include <vscp-class.h>
#include <vscp-type.h>

#include "main.h"

#define TAG "openbox"

#define OPENBOX_HEAD       (VSCP_HEADER16_GUID_TYPE_STANDARD | 0x60) // Normal priority
#define OPENBOX_SAMPLES    8 // Readings averaged per sample
#define OPENBOX_TASK_STACK 3072
#define TIME_VALID_S       1700000000LL

extern node_persistent_config_t g_persistent;

static SemaphoreHandle_t s_mutex;
static openbox_state_t s_state = OPENBOX_UNKNOWN;
static int s_mv                = -1;
static char s_err[64];

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static adc_channel_t s_chan;
static int s_gpio = -1;

static void
set_status(openbox_state_t state, int mv, const char *err)
{
  xSemaphoreTake(s_mutex, portMAX_DELAY);
  s_state = state;
  s_mv    = mv;
  if (NULL != err) {
    strlcpy(s_err, err, sizeof(s_err));
  }
  xSemaphoreGive(s_mutex);
}

///////////////////////////////////////////////////////////////////////////////
// ADC
//

static void
adc_close(void)
{
  if (NULL != s_cali) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_delete_scheme_curve_fitting(s_cali);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_delete_scheme_line_fitting(s_cali);
#endif
    s_cali = NULL;
  }
  if (NULL != s_adc) {
    adc_oneshot_del_unit(s_adc);
    s_adc = NULL;
  }
  s_gpio = -1;
}

// Open the ADC for gpio. Returns false with a description in err.
static bool
adc_open(int gpio, char *err, size_t n)
{
  if ((gpio == s_gpio) && (NULL != s_adc)) {
    return true;
  }
  adc_close();

  adc_unit_t unit;
  if ((ESP_OK != adc_oneshot_io_to_channel(gpio, &unit, &s_chan)) || (ADC_UNIT_1 != unit)) {
    // ADC2 can't be used while WiFi is on
    snprintf(err, n, "GPIO%d is not an ADC1 pin", gpio);
    return false;
  }

  adc_oneshot_unit_init_cfg_t ucfg = { .unit_id = ADC_UNIT_1 };
  if (ESP_OK != adc_oneshot_new_unit(&ucfg, &s_adc)) {
    snprintf(err, n, "ADC1 is not available");
    s_adc = NULL;
    return false;
  }

  // 12 dB: about 0-2.5 V on the ESP32-C3, which covers the divided output
  adc_oneshot_chan_cfg_t ccfg = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
  if (ESP_OK != adc_oneshot_config_channel(s_adc, s_chan, &ccfg)) {
    snprintf(err, n, "Could not set up the ADC channel");
    adc_close();
    return false;
  }

  esp_err_t rv = ESP_ERR_NOT_SUPPORTED;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
  adc_cali_curve_fitting_config_t cal = {
    .unit_id = ADC_UNIT_1, .chan = s_chan, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT
  };
  rv = adc_cali_create_scheme_curve_fitting(&cal, &s_cali);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
  adc_cali_line_fitting_config_t cal = { .unit_id = ADC_UNIT_1, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
  rv = adc_cali_create_scheme_line_fitting(&cal, &s_cali);
#endif
  if (ESP_OK != rv) {
    s_cali = NULL;
    ESP_LOGW(TAG, "No ADC calibration (%s), readings are approximate", esp_err_to_name(rv));
  }

  s_gpio = gpio;
  ESP_LOGI(TAG, "Reading the Hall sensor on GPIO%d (ADC1 channel %d)", gpio, (int) s_chan);
  return true;
}

// Average of OPENBOX_SAMPLES readings in mV, or -1
static int
adc_read_mv(void)
{
  int sum = 0;
  for (int i = 0; i < OPENBOX_SAMPLES; i++) {
    int v = 0;
    if (NULL != s_cali) {
      if (ESP_OK != adc_oneshot_get_calibrated_result(s_adc, s_cali, s_chan, &v)) {
        return -1;
      }
    }
    else {
      int raw = 0;
      if (ESP_OK != adc_oneshot_read(s_adc, s_chan, &raw)) {
        return -1;
      }
      v = raw * 2500 / 4095; // Rough, without calibration
    }
    sum += v;
  }
  return sum / OPENBOX_SAMPLES;
}

///////////////////////////////////////////////////////////////////////////////
// Events
//

static void
send_alarm(bool open)
{
  uint8_t data[3] = { g_persistent.obAlarmByte, g_persistent.obZone, g_persistent.obSubzone };

  vscp_event_t ev;
  memset(&ev, 0, sizeof(ev));
  ev.head       = OPENBOX_HEAD;
  ev.vscp_class = VSCP_CLASS1_ALARM;
  ev.vscp_type  = open ? VSCP_TYPE_ALARM_ALARM : VSCP_TYPE_ALARM_RESET;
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
  ev.sizeData = sizeof(data);
  ev.pdata    = data;

  dispatch_event_to_transports(&ev);
  ESP_LOGW(TAG, "Box %s: %s sent", open ? "opened" : "closed", open ? "Alarm" : "Alarm reset");
}

///////////////////////////////////////////////////////////////////////////////
// Task
//

static void
openbox_task(void *pvParameters)
{
  openbox_filter_t filt = { 0 };
  bool alarm_raised     = false;
  int cfg_gpio          = -1;
  char err[64];

  (void) pvParameters;

  for (;;) {
    if (!g_persistent.obEnable) {
      if (NULL != s_adc) {
        adc_close();
      }
      memset(&filt, 0, sizeof(filt));
      alarm_raised = false;
      cfg_gpio     = -1;
      set_status(OPENBOX_UNKNOWN, -1, "");
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    // A new pin starts from scratch
    if (g_persistent.obGpio != cfg_gpio) {
      cfg_gpio = g_persistent.obGpio;
      memset(&filt, 0, sizeof(filt));
      if (!adc_open(cfg_gpio, err, sizeof(err))) {
        ESP_LOGE(TAG, "%s", err);
        set_status(OPENBOX_UNKNOWN, -1, err);
      }
    }
    if (NULL == s_adc) {
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    int mv = adc_read_mv();
    if (mv < 0) {
      set_status(OPENBOX_UNKNOWN, -1, "ADC read failed");
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    openbox_state_t change = openbox_filter(&filt, mv, g_persistent.obNullMv, g_persistent.obThresholdMv);
    if ((OPENBOX_OPEN == change) && !alarm_raised) {
      send_alarm(true);
      alarm_raised = true;
    }
    else if ((OPENBOX_CLOSED == change) && alarm_raised) {
      send_alarm(false);
      alarm_raised = false;
    }
    set_status(filt.state, mv, "");

    vTaskDelay(pdMS_TO_TICKS(OPENBOX_SAMPLE_MS));
  }
}

esp_err_t
openbox_start(void)
{
  s_mutex = xSemaphoreCreateMutex();
  if (NULL == s_mutex) {
    return ESP_ERR_NO_MEM;
  }
  if (pdPASS != xTaskCreate(openbox_task, "openbox", OPENBOX_TASK_STACK, NULL, 4, NULL)) {
    return ESP_FAIL;
  }
  return ESP_OK;
}

openbox_state_t
openbox_status(int *mv, char *err, size_t err_size)
{
  openbox_state_t st = OPENBOX_UNKNOWN;
  if (NULL == s_mutex) {
    if (NULL != mv) {
      *mv = -1;
    }
    if ((NULL != err) && err_size) {
      err[0] = '\0';
    }
    return st;
  }
  xSemaphoreTake(s_mutex, portMAX_DELAY);
  st = s_state;
  if (NULL != mv) {
    *mv = s_mv;
  }
  if ((NULL != err) && err_size) {
    strlcpy(err, s_err, err_size);
  }
  xSemaphoreGive(s_mutex);
  return st;
}

#endif // OPENBOX_HOST_TEST
