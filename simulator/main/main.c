/*
  File: main.c

  VSCP P1 meter simulator (ESP32-C3)

  Sends HAN/P1 telegrams on UART1 like a real electricity meter: a household
  load with appliances, optional solar production, voltages, currents and
  energy totals that follow the power, and a valid CRC16. See README.md for
  the wiring to a P1 reader (RJ12) and p1sim.h for the profiles.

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

#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_log.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "p1sim.h"

#define TAG "p1sim"

#define SIM_UART   UART_NUM_1
#define SIM_TX_BUF (P1SIM_TELEGRAM_MAX * 2)

static p1sim_t s_sim;
static char s_telegram[P1SIM_TELEGRAM_MAX];

// "YYYY-MM-DD hh:mm:ss" to seconds since 1970 (taken as local meter time)
static bool
parse_time(const char *str, time_t *out)
{
  int y, mo, d, h, mi, s;
  if (6 != sscanf(str, "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &s)) {
    return false;
  }
  // Days since 1970-01-01 (proleptic Gregorian)
  int yy       = y - (mo <= 2);
  int era      = yy / 400;
  int yoe      = yy - era * 400;
  int doy      = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int doe      = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  long days    = (long) era * 146097 + doe - 719468;
  *out         = (time_t) days * 86400 + h * 3600 + mi * 60 + s;
  return true;
}

// Build time, from __DATE__ ("Dec 13 2026") and __TIME__ ("21:20:53")
static time_t
build_time(void)
{
  static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
  char mon[4]                = { 0 };
  int d = 1, y = 2026, h = 12, mi = 0, s = 0;
  sscanf(__DATE__, "%3s %d %d", mon, &d, &y);
  sscanf(__TIME__, "%d:%d:%d", &h, &mi, &s);
  const char *p = strstr(months, mon);
  int mo        = p ? (int) (p - months) / 3 + 1 : 1;
  char buf[32];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d", y, mo, d, h, mi, s);
  time_t t = 0;
  parse_time(buf, &t);
  return t;
}

static void
uart_setup(void)
{
  uart_config_t uc = {
    .baud_rate  = CONFIG_SIM_BAUD,
#ifdef CONFIG_SIM_FORMAT_7E1
    .data_bits = UART_DATA_7_BITS,
    .parity    = UART_PARITY_EVEN,
#else
    .data_bits = UART_DATA_8_BITS,
    .parity    = UART_PARITY_DISABLE,
#endif
    .stop_bits  = UART_STOP_BITS_1,
    .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    .source_clk = UART_SCLK_DEFAULT,
  };
  ESP_ERROR_CHECK(uart_driver_install(SIM_UART, 256, SIM_TX_BUF, 0, NULL, 0));
  ESP_ERROR_CHECK(uart_param_config(SIM_UART, &uc));
  ESP_ERROR_CHECK(
    uart_set_pin(SIM_UART, CONFIG_SIM_TX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
#ifdef CONFIG_SIM_TX_INVERT
  ESP_ERROR_CHECK(uart_set_line_inverse(SIM_UART, UART_SIGNAL_TXD_INV));
#endif
}

static void
gpio_setup(void)
{
#if CONFIG_SIM_REQ_GPIO >= 0
  gpio_config_t req = {
    .pin_bit_mask = 1ULL << CONFIG_SIM_REQ_GPIO,
    .mode         = GPIO_MODE_INPUT,
    .pull_down_en = GPIO_PULLDOWN_ENABLE, // No reader connected = no request
    .pull_up_en   = GPIO_PULLUP_DISABLE,
    .intr_type    = GPIO_INTR_DISABLE,
  };
  ESP_ERROR_CHECK(gpio_config(&req));
#endif
#if CONFIG_SIM_LED_GPIO >= 0
  gpio_config_t led = {
    .pin_bit_mask = 1ULL << CONFIG_SIM_LED_GPIO,
    .mode         = GPIO_MODE_OUTPUT,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .pull_up_en   = GPIO_PULLUP_DISABLE,
    .intr_type    = GPIO_INTR_DISABLE,
  };
  ESP_ERROR_CHECK(gpio_config(&led));
#endif
}

static void
led(bool on)
{
#if CONFIG_SIM_LED_GPIO >= 0
#ifdef CONFIG_SIM_LED_ACTIVE_LOW
  gpio_set_level(CONFIG_SIM_LED_GPIO, on ? 0 : 1);
#else
  gpio_set_level(CONFIG_SIM_LED_GPIO, on ? 1 : 0);
#endif
#else
  (void) on;
#endif
}

static bool
data_requested(void)
{
#if CONFIG_SIM_REQ_GPIO >= 0
  return 1 == gpio_get_level(CONFIG_SIM_REQ_GPIO);
#else
  return true;
#endif
}

void
app_main(void)
{
  gpio_setup();
  led(false);
  uart_setup();

  time_t start = build_time();
  if (('\0' != CONFIG_SIM_START_TIME[0]) && !parse_time(CONFIG_SIM_START_TIME, &start)) {
    ESP_LOGW(TAG, "SIM_START_TIME \"%s\" is not YYYY-MM-DD hh:mm:ss, using the build time", CONFIG_SIM_START_TIME);
  }

  uint32_t seed = (CONFIG_SIM_SEED != 0) ? (uint32_t) CONFIG_SIM_SEED : esp_random();
#ifdef CONFIG_SIM_PROFILE_NL
  p1sim_profile_t profile = P1SIM_PROFILE_NL;
#else
  p1sim_profile_t profile = P1SIM_PROFILE_SE;
#endif
  p1sim_init(&s_sim, profile, seed, start, (double) CONFIG_SIM_START_KWH);
  if ('\0' != CONFIG_SIM_HEADER[0]) {
    strncpy(s_sim.header, CONFIG_SIM_HEADER, sizeof(s_sim.header) - 1);
  }
#ifdef CONFIG_SIM_SOLAR
  s_sim.solar     = true;
  s_sim.solar_kwp = (float) CONFIG_SIM_SOLAR_W / 1000.0f;
#else
  s_sim.solar = false;
#endif

  ESP_LOGI(TAG,
           "P1 meter simulator: %s profile, \"/%s\", every %d s, %d baud %s on GPIO%d%s",
           (P1SIM_PROFILE_NL == profile) ? "NL DSMR 5.0.2" : "SE HAN",
           s_sim.header,
           CONFIG_SIM_INTERVAL_S,
           CONFIG_SIM_BAUD,
#ifdef CONFIG_SIM_FORMAT_7E1
           "7E1",
#else
           "8N1",
#endif
           CONFIG_SIM_TX_GPIO,
#ifdef CONFIG_SIM_TX_INVERT
           " (inverted)"
#else
           ""
#endif
  );
#if CONFIG_SIM_REQ_GPIO >= 0
  ESP_LOGI(TAG, "Sending only while data request (GPIO%d) is high", CONFIG_SIM_REQ_GPIO);
#endif

  TickType_t wake = xTaskGetTickCount();
  bool was_req    = true;
  while (true) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(CONFIG_SIM_INTERVAL_S * 1000));
    p1sim_step(&s_sim, CONFIG_SIM_INTERVAL_S); // The meter keeps measuring without a request

    bool req = data_requested();
    if (req != was_req) {
      ESP_LOGI(TAG, "Data request %s", req ? "on: sending" : "off: not sending");
      was_req = req;
    }
    if (!req) {
      continue;
    }

    bool bad_crc = (int) (esp_random() % 100) < (int) CONFIG_SIM_BAD_CRC_PERCENT;
    size_t n     = p1sim_telegram(&s_sim, s_telegram, sizeof(s_telegram), bad_crc);
    if (0 == n) {
      ESP_LOGE(TAG, "Telegram did not fit in %d bytes", (int) sizeof(s_telegram));
      continue;
    }

    led(true);
    uart_write_bytes(SIM_UART, s_telegram, n);
    uart_wait_tx_done(SIM_UART, pdMS_TO_TICKS(1000));
    led(false);

    float kw = p1sim_total_kw(&s_sim);
    ESP_LOGI(TAG,
             "#%lu %u bytes%s  %s %.3f kW  L1 %.1f A %.1f V  import %.3f kWh  export %.3f kWh",
             (unsigned long) s_sim.telegrams,
             (unsigned) n,
             bad_crc ? " (bad CRC)" : "",
             (kw >= 0) ? "import" : "export",
             (double) ((kw >= 0) ? kw : -kw),
             (double) s_sim.amp[0],
             (double) s_sim.volt[0],
             s_sim.e_imp,
             s_sim.e_exp);
#ifdef CONFIG_SIM_ECHO
    printf("%.*s", (int) n, s_telegram);
#endif
  }
}
