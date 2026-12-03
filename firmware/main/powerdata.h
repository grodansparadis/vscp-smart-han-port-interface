/*
  File: powerdata.h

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

#ifndef __VSCP_POWERDATA_H__
#define __VSCP_POWERDATA_H__

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "energyhist.h"

/*!
  Meter channels. The numbering follows the Swedish HAN (P1) OBIS list and
  is the same channel index (sensor index) used by the VSCP P1 driver.

  Values are stored in display units: kWh, kVArh, kW, kVAr, V, A.
  The web page depends on this order (see POWER_PAGE_JS in websrv.c).
*/
typedef enum {
  POWER_CH_ENERGY_ACT_IMPORT = 0x00, // 1-0:1.8.0   kWh
  POWER_CH_ENERGY_ACT_EXPORT,        // 1-0:2.8.0   kWh
  POWER_CH_ENERGY_REACT_IMPORT,      // 1-0:3.8.0   kVArh
  POWER_CH_ENERGY_REACT_EXPORT,      // 1-0:4.8.0   kVArh
  POWER_CH_POWER_ACT_IMPORT,         // 1-0:1.7.0   kW
  POWER_CH_POWER_ACT_EXPORT,         // 1-0:2.7.0   kW
  POWER_CH_POWER_REACT_IMPORT,       // 1-0:3.7.0   kVAr
  POWER_CH_POWER_REACT_EXPORT,       // 1-0:4.7.0   kVAr
  POWER_CH_POWER_ACT_IMPORT_L1,      // 1-0:21.7.0  kW
  POWER_CH_POWER_ACT_IMPORT_L2,      // 1-0:41.7.0  kW
  POWER_CH_POWER_ACT_IMPORT_L3,      // 1-0:61.7.0  kW
  POWER_CH_POWER_ACT_EXPORT_L1,      // 1-0:22.7.0  kW
  POWER_CH_POWER_ACT_EXPORT_L2,      // 1-0:42.7.0  kW
  POWER_CH_POWER_ACT_EXPORT_L3,      // 1-0:62.7.0  kW
  POWER_CH_POWER_REACT_IMPORT_L1,    // 1-0:23.7.0  kVAr
  POWER_CH_POWER_REACT_IMPORT_L2,    // 1-0:43.7.0  kVAr
  POWER_CH_POWER_REACT_IMPORT_L3,    // 1-0:63.7.0  kVAr
  POWER_CH_POWER_REACT_EXPORT_L1,    // 1-0:24.7.0  kVAr
  POWER_CH_POWER_REACT_EXPORT_L2,    // 1-0:44.7.0  kVAr
  POWER_CH_POWER_REACT_EXPORT_L3,    // 1-0:64.7.0  kVAr
  POWER_CH_VOLTAGE_L1,               // 1-0:32.7.0  V
  POWER_CH_VOLTAGE_L2,               // 1-0:52.7.0  V
  POWER_CH_VOLTAGE_L3,               // 1-0:72.7.0  V
  POWER_CH_CURRENT_L1,               // 1-0:31.7.0  A
  POWER_CH_CURRENT_L2,               // 1-0:51.7.0  A
  POWER_CH_CURRENT_L3,               // 1-0:71.7.0  A
  POWER_CH_COUNT
} power_channel_t;

/*!
  Initialize the power data store. Safe to call more than once.
*/
void
power_data_init(void);

/*!
  Set one reading. Call from the HAN telegram parser for every value found.
  @param ch Channel
  @param value Value in display units (see power_channel_t)
*/
void
power_data_set(power_channel_t ch, double value);

/*!
  Read one reading.
  @param ch Channel
  @param value Receives the value in display units (see power_channel_t)
  @param age_ms Receives ms since the last committed telegram (may be NULL)
  @return true if the channel has a valid value
*/
bool
power_data_get(power_channel_t ch, double *value, int64_t *age_ms);

/*!
  Mark that a complete telegram has been handled. Updates the telegram
  counter, the time stamp the web page uses to detect stale data and the
  hourly energy history (see power_hourly_to_json).
  @param meter_id Meter identifier from the telegram (0-0:96.1.0), or NULL
*/
void
power_data_commit(const char *meter_id);

/*!
  Mark all readings invalid (meter disconnected, checksum errors, ...).
*/
void
power_data_invalidate(void);

/*!
  Write the current readings as JSON.

  {"ok":true,"seq":12,"age":830,"uptime":123456,"meter":"...","v":[1.2,null,...]}

  ok     - true when at least one telegram has been committed and data is valid
  seq    - telegram counter (increments on each commit)
  age    - ms since last commit (-1 if never)
  uptime - device uptime in ms
  meter  - meter id
  v      - POWER_CH_COUNT values in channel order, null when not available

  @param buf Output buffer
  @param size Size of output buffer
  @return Number of characters written (excluding nul), or -1 if the buffer is
          too small.
*/
int
power_data_to_json(char *buf, size_t size);

/*!
  Number of hours of import energy history kept on the device.
*/
#define POWER_HOURLY_HOURS 24

/*!
  Write the hourly import and export energy history as JSON.

  {"synced":true,"now":1764684000000,"hours":[[1764601200000,0.8123,3600000,0.0,3600000],...]}

  synced - true when the system clock is set (SNTP). Without it no history
           is recorded and "hours" is empty.
  now    - device time, epoch ms
  hours  - [hour start (epoch ms), import (kWh), import covered time (ms),
           export (kWh), export covered time (ms)] for each of the last
           POWER_HOURLY_HOURS hours that has data, oldest first.
           Covered time < 3600000 means a partial hour; 0 means no data.

  History is built in power_data_commit() from changes in
  POWER_CH_ENERGY_ACT_IMPORT/EXPORT and is kept in RAM only (lost on restart).

  @param buf Output buffer (2 KB is enough)
  @param size Size of output buffer
  @return Number of characters written (excluding nul), or -1 if the buffer is
          too small.
*/
int
power_hourly_to_json(char *buf, size_t size);

#endif
