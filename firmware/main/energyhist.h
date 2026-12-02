/*
  File: energyhist.h

  VSCP Smart meter i/f (VSCP-SMP1)

  Monthly and yearly energy import and export, kept in NVS so it survives
  restarts.

  For each month the cumulative active import and export registers are
  recorded at the first and at the latest reading seen in that month. Energy
  for a month is the register at the start of the next month (or the latest
  reading) minus the register at the start of the month. Since this uses the meter's own
  register, time the node was offline inside a month is still counted.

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

#ifndef __VSCP_ENERGYHIST_H__
#define __VSCP_ENERGYHIST_H__

#include <stddef.h>
#include <stdint.h>
#include <time.h>

/*!
  Energy direction. Also used as index by the hourly history in powerdata.c.
*/
typedef enum {
  ENERGY_IMPORT = 0, // Active energy import register (1-0:1.8.0)
  ENERGY_EXPORT,     // Active energy export register (1-0:2.8.0)
  ENERGY_DIRS
} energy_dir_t;

/*!
  Number of years kept (current year included). Older years are removed
  from NVS when a new year starts.
*/
#define ENERGY_HIST_YEARS 10

/*!
  NVS namespace used for the history. One blob per year, key "y<year>".
*/
#define ENERGY_HIST_NVS_NAMESPACE "energy"

/*!
  Latest reading is written to NVS at most this often (seconds). A new month
  is always written at once.
*/
#define ENERGY_HIST_SAVE_INTERVAL (6 * 3600)

/*!
  Initialize. Safe to call more than once. NVS must be initialized.
*/
void
energy_hist_init(void);

/*!
  Record a reading of a cumulative active energy register.
  Called from power_data_commit(). Ignored until the clock is set.
  @param now Current time (epoch seconds)
  @param dir Import or export register
  @param kwh Register value in kWh
*/
void
energy_hist_update(time_t now, energy_dir_t dir, double kwh);

/*!
  Buffer size that always fits energy_hist_to_json()
*/
#define ENERGY_HIST_JSON_SIZE (ENERGY_HIST_YEARS * 12 * 48 + 64)

/*!
  Write all months with data as JSON, oldest first.

  {"synced":true,"y":2026,"m":12,"months":[[2026,1,412.345,0,12.5,0],...]}

  synced - true when the clock is set
  y, m   - current local year and month (1-12)
  months - [year, month (1-12), import kWh, import partial (0/1),
           export kWh, export partial (0/1)]
           kWh is null and partial 0 when there is no data for a direction.
           partial: the node did not see the whole month (started late,
           was off across the month change) or the register went
           backwards (meter reset/replaced; usage before and after the
           reset is still added up).

  @param buf Output buffer (ENERGY_HIST_JSON_SIZE bytes is enough)
  @param size Size of output buffer
  @return Number of characters written (excluding nul), or -1 if the buffer is
          too small.
*/
int
energy_hist_to_json(char *buf, size_t size);

#endif
