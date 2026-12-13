/*
  File: p1sim.h

  VSCP P1 meter simulator

  Generates HAN/P1 telegrams that look like those of a real electricity
  meter: a household load that changes over the day, appliances switching on
  and off, optional solar production, voltages around 230 V, energy totals
  that follow the power, and a valid CRC16.

  Two profiles:
    P1SIM_PROFILE_SE  Swedish HAN port (Branschrekommendation v2.0), as sent
                      by for example a Sagemcom T211: 1-0:1.8.0 totals, per
                      phase active and reactive power, voltage and current
    P1SIM_PROFILE_NL  Dutch DSMR 5.0.2: per tariff energy (1.8.1/1.8.2),
                      tariff indicator, power failure counters and a gas meter
                      on M-Bus channel 1

  No dynamic memory, no ESP-IDF dependencies (host testable).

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

#ifndef __VSCP_P1SIM_H__
#define __VSCP_P1SIM_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

#define P1SIM_TELEGRAM_MAX 2048
#define P1SIM_PHASES       3
#define P1SIM_APPLIANCES   8

typedef enum { P1SIM_PROFILE_SE = 0, P1SIM_PROFILE_NL = 1 } p1sim_profile_t;

typedef struct {
  const char *name;
  float kw;         // Power when on
  uint8_t phase;    // 0-2, or 3 for all three phases
  uint16_t min_s;   // Shortest on time
  uint16_t max_s;   // Longest on time
  float per_hour;   // Average number of starts per hour
} p1sim_appliance_t;

typedef struct {
  p1sim_profile_t profile;
  char header[48];  // Meter identification after '/', e.g. "ELL5\253833635_A"
  char equipment_id[48]; // Equipment identifier (NL: 0-0:96.1.1, hex encoded)
  bool solar;       // Simulate solar panels (export at daytime)
  float solar_kwp;  // Solar peak power (kW)
  uint32_t seed;    // Random seed

  // State
  uint32_t rnd;
  time_t now;       // Meter time (local time, UTC + offset)
  double e_imp;     // Energy imported, kWh (SE 1.8.0 / NL 1.8.1 + 1.8.2)
  double e_exp;     // Energy exported, kWh
  double e_imp_t[2]; // NL: import per tariff (1 = low, 2 = normal), kWh
  double e_exp_t[2]; // NL: export per tariff, kWh
  double q_imp;     // Reactive energy import, kvarh (SE 3.8.0)
  double q_exp;     // Reactive energy export, kvarh (SE 4.8.0)
  double gas;       // NL: gas meter, m3
  time_t gas_time;  // NL: time of the last gas reading (every 5 min)
  double gas_reported;
  float base[P1SIM_PHASES];    // Background load per phase, kW (slow random walk)
  float volt[P1SIM_PHASES];    // Voltage per phase, V
  float p[P1SIM_PHASES];       // Net active power per phase, kW (+ import, - export)
  float q[P1SIM_PHASES];       // Net reactive power per phase, kvar (+ Q+, - Q-)
  float amp[P1SIM_PHASES];     // Current per phase, A
  uint32_t on_left[P1SIM_APPLIANCES]; // Seconds an appliance stays on, 0 = off
  float cloud;                 // Cloud cover 0-1 (slow random walk)
  uint32_t power_failures;     // NL: 0-0:96.7.21
  uint32_t long_failures;      // NL: 0-0:96.7.9
  uint32_t telegrams;          // Telegrams made
} p1sim_t;

/*!
  Set up the simulator.
  @param start Meter time to start at (local time, as seconds since 1970)
  @param e_imp_kwh Energy import total to start at
*/
void
p1sim_init(p1sim_t *s, p1sim_profile_t profile, uint32_t seed, time_t start, double e_imp_kwh);

/*!
  Advance the simulation by dt seconds (power, voltages, energy totals).
*/
void
p1sim_step(p1sim_t *s, uint32_t dt);

/*!
  Write a complete telegram, from '/' to the CRC and CR LF, into buf.
  @param bad_crc Write a wrong CRC (to test the reader)
  @return Length of the telegram, 0 if buf is too small
*/
size_t
p1sim_telegram(p1sim_t *s, char *buf, size_t size, bool bad_crc);

/*!
  Total net active power, kW (+ import, - export)
*/
float
p1sim_total_kw(const p1sim_t *s);

/*!
  CRC16/ARC (poly 0xA001, init 0) as used by DSMR
*/
uint16_t
p1sim_crc16(const char *data, size_t len);

#endif
