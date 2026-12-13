/*
  File: p1sim.c

  VSCP P1 meter simulator: telegram generator. See p1sim.h.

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

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "p1sim.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Household appliances that switch on and off at random. phase 3 = all phases.
static const p1sim_appliance_t s_appliances[P1SIM_APPLIANCES] = {
  { "fridge", 0.12f, 1, 600, 1200, 2.0f },
  { "kettle", 2.0f, 0, 120, 240, 0.4f },
  { "microwave", 1.2f, 1, 60, 300, 0.3f },
  { "dishwasher", 1.8f, 0, 1200, 3600, 0.1f },
  { "washing machine", 1.9f, 2, 900, 2400, 0.1f },
  { "oven", 2.4f, 3, 1200, 3600, 0.1f },
  { "heat pump", 1.5f, 3, 1200, 3600, 0.6f },
  { "EV charger", 11.0f, 3, 3600, 10800, 0.03f },
};

///////////////////////////////////////////////////////////////////////////////
// Random numbers (xorshift32, small and repeatable)
//

static uint32_t
rnd_next(p1sim_t *s)
{
  uint32_t x = s->rnd;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  s->rnd = x;
  return x;
}

// 0 <= r < 1
static float
rnd_unit(p1sim_t *s)
{
  return (float) (rnd_next(s) >> 8) / 16777216.0f;
}

// a <= r < b
static float
rnd_range(p1sim_t *s, float a, float b)
{
  return a + (b - a) * rnd_unit(s);
}

static float
clampf(float v, float lo, float hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

///////////////////////////////////////////////////////////////////////////////
// Time
//

static void
local_tm(const p1sim_t *s, struct tm *tm)
{
  gmtime_r(&s->now, tm); // s->now is already local time
}

// Day of week, 0 = Sunday (Sakamoto). mon 1-12
static int
weekday(int y, int mon, int d)
{
  static const int t[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
  if (mon < 3) {
    y -= 1;
  }
  return (y + y / 4 - y / 100 + y / 400 + t[mon - 1] + d) % 7;
}

// Day of month of the last Sunday in March (mon 2) or October (mon 9), both 31 days
static int
last_sunday(int year, int mon)
{
  return 31 - weekday(year, mon + 1, 31);
}

// Central European summer time (last Sunday of March to last Sunday of October)
static bool
is_summer(const struct tm *tm)
{
  int mon = tm->tm_mon;
  if ((mon < 2) || (mon > 9)) {
    return false;
  }
  if ((mon > 2) && (mon < 9)) {
    return true;
  }
  int ls = last_sunday(tm->tm_year + 1900, mon);
  if (2 == mon) {
    return (tm->tm_mday > ls) || ((tm->tm_mday == ls) && (tm->tm_hour >= 2));
  }
  return (tm->tm_mday < ls) || ((tm->tm_mday == ls) && (tm->tm_hour < 3));
}

// YYMMDDhhmmssX, X = S (summer) or W (winter)
static void
fmt_time(const p1sim_t *s, time_t t, char *out, size_t n)
{
  struct tm tm;
  gmtime_r(&t, &tm);
  snprintf(out,
           n,
           "%02d%02d%02d%02d%02d%02d%c",
           tm.tm_year % 100,
           tm.tm_mon + 1,
           tm.tm_mday,
           tm.tm_hour,
           tm.tm_min,
           tm.tm_sec,
           is_summer(&tm) ? 'S' : 'W');
  (void) s;
}

// Hour of day as a fraction, 0-24
static float
hour_of_day(const p1sim_t *s)
{
  struct tm tm;
  local_tm(s, &tm);
  return (float) tm.tm_hour + (float) tm.tm_min / 60.0f + (float) tm.tm_sec / 3600.0f;
}

// 0 at midwinter (21 December), 1 at midsummer
static float
season(const p1sim_t *s)
{
  struct tm tm;
  local_tm(s, &tm);
  return 0.5f - 0.5f * cosf(2.0f * (float) M_PI * (float) (tm.tm_yday + 10) / 365.0f);
}

// How busy the household is: few starts at night, many in the evening
static float
activity(float h)
{
  if (h < 6.0f) {
    return 0.2f;
  }
  if (h < 9.0f) {
    return 1.6f;
  }
  if (h < 16.0f) {
    return 0.8f;
  }
  if (h < 22.0f) {
    return 1.8f;
  }
  return 0.6f;
}

///////////////////////////////////////////////////////////////////////////////
// p1sim_init
//

void
p1sim_init(p1sim_t *s, p1sim_profile_t profile, uint32_t seed, time_t start, double e_imp_kwh)
{
  memset(s, 0, sizeof(*s));
  s->profile = profile;
  s->seed    = seed;
  s->rnd     = seed ? seed : 0x5eed1234u;
  s->now     = start;

  if (P1SIM_PROFILE_NL == profile) {
    strcpy(s->header, "ISk5\\2MT382-1000");
    strcpy(s->equipment_id, "E0044007154709214");
  }
  else {
    strcpy(s->header, "ELL5\\253833635_A");
    strcpy(s->equipment_id, "");
  }

  s->solar     = true;
  s->solar_kwp = 6.0f;

  s->e_imp      = e_imp_kwh;
  s->e_exp      = e_imp_kwh * 0.12;
  s->e_imp_t[0] = e_imp_kwh * 0.45;
  s->e_imp_t[1] = e_imp_kwh * 0.55;
  s->e_exp_t[0] = s->e_exp * 0.2;
  s->e_exp_t[1] = s->e_exp * 0.8;
  s->q_imp      = e_imp_kwh * 0.016;
  s->q_exp      = e_imp_kwh * 0.1;
  s->gas        = 1000.0 + e_imp_kwh * 0.08;
  s->gas_reported = s->gas;
  s->gas_time   = start - (start % 300);

  for (int i = 0; i < P1SIM_PHASES; i++) {
    s->base[i] = rnd_range(s, 0.08f, 0.3f);
    s->volt[i] = rnd_range(s, 229.0f, 235.0f);
  }
  s->cloud          = rnd_unit(s);
  s->power_failures = 4 + (rnd_next(s) % 6);
  s->long_failures  = 1 + (rnd_next(s) % 3);

  p1sim_step(s, 0);
}

///////////////////////////////////////////////////////////////////////////////
// p1sim_step
//

void
p1sim_step(p1sim_t *s, uint32_t dt)
{
  s->now += dt;
  float h   = hour_of_day(s);
  float act = activity(h);

  // Appliances: running ones count down, the others start at random
  float load[P1SIM_PHASES];
  for (int i = 0; i < P1SIM_PHASES; i++) {
    // Background load drifts slowly, a little higher in the evening
    s->base[i] = clampf(s->base[i] + rnd_range(s, -0.01f, 0.01f) * (float) (dt ? dt : 1), 0.05f, 0.45f);
    load[i]    = s->base[i] * (0.8f + 0.2f * act) * (1.4f - 0.4f * season(s)); // More lighting in winter
  }

  for (int a = 0; a < P1SIM_APPLIANCES; a++) {
    const p1sim_appliance_t *ap = &s_appliances[a];
    if (s->on_left[a] > 0) {
      s->on_left[a] = (s->on_left[a] > dt) ? (s->on_left[a] - dt) : 0;
    }
    else if (dt > 0) {
      // The fridge and the heat pump run day and night
      float rate = ap->per_hour * (((0 == a) || (6 == a)) ? 1.0f : act);
      if (rnd_unit(s) < rate * (float) dt / 3600.0f) {
        s->on_left[a] = ap->min_s + rnd_next(s) % (uint32_t) (ap->max_s - ap->min_s + 1);
      }
    }
    if (s->on_left[a] > 0) {
      float kw = ap->kw * rnd_range(s, 0.97f, 1.03f);
      if (3 == ap->phase) {
        for (int i = 0; i < P1SIM_PHASES; i++) {
          load[i] += kw / 3.0f;
        }
      }
      else {
        load[ap->phase] += kw;
      }
    }
  }

  // Solar: a bell curve from 06 to 18, less when it is cloudy
  float solar = 0.0f;
  if (s->solar) {
    s->cloud = clampf(s->cloud + rnd_range(s, -0.02f, 0.02f) * (float) (dt ? dt : 1) / 10.0f, 0.0f, 1.0f);
    // Shorter days and a lower sun in winter (Nordic latitude)
    float summer = season(s); // 0 midwinter, 1 midsummer
    float half   = 3.5f + 5.0f * summer;  // Half the day length: 3.5 h in December, 8.5 h in June
    if ((h > 12.0f - half) && (h < 12.0f + half)) {
      float x = sinf((float) M_PI * (h - (12.0f - half)) / (2.0f * half));
      solar   = s->solar_kwp * (0.15f + 0.85f * summer) * powf(x, 1.5f) * (1.0f - 0.75f * s->cloud) *
              rnd_range(s, 0.97f, 1.0f);
    }
  }

  // Net power, reactive power, voltage and current per phase
  for (int i = 0; i < P1SIM_PHASES; i++) {
    s->p[i]    = load[i] - solar / 3.0f;
    s->q[i]    = load[i] * rnd_range(s, 0.12f, 0.25f) - solar / 3.0f * 0.05f - 0.08f; // Small capacitive base
    s->volt[i] = clampf(s->volt[i] + rnd_range(s, -0.3f, 0.3f), 226.0f, 238.0f);
    float u    = clampf(s->volt[i] - 0.4f * s->p[i], 216.0f, 244.0f); // Drops under load, rises with export
    s->volt[i] = 0.9f * s->volt[i] + 0.1f * u;
    float va   = sqrtf(s->p[i] * s->p[i] + s->q[i] * s->q[i]);
    s->amp[i]  = va * 1000.0f / s->volt[i];
  }

  // Energy totals follow the net power
  if (dt > 0) {
    float ptot = p1sim_total_kw(s);
    float qtot = s->q[0] + s->q[1] + s->q[2];
    double e   = fabs((double) ptot) * (double) dt / 3600.0;
    double qe  = fabs((double) qtot) * (double) dt / 3600.0;

    struct tm tm;
    local_tm(s, &tm);
    // NL: low tariff (1) at night and at the weekend, else normal (2)
    int t = ((tm.tm_hour >= 23) || (tm.tm_hour < 7) || (0 == tm.tm_wday) || (6 == tm.tm_wday)) ? 0 : 1;

    if (ptot >= 0) {
      s->e_imp += e;
      s->e_imp_t[t] += e;
    }
    else {
      s->e_exp += e;
      s->e_exp_t[t] += e;
    }
    if (qtot >= 0) {
      s->q_imp += qe;
    }
    else {
      s->q_exp += qe;
    }

    // Gas for heating and hot water, reported by the gas meter every 5 minutes
    float gas_m3h = ((h > 6.0f) && (h < 23.0f) ? 0.25f : 0.1f) * rnd_range(s, 0.5f, 1.5f);
    s->gas += (double) gas_m3h * (double) dt / 3600.0;
    if (s->now - s->gas_time >= 300) {
      s->gas_time     = s->now - (s->now % 300);
      s->gas_reported = s->gas;
    }
  }
}

float
p1sim_total_kw(const p1sim_t *s)
{
  return s->p[0] + s->p[1] + s->p[2];
}

///////////////////////////////////////////////////////////////////////////////
// Telegram
//

uint16_t
p1sim_crc16(const char *data, size_t len)
{
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint8_t) data[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

typedef struct {
  char *buf;
  size_t size;
  size_t len;
  bool overflow;
} out_t;

static void
put(out_t *o, const char *fmt, ...)
{
  if (o->overflow) {
    return;
  }
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(o->buf + o->len, o->size - o->len, fmt, ap);
  va_end(ap);
  if ((n < 0) || ((size_t) n >= o->size - o->len)) {
    o->overflow = true;
    return;
  }
  o->len += (size_t) n;
}

static float
pos(float v)
{
  return (v > 0.0f) ? v : 0.0f;
}

static void
telegram_se(p1sim_t *s, out_t *o)
{
  static const int phase_code[P1SIM_PHASES] = { 2, 4, 6 }; // 21.7.0, 41.7.0, 61.7.0 ...
  char ts[64];
  fmt_time(s, s->now, ts, sizeof(ts));
  float ptot = p1sim_total_kw(s);
  float qtot = s->q[0] + s->q[1] + s->q[2];

  put(o, "0-0:1.0.0(%s)\r\n", ts);
  put(o, "1-0:1.8.0(%012.3f*kWh)\r\n", s->e_imp);
  put(o, "1-0:2.8.0(%012.3f*kWh)\r\n", s->e_exp);
  put(o, "1-0:3.8.0(%012.3f*kvarh)\r\n", s->q_imp);
  put(o, "1-0:4.8.0(%012.3f*kvarh)\r\n", s->q_exp);
  put(o, "1-0:1.7.0(%08.3f*kW)\r\n", pos(ptot));
  put(o, "1-0:2.7.0(%08.3f*kW)\r\n", pos(-ptot));
  put(o, "1-0:3.7.0(%08.3f*kvar)\r\n", pos(qtot));
  put(o, "1-0:4.7.0(%08.3f*kvar)\r\n", pos(-qtot));
  for (int i = 0; i < P1SIM_PHASES; i++) {
    put(o, "1-0:%d1.7.0(%08.3f*kW)\r\n", phase_code[i], pos(s->p[i]));
  }
  for (int i = 0; i < P1SIM_PHASES; i++) {
    put(o, "1-0:%d2.7.0(%08.3f*kW)\r\n", phase_code[i], pos(-s->p[i]));
  }
  for (int i = 0; i < P1SIM_PHASES; i++) {
    put(o, "1-0:%d3.7.0(%08.3f*kvar)\r\n", phase_code[i], pos(s->q[i]));
  }
  for (int i = 0; i < P1SIM_PHASES; i++) {
    put(o, "1-0:%d4.7.0(%08.3f*kvar)\r\n", phase_code[i], pos(-s->q[i]));
  }
  put(o, "1-0:32.7.0(%05.1f*V)\r\n", s->volt[0]);
  put(o, "1-0:52.7.0(%05.1f*V)\r\n", s->volt[1]);
  put(o, "1-0:72.7.0(%05.1f*V)\r\n", s->volt[2]);
  put(o, "1-0:31.7.0(%05.1f*A)\r\n", s->amp[0]);
  put(o, "1-0:51.7.0(%05.1f*A)\r\n", s->amp[1]);
  put(o, "1-0:71.7.0(%05.1f*A)\r\n", s->amp[2]);
}

static void
put_hex(out_t *o, const char *text)
{
  for (const char *c = text; *c; c++) {
    put(o, "%02X", (unsigned char) *c);
  }
}

static void
telegram_nl(p1sim_t *s, out_t *o)
{
  static const int phase_code[P1SIM_PHASES] = { 2, 4, 6 };
  char ts[64], gts[64];
  fmt_time(s, s->now, ts, sizeof(ts));
  fmt_time(s, s->gas_time, gts, sizeof(gts));
  float ptot = p1sim_total_kw(s);

  struct tm tm;
  local_tm(s, &tm);
  int tariff = ((tm.tm_hour >= 23) || (tm.tm_hour < 7) || (0 == tm.tm_wday) || (6 == tm.tm_wday)) ? 1 : 2;

  put(o, "1-3:0.2.8(50)\r\n");
  put(o, "0-0:1.0.0(%s)\r\n", ts);
  put(o, "0-0:96.1.1(");
  put_hex(o, s->equipment_id);
  put(o, ")\r\n");
  put(o, "1-0:1.8.1(%010.3f*kWh)\r\n", s->e_imp_t[0]);
  put(o, "1-0:1.8.2(%010.3f*kWh)\r\n", s->e_imp_t[1]);
  put(o, "1-0:2.8.1(%010.3f*kWh)\r\n", s->e_exp_t[0]);
  put(o, "1-0:2.8.2(%010.3f*kWh)\r\n", s->e_exp_t[1]);
  put(o, "0-0:96.14.0(%04d)\r\n", tariff);
  put(o, "1-0:1.7.0(%06.3f*kW)\r\n", pos(ptot));
  put(o, "1-0:2.7.0(%06.3f*kW)\r\n", pos(-ptot));
  put(o, "0-0:96.7.21(%05u)\r\n", (unsigned) s->power_failures);
  put(o, "0-0:96.7.9(%05u)\r\n", (unsigned) s->long_failures);
  {
    // Power failure event log: the last long failure, some weeks ago
    char fts[64];
    fmt_time(s, s->now - 23 * 86400 - 4 * 3600, fts, sizeof(fts));
    put(o, "1-0:99.97.0(1)(0-0:96.7.19)(%s)(0000000240*s)\r\n", fts);
  }
  put(o, "1-0:32.32.0(00002)\r\n1-0:52.32.0(00001)\r\n1-0:72.32.0(00000)\r\n");
  put(o, "1-0:32.36.0(00000)\r\n1-0:52.36.0(00000)\r\n1-0:72.36.0(00000)\r\n");
  put(o, "0-0:96.13.0()\r\n");
  put(o, "1-0:32.7.0(%05.1f*V)\r\n", s->volt[0]);
  put(o, "1-0:52.7.0(%05.1f*V)\r\n", s->volt[1]);
  put(o, "1-0:72.7.0(%05.1f*V)\r\n", s->volt[2]);
  put(o, "1-0:31.7.0(%03d*A)\r\n", (int) lroundf(s->amp[0]));
  put(o, "1-0:51.7.0(%03d*A)\r\n", (int) lroundf(s->amp[1]));
  put(o, "1-0:71.7.0(%03d*A)\r\n", (int) lroundf(s->amp[2]));
  for (int i = 0; i < P1SIM_PHASES; i++) {
    put(o, "1-0:%d1.7.0(%06.3f*kW)\r\n", phase_code[i], pos(s->p[i]));
  }
  for (int i = 0; i < P1SIM_PHASES; i++) {
    put(o, "1-0:%d2.7.0(%06.3f*kW)\r\n", phase_code[i], pos(-s->p[i]));
  }
  put(o, "0-1:24.1.0(003)\r\n");
  put(o, "0-1:96.1.0(");
  put_hex(o, "G0059003561230518");
  put(o, ")\r\n");
  put(o, "0-1:24.2.1(%s)(%09.3f*m3)\r\n", gts, s->gas_reported);
}

size_t
p1sim_telegram(p1sim_t *s, char *buf, size_t size, bool bad_crc)
{
  out_t o = { .buf = buf, .size = size, .len = 0, .overflow = false };
  if (size < 16) {
    return 0;
  }

  put(&o, "/%s\r\n\r\n", s->header);
  if (P1SIM_PROFILE_NL == s->profile) {
    telegram_nl(s, &o);
  }
  else {
    telegram_se(s, &o);
  }
  put(&o, "!");
  if (o.overflow) {
    return 0;
  }

  uint16_t crc = p1sim_crc16(buf, o.len); // From '/' up to and including '!'
  if (bad_crc) {
    crc ^= 0x5A5A;
  }
  put(&o, "%04X\r\n", crc);
  if (o.overflow) {
    return 0;
  }
  s->telegrams++;
  return o.len;
}
