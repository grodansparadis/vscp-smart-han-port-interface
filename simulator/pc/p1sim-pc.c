/*
  File: p1sim-pc.c

  VSCP P1 meter simulator for a PC (Linux, macOS, WSL)

  Sends the same telegrams as the ESP32-C3 simulator (../main/p1sim.c) on a
  serial port, for example a USB to TTL serial adapter with the open
  collector stage from ../README.md, or prints them on stdout.

  Usage: p1sim-pc [options] [device]
    see usage() or run p1sim-pc -h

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
#include <fcntl.h>
#include <getopt.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "p1sim.h"

static volatile sig_atomic_t s_stop = 0;

static void
on_signal(int sig)
{
  (void) sig;
  s_stop = 1;
}

static void
usage(const char *prog)
{
  fprintf(stderr,
          "P1 meter simulator: sends meter telegrams on a serial port.\n"
          "\n"
          "Usage: %s [options] DEVICE     e.g. /dev/ttyUSB0\n"
          "       %s [options] --stdout   print the telegrams instead\n"
          "\n"
          "  -p, --profile se|nl   Swedish HAN (default) or Dutch DSMR 5.0.2\n"
          "  -i, --interval S      Seconds between telegrams (default 10 for se, 1 for nl)\n"
          "  -b, --baud N          Baud rate (default 115200)\n"
          "  -7, --7e1             7 data bits, even parity (DSMR 2.2, with -b 9600)\n"
          "  -s, --speed N         Simulated seconds per real second (default 1). With\n"
          "                        -s 60 a day passes in 24 minutes\n"
          "  -n, --count N         Stop after N telegrams (default: run until Ctrl+C)\n"
          "  -H, --header TEXT     Meter identification after '/'\n"
          "  -k, --kwh N           Energy import total at start (default 11350)\n"
          "  -S, --solar W         Solar peak power in W, 0 = no solar (default 6000)\n"
          "  -t, --time T          Meter time at start, \"YYYY-MM-DD hh:mm:ss\" (default: now)\n"
          "  -r, --seed N          Random seed (default: new values every run)\n"
          "  -e, --bad-crc PCT     Send PCT %% of the telegrams with a wrong CRC\n"
          "  -c, --cts             Send only while CTS is active (the reader's data\n"
          "                        request, see README.md)\n"
          "  -o, --stdout          Print the telegrams on stdout, no serial port\n"
          "  -v, --verbose         Also print every telegram when sending\n"
          "  -q, --quiet           No status line per telegram\n"
          "  -h, --help            This text\n",
          prog,
          prog);
}

// "YYYY-MM-DD hh:mm:ss" as local meter time, in seconds since 1970
static bool
parse_time(const char *str, time_t *out)
{
  int y, mo, d, h, mi, s;
  if (6 != sscanf(str, "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &s)) {
    return false;
  }
  int yy    = y - (mo <= 2);
  int era   = yy / 400;
  int yoe   = yy - era * 400;
  int doy   = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int doe   = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  long days = (long) era * 146097 + doe - 719468;
  *out      = (time_t) days * 86400 + h * 3600 + mi * 60 + s;
  return true;
}

// Local time now, as the meter shows it (seconds since 1970 + UTC offset)
static time_t
local_now(void)
{
  time_t t = time(NULL);
  struct tm tm;
  localtime_r(&t, &tm);
  return t + tm.tm_gmtoff;
}

static speed_t
baud_const(long baud)
{
  switch (baud) {
    case 1200: return B1200;
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: return 0;
  }
}

static int
open_port(const char *dev, long baud, bool e71)
{
  int fd = open(dev, O_RDWR | O_NOCTTY);
  if (fd < 0) {
    fprintf(stderr, "Cannot open %s: %s\n", dev, strerror(errno));
    return -1;
  }

  struct termios tio;
  if (tcgetattr(fd, &tio) < 0) {
    fprintf(stderr, "%s is not a serial port: %s\n", dev, strerror(errno));
    close(fd);
    return -1;
  }
  cfmakeraw(&tio);
  speed_t sp = baud_const(baud);
  if (0 == sp) {
    fprintf(stderr, "Unsupported baud rate %ld\n", baud);
    close(fd);
    return -1;
  }
  cfsetispeed(&tio, sp);
  cfsetospeed(&tio, sp);
  tio.c_cflag &= ~(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS);
  tio.c_cflag |= CLOCAL | CREAD | (e71 ? (CS7 | PARENB) : CS8);
  if (tcsetattr(fd, TCSANOW, &tio) < 0) {
    fprintf(stderr, "Cannot set up %s: %s\n", dev, strerror(errno));
    close(fd);
    return -1;
  }
  tcflush(fd, TCIOFLUSH);
  return fd;
}

static bool
write_all(int fd, const char *buf, size_t n)
{
  while (n > 0) {
    ssize_t w = write(fd, buf, n);
    if (w < 0) {
      if (EINTR == errno) {
        continue;
      }
      return false;
    }
    buf += w;
    n -= (size_t) w;
  }
  return true;
}

static bool
cts_active(int fd)
{
  int status = 0;
  if (ioctl(fd, TIOCMGET, &status) < 0) {
    return true; // Not supported: always send
  }
  return 0 != (status & TIOCM_CTS);
}

// Sleep until the absolute monotonic time *next (seconds), then move it on
static void
sleep_until(struct timespec *next, double interval)
{
  long ns = (long) (interval * 1e9);
  next->tv_sec += ns / 1000000000L;
  next->tv_nsec += ns % 1000000000L;
  if (next->tv_nsec >= 1000000000L) {
    next->tv_sec++;
    next->tv_nsec -= 1000000000L;
  }
  while ((0 != clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next, NULL)) && !s_stop) {
  }
}

int
main(int argc, char **argv)
{
  static const struct option opts[] = {
    { "profile", required_argument, NULL, 'p' }, { "interval", required_argument, NULL, 'i' },
    { "baud", required_argument, NULL, 'b' },    { "7e1", no_argument, NULL, '7' },
    { "speed", required_argument, NULL, 's' },   { "count", required_argument, NULL, 'n' },
    { "header", required_argument, NULL, 'H' },  { "kwh", required_argument, NULL, 'k' },
    { "solar", required_argument, NULL, 'S' },   { "time", required_argument, NULL, 't' },
    { "seed", required_argument, NULL, 'r' },    { "bad-crc", required_argument, NULL, 'e' },
    { "cts", no_argument, NULL, 'c' },           { "stdout", no_argument, NULL, 'o' },
    { "verbose", no_argument, NULL, 'v' },       { "quiet", no_argument, NULL, 'q' },
    { "help", no_argument, NULL, 'h' },          { NULL, 0, NULL, 0 }
  };

  p1sim_profile_t profile = P1SIM_PROFILE_SE;
  int interval            = 0;
  long baud               = 115200;
  bool e71                = false;
  int speed               = 1;
  long count              = 0;
  const char *header      = NULL;
  double kwh              = 11350;
  long solar_w            = 6000;
  time_t start            = local_now();
  uint32_t seed           = 0;
  int bad_pct             = 0;
  bool use_cts            = false;
  bool to_stdout          = false;
  bool verbose            = false;
  bool quiet              = false;

  int c;
  while (-1 != (c = getopt_long(argc, argv, "p:i:b:7s:n:H:k:S:t:r:e:covqh", opts, NULL))) {
    switch (c) {
      case 'p':
        if (!strcasecmp(optarg, "se")) {
          profile = P1SIM_PROFILE_SE;
        }
        else if (!strcasecmp(optarg, "nl")) {
          profile = P1SIM_PROFILE_NL;
        }
        else {
          fprintf(stderr, "Profile must be se or nl\n");
          return 2;
        }
        break;
      case 'i': interval = atoi(optarg); break;
      case 'b': baud = atol(optarg); break;
      case '7': e71 = true; break;
      case 's': speed = atoi(optarg); break;
      case 'n': count = atol(optarg); break;
      case 'H': header = optarg; break;
      case 'k': kwh = atof(optarg); break;
      case 'S': solar_w = atol(optarg); break;
      case 't':
        if (!parse_time(optarg, &start)) {
          fprintf(stderr, "Time must be \"YYYY-MM-DD hh:mm:ss\"\n");
          return 2;
        }
        break;
      case 'r': seed = (uint32_t) strtoul(optarg, NULL, 0); break;
      case 'e': bad_pct = atoi(optarg); break;
      case 'c': use_cts = true; break;
      case 'o': to_stdout = true; break;
      case 'v': verbose = true; break;
      case 'q': quiet = true; break;
      case 'h': usage(argv[0]); return 0;
      default: usage(argv[0]); return 2;
    }
  }

  if (0 == interval) {
    interval = (P1SIM_PROFILE_NL == profile) ? 1 : 10;
  }
  if ((interval < 1) || (interval > 3600) || (speed < 1) || (speed > 3600) || (bad_pct < 0) || (bad_pct > 100)) {
    fprintf(stderr, "Interval 1-3600, speed 1-3600, bad-crc 0-100\n");
    return 2;
  }

  const char *dev = (optind < argc) ? argv[optind] : NULL;
  if (!to_stdout && (NULL == dev)) {
    usage(argv[0]);
    return 2;
  }

  int fd = -1;
  if (!to_stdout) {
    fd = open_port(dev, baud, e71);
    if (fd < 0) {
      return 1;
    }
  }

  if (0 == seed) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    seed = (uint32_t) (ts.tv_nsec ^ (ts.tv_sec << 10) ^ (uint32_t) getpid());
  }
  srand(seed);

  static p1sim_t sim;
  static char tg[P1SIM_TELEGRAM_MAX];
  p1sim_init(&sim, profile, seed, start, kwh);
  if (NULL != header) {
    snprintf(sim.header, sizeof(sim.header), "%s", header);
  }
  sim.solar     = solar_w > 0;
  sim.solar_kwp = (float) solar_w / 1000.0f;

  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);

  if (!quiet) {
    fprintf(stderr,
            "P1 meter simulator: %s, \"/%s\", every %d s%s, %s%s\n",
            (P1SIM_PROFILE_NL == profile) ? "NL DSMR 5.0.2" : "SE HAN",
            sim.header,
            interval,
            (speed > 1) ? " (sped up)" : "",
            to_stdout ? "stdout" : dev,
            use_cts ? ", only while CTS is active" : "");
  }

  struct timespec next;
  clock_gettime(CLOCK_MONOTONIC, &next);
  double real_interval = (double) interval / (double) speed;
  bool was_req         = true;
  long sent            = 0;

  while (!s_stop) {
    p1sim_step(&sim, (uint32_t) interval);

    bool req = !use_cts || (fd < 0) || cts_active(fd);
    if (req != was_req) {
      if (!quiet) {
        fprintf(stderr, "Data request %s\n", req ? "on: sending" : "off: not sending");
      }
      was_req = req;
    }

    if (req) {
      bool bad = (bad_pct > 0) && ((rand() % 100) < bad_pct);
      size_t n = p1sim_telegram(&sim, tg, sizeof(tg), bad);
      if (0 == n) {
        fprintf(stderr, "Telegram too long\n");
        break;
      }
      if (to_stdout || verbose) {
        fwrite(tg, 1, n, stdout);
        fflush(stdout);
      }
      if ((fd >= 0) && (!write_all(fd, tg, n) || (0 != tcdrain(fd)))) {
        fprintf(stderr, "Write to %s failed: %s\n", dev, strerror(errno));
        break;
      }
      sent++;

      if (!quiet) {
        char ts[32];
        struct tm tm;
        gmtime_r(&sim.now, &tm);
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm);
        float kw = p1sim_total_kw(&sim);
        fprintf(stderr,
                "#%ld %s %zu bytes%s  %s %.3f kW  L1 %.1f A %.1f V  import %.3f kWh  export %.3f kWh\n",
                sent,
                ts,
                n,
                bad ? " (bad CRC)" : "",
                (kw >= 0) ? "import" : "export",
                (kw >= 0) ? kw : -kw,
                sim.amp[0],
                sim.volt[0],
                sim.e_imp,
                sim.e_exp);
      }
      if ((count > 0) && (sent >= count)) {
        break;
      }
    }

    sleep_until(&next, real_interval);
  }

  if (fd >= 0) {
    close(fd);
  }
  return 0;
}
