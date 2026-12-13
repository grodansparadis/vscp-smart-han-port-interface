/*
  Host test for the P1 meter simulator.

  Generates telegrams with p1sim and feeds them, byte by byte, to the reader's
  own parser (firmware/main/p1parser.c). Checks that every telegram is
  accepted with a valid CRC, that a telegram with a bad CRC is rejected, that
  all lines parse and that the energy totals never go backwards.

  Build and run: "make test" in ../pc, or from the simulator folder:
    cc -std=c11 -D_DEFAULT_SOURCE -Wall -Wextra -O2 -Imain -I../firmware/main \
       test/test_p1sim.c main/p1sim.c ../firmware/main/p1parser.c -lm -o /tmp/test_p1sim
    /tmp/test_p1sim        all checks, prints one telegram of each profile
    /tmp/test_p1sim day    also prints import/export power every 30 minutes
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "p1parser.h"
#include "p1sim.h"

static int s_fail = 0;

#define CHECK(cond, ...)                                                                                       \
  do {                                                                                                         \
    if (!(cond)) {                                                                                             \
      printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                              \
      printf(__VA_ARGS__);                                                                                     \
      printf("\n");                                                                                            \
      s_fail++;                                                                                                \
    }                                                                                                          \
  } while (0)

typedef struct {
  int lines;
  int numbers;
  double imp; // Import total as read back
  double exp;
} readback_t;

static void
on_line(const p1_line_t *l, void *ctx)
{
  readback_t *r = (readback_t *) ctx;
  r->lines++;
  if (l->is_number) {
    r->numbers++;
  }
  if (!strcmp(l->obis, "1-0:1.8.0") || !strcmp(l->obis, "1-0:1.8.1") || !strcmp(l->obis, "1-0:1.8.2")) {
    r->imp += l->number;
  }
  if (!strcmp(l->obis, "1-0:2.8.0") || !strcmp(l->obis, "1-0:2.8.1") || !strcmp(l->obis, "1-0:2.8.2")) {
    r->exp += l->number;
  }
}

static p1_result_t
feed(p1_parser_t *p, const char *t, size_t n)
{
  p1_result_t last = P1_NONE;
  for (size_t i = 0; i < n; i++) {
    p1_result_t r = p1_parser_feed(p, (uint8_t) t[i]);
    if (P1_NONE != r) {
      last = r;
    }
  }
  return last;
}

static void
run_profile(p1sim_profile_t prof, const char *name, bool day)
{
  static p1sim_t sim;
  static p1_parser_t parser;
  static char tg[P1SIM_TELEGRAM_MAX];

  time_t start = 1797076800; // 2026-12-12 12:00:00
  if (day) {
    start = 1786708800; // 2026-08-14 12:00:00, summer with sun
  }
  p1sim_init(&sim, prof, 12345, start, 11349.5);
  p1_parser_init(&parser);

  double last_imp = 0, last_exp = 0;
  int steps       = 3 * 24 * 3600 / 10; // Three days, a telegram every 10 s
  for (int i = 0; i < steps; i++) {
    p1sim_step(&sim, 10);
    size_t n = p1sim_telegram(&sim, tg, sizeof(tg), false);
    CHECK(n > 0, "%s: telegram did not fit", name);

    p1_result_t r = feed(&parser, tg, n);
    CHECK(P1_TELEGRAM == r, "%s: telegram %d not accepted (result %d)", name, i, r);
    if (P1_TELEGRAM != r) {
      printf("%.*s", (int) n, tg);
      break;
    }

    readback_t rb = { 0 };
    char header[48];
    p1_for_each_line(parser.buf, parser.len, on_line, &rb, header, sizeof(header));
    CHECK(!strcmp(header, sim.header), "%s: header \"%s\"", name, header);
    CHECK(rb.lines >= 20, "%s: only %d lines", name, rb.lines);
    CHECK(rb.imp >= last_imp - 0.0005, "%s: import went back %.3f -> %.3f", name, last_imp, rb.imp);
    CHECK(rb.exp >= last_exp - 0.0005, "%s: export went back %.3f -> %.3f", name, last_exp, rb.exp);
    last_imp = rb.imp;
    last_exp = rb.exp;

    for (int ph = 0; ph < P1SIM_PHASES; ph++) {
      CHECK((sim.volt[ph] > 210) && (sim.volt[ph] < 250), "%s: voltage %.1f", name, sim.volt[ph]);
      CHECK(sim.amp[ph] < 63, "%s: current %.1f A", name, sim.amp[ph]);
    }

    if (day && (0 == (i % 180))) {
      struct tm tm;
      gmtime_r(&sim.now, &tm);
      printf("%s %02d:%02d  net %7.3f kW  L1 %6.1f A  import %.3f kWh  export %.3f kWh\n",
             name,
             tm.tm_hour,
             tm.tm_min,
             p1sim_total_kw(&sim),
             sim.amp[0],
             rb.imp,
             rb.exp);
    }
  }

  // A bad CRC must be rejected
  size_t n      = p1sim_telegram(&sim, tg, sizeof(tg), true);
  p1_result_t r = feed(&parser, tg, n);
  CHECK(P1_ERR_CRC == r, "%s: bad CRC not detected (result %d)", name, r);

  // And the reader must pick up again after it
  p1sim_step(&sim, 10);
  n = p1sim_telegram(&sim, tg, sizeof(tg), false);
  r = feed(&parser, tg, n);
  CHECK(P1_TELEGRAM == r, "%s: no recovery after bad CRC", name);

  if (!day) {
    printf("---- %s, %zu bytes ----\n%.*s", name, n, (int) n, tg);
  }
}

int
main(int argc, char **argv)
{
  bool day = (argc > 1) && !strcmp(argv[1], "day");
  run_profile(P1SIM_PROFILE_SE, "SE", day);
  run_profile(P1SIM_PROFILE_NL, "NL", day);
  printf(s_fail ? "%d check(s) FAILED\n" : "All checks passed\n", s_fail);
  return s_fail ? 1 : 0;
}
