/*
  File: p1parser.c

  VSCP Smart meter i/f (VSCP-SMP1)

  Streaming parser for HAN/P1 telegrams (DSMR 5.0.2 / Swedish
  Branschrekommendation v2.0). See p1parser.h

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

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "p1parser.h"

///////////////////////////////////////////////////////////////////////////////
// p1_crc16_update
//

uint16_t
p1_crc16_update(uint16_t crc, uint8_t c)
{
  crc ^= c;
  for (int i = 0; i < 8; i++) {
    crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
  }
  return crc;
}

///////////////////////////////////////////////////////////////////////////////
// p1_parser_init
//

void
p1_parser_init(p1_parser_t *p)
{
  memset(p, 0, sizeof(*p));
}

static void
start_telegram(p1_parser_t *p)
{
  p->state  = P1_STATE_DATA;
  p->len    = 0;
  p->buf[0] = '/';
  p->len    = 1;
  p->crc    = p1_crc16_update(0, '/');
  p->ncrc   = 0;
  memset(p->crcstr, 0, sizeof(p->crcstr));
}

///////////////////////////////////////////////////////////////////////////////
// p1_parser_feed
//

p1_result_t
p1_parser_feed(p1_parser_t *p, uint8_t c)
{
  switch (p->state) {

    case P1_STATE_IDLE:
      if ('/' == c) {
        start_telegram(p);
      }
      return P1_NONE;

    case P1_STATE_DATA:
      if ('/' == c) {
        // A new header before '!': the end of the previous telegram was lost
        start_telegram(p);
        return P1_NONE;
      }
      if (p->len >= P1_TELEGRAM_MAX) {
        p->state = P1_STATE_IDLE;
        return P1_ERR_OVERFLOW;
      }
      p->buf[p->len++] = (char) c;
      p->crc           = p1_crc16_update(p->crc, c);
      if ('!' == c) {
        p->buf[p->len] = '\0';
        p->state       = P1_STATE_CRC;
      }
      return P1_NONE;

    case P1_STATE_CRC:
      if (isxdigit(c)) {
        p->crcstr[p->ncrc++] = (char) c;
        if (4 == p->ncrc) {
          p->state     = P1_STATE_IDLE;
          p->crc_meter = (uint16_t) strtoul(p->crcstr, NULL, 16);
          p->crc_calc  = p->crc;
          return (p->crc_meter == p->crc_calc) ? P1_TELEGRAM : P1_ERR_CRC;
        }
        return P1_NONE;
      }
      p->state = P1_STATE_IDLE;
      if ((0 == p->ncrc) && (('\r' == c) || ('\n' == c))) {
        return P1_TELEGRAM_NOCRC; // DSMR < 4, no CRC
      }
      p->crc_meter = 0;
      p->crc_calc  = p->crc;
      if ('/' == c) {
        start_telegram(p);
      }
      return P1_ERR_CRC;
  }

  p->state = P1_STATE_IDLE;
  return P1_NONE;
}

///////////////////////////////////////////////////////////////////////////////
// p1_parse_line
//

static void
copy_trim(char *dst, size_t size, const char *src, size_t len)
{
  while (len && isspace((unsigned char) *src)) {
    src++;
    len--;
  }
  while (len && isspace((unsigned char) src[len - 1])) {
    len--;
  }
  if (len >= size) {
    len = size - 1;
  }
  memcpy(dst, src, len);
  dst[len] = '\0';
}

bool
p1_parse_line(const char *line, size_t len, p1_line_t *out)
{
  memset(out, 0, sizeof(*out));

  // OBIS reference up to the first '('
  const char *open = memchr(line, '(', len);
  if ((NULL == open) || (open == line) || ('/' == line[0]) || ('!' == line[0])) {
    return false;
  }
  copy_trim(out->obis, sizeof(out->obis), line, (size_t) (open - line));
  if (('\0' == out->obis[0]) || (NULL == strchr(out->obis, ':'))) {
    return false;
  }

  // Value: the last (...) group (gas and similar lines carry a time stamp first)
  const char *end    = line + len;
  const char *vstart = NULL;
  const char *vend   = NULL;
  for (const char *q = open; q < end; q++) {
    if ('(' == *q) {
      vstart = q + 1;
      vend   = NULL;
    }
    else if ((')' == *q) && (NULL != vstart)) {
      vend = q;
    }
  }
  if ((NULL == vstart) || (NULL == vend)) {
    return false;
  }

  const char *star = memchr(vstart, '*', (size_t) (vend - vstart));
  if (NULL != star) {
    copy_trim(out->value, sizeof(out->value), vstart, (size_t) (star - vstart));
    copy_trim(out->unit, sizeof(out->unit), star + 1, (size_t) (vend - star - 1));
  }
  else {
    copy_trim(out->value, sizeof(out->value), vstart, (size_t) (vend - vstart));
  }

  // Plain decimal number? (time stamps like 260812210903W and hex ids are not)
  const char *v = out->value;
  if (('-' == *v) || ('+' == *v)) {
    v++;
  }
  bool digits = false, ok = ('\0' != *v);
  for (; *v; v++) {
    if (isdigit((unsigned char) *v)) {
      digits = true;
    }
    else if ('.' != *v) {
      ok = false;
      break;
    }
  }
  if (ok && digits) {
    out->number    = strtod(out->value, NULL);
    out->is_number = true;
  }

  return true;
}

///////////////////////////////////////////////////////////////////////////////
// p1_for_each_line
//

int
p1_for_each_line(const char *telegram,
                 size_t len,
                 void (*cb)(const p1_line_t *line, void *ctx),
                 void *ctx,
                 char *header,
                 size_t header_size)
{
  int count       = 0;
  const char *p   = telegram;
  const char *end = telegram + len;

  if ((NULL != header) && (header_size > 0)) {
    header[0] = '\0';
  }

  while (p < end) {
    const char *eol = p;
    while ((eol < end) && ('\r' != *eol) && ('\n' != *eol)) {
      eol++;
    }

    size_t n = (size_t) (eol - p);
    if (n) {
      if ('/' == *p) {
        if ((NULL != header) && (header_size > 0)) {
          copy_trim(header, header_size, p + 1, n - 1);
        }
      }
      else {
        p1_line_t line;
        if (p1_parse_line(p, n, &line)) {
          count++;
          if (NULL != cb) {
            cb(&line, ctx);
          }
        }
      }
    }

    p = eol;
    while ((p < end) && (('\r' == *p) || ('\n' == *p))) {
      p++;
    }
  }

  return count;
}
