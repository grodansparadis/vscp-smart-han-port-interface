/*
  File: p1parser.h

  VSCP Smart meter i/f (VSCP-SMP1)

  Streaming parser for HAN/P1 telegrams as specified by DSMR 5.0.2 and the
  Swedish Branschrekommendation for the HAN port (v2.0), which builds on it.

    /ELL5\253833635_A                    <- header, starts with '/'
                                         <- empty line
    0-0:1.0.0(260812210903W)             <- data lines: OBIS(value[*unit])
    1-0:1.8.0(00113495.929*kWh)
    ...
    !7B87                                <- '!' + CRC16 (4 hex digits)

  The CRC is CRC16/ARC (poly 0xA001, init 0) over every byte from '/' up to
  and including '!'. Telegrams without CRC (DSMR < 4) are accepted when '!'
  is directly followed by CR/LF.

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

#ifndef __VSCP_P1PARSER_H__
#define __VSCP_P1PARSER_H__

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#define P1_TELEGRAM_MAX 2048 // Largest telegram accepted (Swedish meters send ~700 bytes)
#define P1_OBIS_MAX     24   // "1-0:99.99.99*255" + nul
#define P1_VALUE_MAX    96   // Raw value text
#define P1_UNIT_MAX     12   // "kWh", "kvarh", "m3", ...

/*!
  Result of feeding one byte
*/
typedef enum {
  P1_NONE = 0,     // Nothing finished
  P1_TELEGRAM,     // A complete telegram with valid CRC is ready (p1_parser_t.buf)
  P1_TELEGRAM_NOCRC, // A complete telegram without CRC (DSMR < 4) is ready
  P1_ERR_CRC,      // Telegram finished but CRC did not match
  P1_ERR_OVERFLOW, // Telegram larger than P1_TELEGRAM_MAX, dropped
} p1_result_t;

typedef enum { P1_STATE_IDLE = 0, P1_STATE_DATA, P1_STATE_CRC } p1_state_t;

typedef struct {
  p1_state_t state;
  uint16_t crc;     // Running CRC
  char crcstr[5];   // CRC digits received after '!'
  uint8_t ncrc;     // Number of CRC digits received
  size_t len;       // Bytes in buf
  char buf[P1_TELEGRAM_MAX + 1]; // Telegram from '/' up to and including '!', nul terminated
  uint16_t crc_meter; // CRC sent by the meter for the last finished telegram
  uint16_t crc_calc;  // CRC calculated for the last finished telegram
} p1_parser_t;

/*!
  One parsed data line
*/
typedef struct {
  char obis[P1_OBIS_MAX];   // OBIS reference, e.g. "1-0:1.8.0"
  char value[P1_VALUE_MAX]; // Raw text of the last (...) group without unit, e.g. "00113495.929"
  char unit[P1_UNIT_MAX];   // Unit after '*', e.g. "kWh". Empty if none
  double number;            // value as a number (valid if is_number)
  bool is_number;           // value is a plain decimal number
} p1_line_t;

/*!
  Reset the parser to wait for a new telegram
*/
void
p1_parser_init(p1_parser_t *p);

/*!
  Feed one byte from the meter
  @return P1_TELEGRAM when p->buf holds a complete, verified telegram, an
          error code when a telegram was dropped, else P1_NONE
*/
p1_result_t
p1_parser_feed(p1_parser_t *p, uint8_t c);

/*!
  Parse one line of a telegram ("1-0:1.8.0(00113495.929*kWh)").
  @param line Line text (need not be nul terminated)
  @param len Length of line, CR/LF not included
  @param out Result
  @return true if the line is an OBIS data line
*/
bool
p1_parse_line(const char *line, size_t len, p1_line_t *out);

/*!
  Call cb for every data line in a telegram buffer (as in p1_parser_t.buf).
  @param header If not NULL, receives the header text after '/' (meter
                identification), at most header_size - 1 characters
  @return Number of data lines found
*/
int
p1_for_each_line(const char *telegram,
                 size_t len,
                 void (*cb)(const p1_line_t *line, void *ctx),
                 void *ctx,
                 char *header,
                 size_t header_size);

/*!
  CRC16/ARC update as used by DSMR
*/
uint16_t
p1_crc16_update(uint16_t crc, uint8_t c);

#endif
