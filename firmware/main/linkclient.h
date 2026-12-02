/*
  File: linkclient.h

  VSCP Smart meter i/f (VSCP-SMP1)

  VSCP tcp/ip link protocol client. Connects to a remote VSCP link server
  (for example the VSCP daemon, port 9598), logs in and sends every event the
  node produces. Optionally fetches events from the server and hands them to
  handle_incoming_event().

  Settings are in g_persistent (enableLinkCli, linkCliHost, linkCliPort,
  linkCliUser, linkCliPw, linkCliRx).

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

#ifndef __VSCP_LINKCLIENT_H__
#define __VSCP_LINKCLIENT_H__

#include <stddef.h>
#include <stdint.h>
#include <esp_err.h>

#include <vscp.h>

#define LINKCLIENT_QUEUE_LEN     20     // Events waiting to be sent
#define LINKCLIENT_TIMEOUT_MS    5000   // Connect and reply timeout
#define LINKCLIENT_KEEPALIVE_MS  30000  // NOOP when idle this long
#define LINKCLIENT_RX_POLL_MS    1000   // How often events are fetched (receive enabled)
#define LINKCLIENT_RX_BATCH      16     // Events fetched per poll
#define LINKCLIENT_RETRY_MIN_MS  5000   // First reconnect delay
#define LINKCLIENT_RETRY_MAX_MS  60000  // Longest reconnect delay

/*!
  Start the client task. Does nothing until enableLinkCli is set.
*/
esp_err_t
linkclient_start(void);

/*!
  Drop the connection and reconnect with the current settings (call after
  the settings have changed).
*/
void
linkclient_restart(void);

/*!
  Status as JSON. Caller frees.

  {"enabled":true,"connected":true,"server":"192.168.1.10:9598","sent":120,
   "received":0,"errors":0,"connects":1,"last-error":""}
*/
char *
linkclient_status_json(void);

/*!
  Write an event in the classic link protocol form
  head,class,type,obid,YYYY-MM-DDTHH:MM:SS,timestamp,GUID,data
  Date and time stamp are left empty when the event has no date.
  @return Length written, or -1 if buf is too small
*/
int
linkclient_format_event(char *buf, size_t size, const vscp_event_t *pev);

/*!
  Parse an event line from a server (the form above). Accepts a date with a
  trailing Z, an empty date, a nanosecond Unix time stamp without date, hex
  or decimal numbers and a trailing comma. The result uses the original
  frame format (date fields + microsecond time stamp).
  @return 0 on success, -1 if the line is not an event. On success the caller
          frees pev->pdata.
*/
int
linkclient_parse_event(vscp_event_t *pev, const char *line);

#endif
