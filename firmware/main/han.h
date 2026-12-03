/*
  File: han.h

  VSCP Smart meter i/f (VSCP-SMP1)

  HAN/P1 port reader. Reads telegrams from the meter (DSMR 5.0.2 / Swedish
  Branschrekommendation v2.0), feeds the power page (powerdata.c) and sends
  VSCP measurement and alarm events.

  The configuration uses the same JSON format as the vscpl2drv-energy-p1
  driver ("items" and "alarms"), with these keys added for the node:

    "serial": {
      "baudrate": 115200, "bits": 8, "parity": "N", "stopbits": 1,
      "rx-gpio": 20,         // GPIO for meter data
      "rx-invert": false,    // true if the data line is not inverted in hardware
      "repeat-gpio": -1,     // Repeater: echo the meter data on this GPIO, -1 = off
      "repeat-invert": false // Invert the repeater output in the UART
    },
    "event-interval": 10     // Seconds between event batches, 0 = every telegram

  Driver keys that have no meaning on the node (serial "port",
  "hwflowctrl", "swflowctrl", "dtr-on-start", "logging", "write", "debug",
  "key-file") are accepted and ignored.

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

#ifndef __VSCP_HAN_H__
#define __VSCP_HAN_H__

#include <stddef.h>
#include <esp_err.h>

#define HAN_NVS_NAMESPACE  "p1"
#define HAN_NVS_KEY        "config"
#define HAN_CONFIG_MAX     8192 // Largest configuration JSON accepted
#define HAN_MAX_ITEMS      48
#define HAN_MAX_ALARMS     16
#define HAN_NO_DATA_MS     60000 // Readings are marked invalid after this long without a telegram

/*!
  Load the configuration (NVS, or the built in default) and start the reader
  task. NVS must be initialized.
*/
esp_err_t
han_start(void);

/*!
  Validate and apply a new configuration and store it in NVS.
  Serial changes take effect at once.
  @param json Configuration JSON
  @param err Receives a description of the first problem found
  @param err_size Size of err
  @return ESP_OK, ESP_ERR_INVALID_ARG if the configuration is not valid, or
          an NVS error
*/
esp_err_t
han_set_config(const char *json, char *err, size_t err_size);

/*!
  Remove the stored configuration and go back to the built in default.
*/
esp_err_t
han_reset_config(void);

/*!
  The active configuration JSON (stored or default). Caller frees.
*/
char *
han_get_config(void);

/*!
  The built in default configuration JSON (static, do not free).
*/
const char *
han_get_default_config(void);

/*!
  Reader status as JSON, including the last telegram. Caller frees.

  {"running":true,"telegrams":12,"nocrc":0,"crc-errors":1,"overflows":0,
   "age":850,"events":312,"input-bytes":10480,"input-telegrams":12,
   "input-hdlc-frames":0,"repeat-gpio":-1,"repeat-invert":false,
   "repeat-bytes":0,"repeat-dropped":0,
   "header":"ELL5\\253833635_A","stored":false,"rx-gpio":20,"baudrate":115200,
   "bits":8,"parity":"N","stopbits":1,"rx-invert":false,
   "guid":"FF:FF:FF:FF:FF:FF:FF:FE:A1:B2:C3:D4:E5:F6:00:00",
   "last-error":"...","telegram":"/ELL5..."}

  input-bytes / input-telegrams count from the last time the UART was set up
  (start or a change of the serial settings). Bytes without telegrams usually
  means wrong polarity (rx-invert) or speed. input-hdlc-frames counts binary
  HDLC frame starts (7E Ax) in the same period: frames without telegrams mean
  the meter sends DLMS/COSEM instead of ASCII P1, which is not supported.
*/
char *
han_status_json(void);

#endif
