/*
  File: powersense.h

  VSCP Smart meter i/f (VSCP-SMP1)

  Power sensing. Watches the phase currents or voltages (L1, L2, L3) reported
  by the meter and, for each configured rule with "alarm": "over" (default):

    - When the value has been over "over.limit" for "over.time" seconds
      the rule goes to the OVER state and the "over" actions are taken.
    - When it then has been at or under "under.limit" for "under.time"
      seconds the rule goes back to NORMAL and the "under" actions are taken.

  With "alarm": "under" it is the other way round: at or under "under.limit"
  for "under.time" seconds raises the alarm (UNDER state, "under" actions),
  over "over.limit" for "over.time" seconds ends it ("over" actions). An
  under limit of 0 catches a reading of exactly zero, such as the voltage or
  current of a phase whose fuse has blown.

  "under.limit" may be lower than "over.limit" to give hysteresis, but not
  higher. Each
  transition can send a VSCP event of any class/type with fixed data and/or
  write one holding register or coil on a Modbus TCP server. The server (IP
  address, port, unit id) is common for all rules.

  The configuration is JSON, stored in NVS:

  {
    "modbus": { "host": "192.168.1.20", "port": 502, "unit": 1,
                "multiple": false },    // true: function 15/16 instead of 5/6
    "rules": [
      {
        "enable": true,
        "name": "L1 high",
        "phase": "L1",                  // L1, L2, L3, "max" or "min" (highest/lowest of the three)
        "measure": "current",           // "current" (A, default) or "voltage" (V)
        "alarm": "over",                // "over" (default) or "under": the edge that raises the alarm
        "over":  { "limit": 25.0, "time": 10,
                   "event":  { "enable": true, "class": 1, "type": 2, "data": [1, 0, 0],
                               "repeat": 1 },  // Resend every 1 s while over, 0 = once
                   "write":  { "enable": true, "type": "holding", "register": 100, "value": 1 } },
        "under": { "limit": 23.0, "time": 30,
                   "event":  { "enable": true, "class": 1, "type": 13, "data": [1, 0, 0] },
                   "write":  { "enable": true, "type": "holding", "register": 100, "value": 0 } }
      }
    ]
  }

  "repeat" on the event of the edge that raises the alarm resends it every
  that many seconds for as long as the alarm lasts (0 = send once). It stops
  when the rule goes back to NORMAL. "repeat" is ignored on the other edge.

  "write.type" is "holding" (holding register, value -32768..65535) or
  "coil" (value 0 or 1).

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

#ifndef __VSCP_POWERSENSE_H__
#define __VSCP_POWERSENSE_H__

#include <stdbool.h>
#include <stddef.h>
#include <esp_err.h>

#define PSENSE_NVS_NAMESPACE "psense"
#define PSENSE_NVS_KEY       "config"
#define PSENSE_CONFIG_MAX    6144 // Largest configuration JSON accepted
#define PSENSE_MAX_RULES     8
#define PSENSE_MAX_DATA      8    // Event data bytes (Level I size)
#define PSENSE_HOST_MAX      16   // IPv4 address
#define PSENSE_MAX_TIME_S    86400
#define PSENSE_MAX_REPEAT_S  3600

// Modbus register type to write
typedef enum {
  PSENSE_REG_HOLDING = 0, // Holding register: function 6 (or 16)
  PSENSE_REG_COIL    = 1, // Coil: function 5 (or 15)
} psense_reg_type_t;

/*!
  Load the configuration (NVS, or the built in default) and start the
  sensing task. NVS must be initialized.
*/
esp_err_t
psense_start(void);

/*!
  Validate, store and apply a new configuration.
  @param json Configuration JSON
  @param err Receives a description of the first problem found
  @param err_size Size of err
  @return ESP_OK, ESP_ERR_INVALID_ARG if not valid, or an NVS error
*/
esp_err_t
psense_set_config(const char *json, char *err, size_t err_size);

/*!
  The active configuration JSON. Caller frees.
*/
char *
psense_get_config(void);

/*!
  Rule states as JSON. Caller frees.

  {"age":850,"rules":[{"name":"L1 high","enable":true,"phase":"L1","measure":"current",
    "unit":"A","alarm":"over","value":12.3,
    "state":"normal","pending":"over","pending-s":4,"need-s":10,
    "over-count":2,"under-count":1,"repeats":0,"last-ago":1234,
    "modbus":"ok"}]}

  value     - current in A or voltage in V, null when there is no valid reading
  state     - "normal", or "over" / "under" (the "alarm" setting) while in alarm
  pending   - "over" / "under" while a limit is passed but the time has not
              yet run out, else null
  last-ago  - seconds since the last transition, -1 if none
  modbus    - result of the last Modbus write ("" if none)
*/
char *
psense_status_json(void);

/*!
  Write one holding register or coil on a Modbus TCP server (blocking, a few
  seconds at most). Used by the rules and by the web page's test button.
  @param host IP address
  @param port TCP port (502)
  @param unit Unit identifier
  @param type Holding register or coil
  @param multiple Use the write multiple functions (15/16) instead of the
         write single ones (5/6)
  @param reg Register address (0-based protocol address)
  @param value Value to write: -32768..65535 for a holding register, 0/1 for a coil
  @param err Receives a description of the problem
  @param err_size Size of err
  @return ESP_OK on success
*/
esp_err_t
psense_modbus_write(const char *host,
                    int port,
                    int unit,
                    psense_reg_type_t type,
                    bool multiple,
                    int reg,
                    int value,
                    char *err,
                    size_t err_size);

#endif
