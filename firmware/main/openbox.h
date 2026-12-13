/*
  File: openbox.h

  VSCP Smart meter i/f (VSCP-SMP1)

  Open box alert. A linear Hall sensor (SS49E, board rev D: U3 on GPIO3)
  sees a magnet in the lid. The node reads the sensor on an ADC1 pin and
  compares how far the voltage is from the sensor's no-magnet level:

    - far from it (magnet close): the box is closed
    - close to it (magnet gone):  the box is open

  So it doesn't matter which pole of the magnet faces the sensor. When the
  box opens the node sends CLASS1.ALARM, Alarm occurred (type 2); when it
  closes again, Alarm reset (type 13). Data: alarm byte, zone, subzone. One
  Alarm reset follows each Alarm. A box that is open at startup sends an
  Alarm; one that is closed sends nothing.

  Settings are in g_persistent (Configuration -> Open box).

  This file is part of the VSCP (https://www.vscp.org)

  The MIT License (MIT)
  Copyright (C) 2025-2026 Ake Hedman, the VSCP project <info@vscp.org>
*/

#ifndef __VSCP_OPENBOX_H__
#define __VSCP_OPENBOX_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <esp_err.h>

#define OPENBOX_SAMPLE_MS  200 // Time between readings
#define OPENBOX_DEBOUNCE   5   // Readings in a row before the state changes (1 s)
#define OPENBOX_HYST_MV    20  // Hysteresis around the threshold, mV at the ADC

typedef enum {
  OPENBOX_UNKNOWN = 0, // Not enabled, or not read yet
  OPENBOX_CLOSED,
  OPENBOX_OPEN,
} openbox_state_t;

/*
  Debouncing state machine, kept apart from the hardware so it can be tested.
*/
typedef struct {
  openbox_state_t state;     // Debounced state
  openbox_state_t candidate; // State the readings point to
  int count;                 // Readings in a row for candidate
} openbox_filter_t;

/**
 * @brief Feed one reading to the filter
 *
 * @param f Filter, zeroed before the first reading
 * @param mv Reading in mV at the ADC
 * @param null_mv The sensor's no-magnet level in mV at the ADC
 * @param threshold_mv Box counts as open when the reading is closer than
 *        this to null_mv (with OPENBOX_HYST_MV hysteresis)
 * @return The new debounced state if it changed, otherwise OPENBOX_UNKNOWN
 */
openbox_state_t
openbox_filter(openbox_filter_t *f, int mv, int null_mv, int threshold_mv);

/**
 * @brief Start the open box task (idle until enabled in the settings)
 */
esp_err_t
openbox_start(void);

/**
 * @brief Present state, for the web pages
 *
 * @param mv Receives the last reading in mV at the ADC, -1 if none
 * @param err Receives a problem description ("" if none), may be NULL
 * @param err_size Size of err
 * @return The debounced state
 */
openbox_state_t
openbox_status(int *mv, char *err, size_t err_size);

/**
 * @brief Text for a state: "unknown", "closed" or "open"
 */
const char *
openbox_state_str(openbox_state_t state);

#endif
