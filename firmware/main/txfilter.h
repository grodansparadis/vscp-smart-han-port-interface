/*
 * Outgoing VSCP interface filters.
 *
 * This file is part of the VSCP project and is distributed under the MIT
 * license.
 */
#ifndef VSCP_TXFILTER_H
#define VSCP_TXFILTER_H

#include <stdbool.h>
#include <stddef.h>
#include <vscp.h>

#define TXFILTER_MAX_RULES 8
#define TXFILTER_JSON_MAX 8192

typedef enum {
  TXFILTER_UDP,
  TXFILTER_MULTICAST,
  TXFILTER_WS1,
  TXFILTER_WS2,
  TXFILTER_INTERFACES
} txfilter_interface_t;

typedef struct {
  size_t count;
  vscpEventFilter rules[TXFILTER_MAX_RULES];
} txfilter_list_t;

typedef struct {
  txfilter_list_t interface[TXFILTER_INTERFACES];
} txfilter_config_t;

bool txfilter_parse(const char *json, txfilter_config_t *config, char *error, size_t error_size);
bool txfilter_match(const txfilter_list_t *list, const vscp_event_t *event);
bool txfilter_match_ex(const txfilter_list_t *list, const vscp_event_ex_t *event);

#endif
