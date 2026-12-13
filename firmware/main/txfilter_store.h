#ifndef VSCP_TXFILTER_STORE_H
#define VSCP_TXFILTER_STORE_H

#include <esp_err.h>
#include "txfilter.h"

esp_err_t txfilter_init(void);
esp_err_t txfilter_save(const char *json, char *error, size_t error_size);
esp_err_t txfilter_get_json(char **json);
bool txfilter_allow(txfilter_interface_t interface, const vscp_event_t *event);
bool txfilter_allow_ex(txfilter_interface_t interface, const vscp_event_ex_t *event);

#endif
