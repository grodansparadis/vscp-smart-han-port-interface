#include "txfilter_store.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <freertos/FreeRTOS.h>
#include <nvs.h>
#include <esp_log.h>

static const char *TAG = "txfilter";
static const char default_json[] = "{\"udp\":[],\"multicast\":[],\"ws1\":[],\"ws2\":[]}";
static portMUX_TYPE filter_lock = portMUX_INITIALIZER_UNLOCKED;
static txfilter_config_t active;

esp_err_t
txfilter_get_json(char **json)
{
  if (!json) {
    return ESP_ERR_INVALID_ARG;
  }
  *json = NULL;
  nvs_handle_t handle;
  esp_err_t rv = nvs_open("config", NVS_READONLY, &handle);
  if (rv != ESP_OK) {
    return rv;
  }
  size_t size = 0;
  rv = nvs_get_blob(handle, "txfilters", NULL, &size);
  if (rv == ESP_ERR_NVS_NOT_FOUND) {
    *json = strdup(default_json);
    rv = *json ? ESP_OK : ESP_ERR_NO_MEM;
  }
  else if (rv == ESP_OK) {
    if (!size || size > TXFILTER_JSON_MAX + 1) {
      rv = ESP_ERR_INVALID_SIZE;
    }
    else if (!(*json = malloc(size))) {
      rv = ESP_ERR_NO_MEM;
    }
    else {
      rv = nvs_get_blob(handle, "txfilters", *json, &size);
      if (rv == ESP_OK && ((*json)[size - 1] != '\0' || strlen(*json) != size - 1)) {
        rv = ESP_ERR_INVALID_SIZE;
      }
      if (rv != ESP_OK) {
        free(*json);
        *json = NULL;
      }
    }
  }
  nvs_close(handle);
  return rv;
}

esp_err_t
txfilter_init(void)
{
  char *json = NULL;
  esp_err_t rv = txfilter_get_json(&json);
  if (rv != ESP_OK) {
    ESP_LOGE(TAG, "Failed to read outgoing filters: %s", esp_err_to_name(rv));
    return rv;
  }
  char error[160];
  if (!txfilter_parse(json, &active, error, sizeof(error))) {
    ESP_LOGE(TAG, "Invalid stored outgoing filters: %s", error);
    rv = ESP_ERR_INVALID_ARG;
  }
  free(json);
  return rv;
}

esp_err_t
txfilter_save(const char *json, char *error, size_t error_size)
{
  if (!json || !error || !error_size) {
    return ESP_ERR_INVALID_ARG;
  }
  if (strlen(json) > TXFILTER_JSON_MAX) {
    snprintf(error, error_size, "Configuration is too large");
    return ESP_ERR_INVALID_SIZE;
  }
  txfilter_config_t *next = malloc(sizeof(*next));
  if (!next) {
    snprintf(error, error_size, "Out of memory");
    return ESP_ERR_NO_MEM;
  }
  if (!txfilter_parse(json, next, error, error_size)) {
    free(next);
    return ESP_ERR_INVALID_ARG;
  }
  nvs_handle_t handle;
  esp_err_t rv = nvs_open("config", NVS_READWRITE, &handle);
  if (rv == ESP_OK) {
    rv = nvs_set_blob(handle, "txfilters", json, strlen(json) + 1);
    if (rv == ESP_OK) {
      rv = nvs_commit(handle);
    }
    nvs_close(handle);
  }
  if (rv == ESP_OK) {
    portENTER_CRITICAL(&filter_lock);
    active = *next;
    portEXIT_CRITICAL(&filter_lock);
  }
  else {
    snprintf(error, error_size, "Could not save filters: %s", esp_err_to_name(rv));
  }
  free(next);
  return rv;
}

bool
txfilter_allow(txfilter_interface_t interface, const vscp_event_t *event)
{
  if ((unsigned) interface >= TXFILTER_INTERFACES || !event) {
    return false;
  }
  txfilter_list_t list;
  portENTER_CRITICAL(&filter_lock);
  if (!active.interface[interface].count) {
    portEXIT_CRITICAL(&filter_lock);
    return true;
  }
  list = active.interface[interface];
  portEXIT_CRITICAL(&filter_lock);
  return txfilter_match(&list, event);
}

bool
txfilter_allow_ex(txfilter_interface_t interface, const vscp_event_ex_t *event)
{
  if ((unsigned) interface >= TXFILTER_INTERFACES || !event) {
    return false;
  }
  txfilter_list_t list;
  portENTER_CRITICAL(&filter_lock);
  if (!active.interface[interface].count) {
    portEXIT_CRITICAL(&filter_lock);
    return true;
  }
  list = active.interface[interface];
  portEXIT_CRITICAL(&filter_lock);
  return txfilter_match_ex(&list, event);
}
