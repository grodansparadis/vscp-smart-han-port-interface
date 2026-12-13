#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <nvs.h>
#include "txfilter_store.h"

#define ZERO "00:00:00:00:00:00:00:00:00:00:00:00:00:00:00:00"
#define RULE "{\"filter\":[0,10,6,\"" ZERO "\"],\"mask\":[0,65535,65535,\"" ZERO "\"]}"

static char stored[TXFILTER_JSON_MAX + 1];
static char pending[TXFILTER_JSON_MAX + 1];
static size_t stored_size, pending_size;
static bool fail_commit;

const char *esp_err_to_name(esp_err_t error) { (void) error; return "test error"; }
esp_err_t nvs_open(const char *name, int mode, nvs_handle_t *handle)
{
  (void) name; (void) mode; *handle = 1; return ESP_OK;
}
void nvs_close(nvs_handle_t handle) { (void) handle; }
esp_err_t nvs_get_blob(nvs_handle_t handle, const char *key, void *out, size_t *size)
{
  (void) handle; (void) key;
  if (!stored_size) return ESP_ERR_NVS_NOT_FOUND;
  if (out) {
    if (*size < stored_size) return ESP_ERR_INVALID_SIZE;
    memcpy(out, stored, stored_size);
  }
  *size = stored_size;
  return ESP_OK;
}
esp_err_t nvs_set_blob(nvs_handle_t handle, const char *key, const void *value, size_t size)
{
  (void) handle; (void) key;
  if (size > sizeof(pending)) return ESP_ERR_INVALID_SIZE;
  memcpy(pending, value, size);
  pending_size = size;
  return ESP_OK;
}
esp_err_t nvs_commit(nvs_handle_t handle)
{
  (void) handle;
  if (fail_commit) return ESP_FAIL;
  memcpy(stored, pending, pending_size);
  stored_size = pending_size;
  return ESP_OK;
}

int
main(void)
{
  vscp_event_t event = { .vscp_class = 10, .vscp_type = 6 };
  char error[160];
  assert(txfilter_init() == ESP_OK);
  assert(txfilter_allow(TXFILTER_UDP, &event));

  char json[TXFILTER_JSON_MAX + 1] = "{";
  const char *names[] = { "udp", "multicast", "ws1", "ws2" };
  for (size_t i = 0; i < TXFILTER_INTERFACES; i++) {
    strcat(json, i ? ",\"" : "\"");
    strcat(json, names[i]);
    strcat(json, "\":[");
    for (int j = 0; j < TXFILTER_MAX_RULES; j++) strcat(json, j ? "," RULE : RULE);
    strcat(json, "]");
  }
  strcat(json, "}");
  assert(strlen(json) > 4000 && strlen(json) <= TXFILTER_JSON_MAX);
  assert(txfilter_save(json, error, sizeof(error)) == ESP_OK);
  char *saved = NULL;
  assert(txfilter_get_json(&saved) == ESP_OK);
  assert(!strcmp(saved, json));
  free(saved);
  event.vscp_type = 7;
  for (int i = 0; i < TXFILTER_INTERFACES; i++) assert(!txfilter_allow(i, &event));
  assert(txfilter_init() == ESP_OK);
  assert(!txfilter_allow(TXFILTER_MULTICAST, &event));

  const char *clear = "{\"udp\":[],\"multicast\":[],\"ws1\":[],\"ws2\":[]}";
  fail_commit = true;
  assert(txfilter_save(clear, error, sizeof(error)) == ESP_FAIL);
  assert(error[0] && !txfilter_allow(TXFILTER_UDP, &event));
  fail_commit = false;
  assert(txfilter_save("{\"udp\":[]}", error, sizeof(error)) == ESP_ERR_INVALID_ARG);
  assert(!txfilter_allow(TXFILTER_UDP, &event));
  assert(txfilter_save(clear, error, sizeof(error)) == ESP_OK);
  assert(txfilter_allow(TXFILTER_UDP, &event));
  assert(txfilter_init() == ESP_OK && txfilter_allow(TXFILTER_UDP, &event));
  stored[stored_size - 1] = 'x';
  assert(txfilter_init() == ESP_ERR_INVALID_SIZE);
  puts("txfilter storage tests passed");
  return 0;
}
