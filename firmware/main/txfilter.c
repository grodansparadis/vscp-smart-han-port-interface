#include "txfilter.h"

#include <stdio.h>
#include <string.h>

#include <cJSON.h>
#include <vscp-firmware-helper.h>

/* The node's GUID parser accepts both colon-separated and compact hex. */
extern bool node_guid_parse(uint8_t *guid, const char *str);

static const char *const interface_names[TXFILTER_INTERFACES] = { "udp", "multicast", "ws1", "ws2" };

static bool
parse_tuple(const cJSON *tuple, uint8_t *priority, uint16_t *vscp_class, uint16_t *type, uint8_t guid[16])
{
  if (!cJSON_IsArray(tuple) || cJSON_GetArraySize(tuple) != 4) {
    return false;
  }
  const cJSON *p = cJSON_GetArrayItem(tuple, 0);
  const cJSON *c = cJSON_GetArrayItem(tuple, 1);
  const cJSON *t = cJSON_GetArrayItem(tuple, 2);
  const cJSON *g = cJSON_GetArrayItem(tuple, 3);
  if (!cJSON_IsNumber(p) || p->valuedouble < 0 || p->valuedouble > 7 || p->valuedouble != p->valueint ||
      !cJSON_IsNumber(c) || c->valuedouble < 0 || c->valuedouble > 65535 || c->valuedouble != c->valueint ||
      !cJSON_IsNumber(t) || t->valuedouble < 0 || t->valuedouble > 65535 || t->valuedouble != t->valueint ||
      !cJSON_IsString(g) || !node_guid_parse(guid, g->valuestring)) {
    return false;
  }
  *priority   = (uint8_t) p->valueint;
  *vscp_class = (uint16_t) c->valueint;
  *type       = (uint16_t) t->valueint;
  return true;
}

bool
txfilter_parse(const char *json, txfilter_config_t *config, char *error, size_t error_size)
{
  if (!json || !config || !error || !error_size) {
    return false;
  }
  error[0] = '\0';
  memset(config, 0, sizeof(*config));
  cJSON *root = cJSON_ParseWithOpts(json, NULL, 1);
  if (!cJSON_IsObject(root) || cJSON_GetArraySize(root) != TXFILTER_INTERFACES) {
    snprintf(error, error_size, "Expected an object with udp, multicast, ws1 and ws2 arrays");
    cJSON_Delete(root);
    return false;
  }
  for (size_t i = 0; i < TXFILTER_INTERFACES; i++) {
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(root, interface_names[i]);
    if (!cJSON_IsArray(array) || cJSON_GetArraySize(array) > TXFILTER_MAX_RULES) {
      snprintf(error, error_size, "%s must be an array of at most %d rules", interface_names[i], TXFILTER_MAX_RULES);
      cJSON_Delete(root);
      return false;
    }
    txfilter_list_t *list = &config->interface[i];
    list->count = (size_t) cJSON_GetArraySize(array);
    for (size_t j = 0; j < list->count; j++) {
      const cJSON *rule = cJSON_GetArrayItem(array, (int) j);
      vscpEventFilter *f = &list->rules[j];
      if (!cJSON_IsObject(rule) || cJSON_GetArraySize(rule) != 2 ||
          !parse_tuple(cJSON_GetObjectItemCaseSensitive(rule, "filter"),
                       &f->filter_priority, &f->filter_class, &f->filter_type, f->filter_GUID) ||
          !parse_tuple(cJSON_GetObjectItemCaseSensitive(rule, "mask"),
                       &f->mask_priority, &f->mask_class, &f->mask_type, f->mask_GUID)) {
        snprintf(error, error_size, "%s rule %u: expected filter and mask tuples [priority,class,type,GUID]",
                 interface_names[i], (unsigned) (j + 1));
        cJSON_Delete(root);
        return false;
      }
    }
  }
  cJSON_Delete(root);
  return true;
}

bool
txfilter_match(const txfilter_list_t *list, const vscp_event_t *event)
{
  if (!list || !event || list->count > TXFILTER_MAX_RULES) {
    return false;
  }
  if (!list->count) {
    return true;
  }
  for (size_t i = 0; i < list->count; i++) {
    if (vscp_fwhlp_doLevel2Filter(event, &list->rules[i])) {
      return true;
    }
  }
  return false;
}

bool
txfilter_match_ex(const txfilter_list_t *list, const vscp_event_ex_t *event)
{
  if (!list || !event || list->count > TXFILTER_MAX_RULES) {
    return false;
  }
  if (!list->count) {
    return true;
  }
  for (size_t i = 0; i < list->count; i++) {
    if (vscp_fwhlp_doLevel2FilterEx(event, &list->rules[i])) {
      return true;
    }
  }
  return false;
}
