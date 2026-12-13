#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* The production parser lives in main.c; these values exercise filter
 * composition without linking the firmware entry point. */
bool
node_guid_parse(uint8_t *guid, const char *text)
{
  if (text && (!strcmp(text, "00000000000000000000000000000000") ||
               !strcmp(text, "00:00:00:00:00:00:00:00:00:00:00:00:00:00:00:00"))) {
    memset(guid, 0, 16);
    return true;
  }
  if (text && !strcmp(text, "FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF")) {
    memset(guid, 0xff, 16);
    return true;
  }
  return false;
}
