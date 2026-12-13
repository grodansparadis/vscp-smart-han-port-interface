#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "txfilter.h"

#define ZERO "00000000000000000000000000000000"
#define FF   "FFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF"
#define RULE "{\"filter\":[2,10,6,\"" ZERO "\"],\"mask\":[7,65535,65535,\"" FF "\"]}"

int
main(void)
{
  txfilter_config_t config;
  char error[160];
  vscp_event_t event = { 0 };
  vscp_event_ex_t ex = { 0 };

  assert(txfilter_parse("{\"udp\":[],\"multicast\":[],\"ws1\":[],\"ws2\":[]}", &config, error, sizeof(error)));
  assert(txfilter_match(&config.interface[TXFILTER_UDP], &event));
  assert(txfilter_match_ex(&config.interface[TXFILTER_WS1], &ex));

  const char *rules = "{\"udp\":[" RULE
    ",{\"filter\":[0,20,3,\"" ZERO "\"],\"mask\":[0,65535,65535,\"" ZERO "\"]}],"
    "\"multicast\":[],\"ws1\":[" RULE "],\"ws2\":[]}";
  assert(txfilter_parse(rules, &config, error, sizeof(error)));
  event.head = 2 << 5;
  event.vscp_class = 10;
  event.vscp_type = 6;
  ex.head = event.head;
  ex.vscp_class = event.vscp_class;
  ex.vscp_type = event.vscp_type;
  assert(txfilter_match(&config.interface[TXFILTER_UDP], &event));
  assert(txfilter_match_ex(&config.interface[TXFILTER_WS1], &ex));
  event.GUID[15] = 1;
  ex.GUID[15] = 1;
  assert(!txfilter_match(&config.interface[TXFILTER_UDP], &event));
  assert(!txfilter_match_ex(&config.interface[TXFILTER_WS1], &ex));
  event.vscp_class = 20;
  event.vscp_type = 3;
  assert(txfilter_match(&config.interface[TXFILTER_UDP], &event));
  event.vscp_type = 4;
  assert(!txfilter_match(&config.interface[TXFILTER_UDP], &event));
  assert(txfilter_match(&config.interface[TXFILTER_MULTICAST], &event));
  assert(!txfilter_match(NULL, &event));
  assert(!txfilter_match(&config.interface[TXFILTER_UDP], NULL));

  event.GUID[15] = 0;
  event.vscp_class = 10;
  event.vscp_type = 6;
  event.head = 3 << 5;
  assert(!txfilter_match(&config.interface[TXFILTER_UDP], &event));

  char many[4096];
  strcpy(many, "{\"udp\":[");
  for (int i = 0; i < TXFILTER_MAX_RULES; i++) {
    strcat(many, i ? "," RULE : RULE);
  }
  strcat(many, "],\"multicast\":[],\"ws1\":[],\"ws2\":[]}");
  assert(txfilter_parse(many, &config, error, sizeof(error)));
  char *end = strstr(many, "],\"multicast\"");
  assert(end);
  memmove(end + 1 + strlen(RULE), end, strlen(end) + 1);
  *end = ',';
  memcpy(end + 1, RULE, strlen(RULE));
  assert(!txfilter_parse(many, &config, error, sizeof(error)));
  assert(error[0]);
  assert(!txfilter_parse("{\"udp\":[],\"multicast\":[],\"ws1\":[],\"ws2\":[]} trailing",
                         &config, error, sizeof(error)));
  assert(!txfilter_parse("{\"udp\":[{\"filter\":[8,0,0,\"" ZERO "\"],\"mask\":[0,0,0,\"" ZERO
                         "\"]}],\"multicast\":[],\"ws1\":[],\"ws2\":[]}", &config, error, sizeof(error)));
  assert(!txfilter_parse("{\"udp\":[{\"filter\":[0,0.5,0,\"" ZERO "\"],\"mask\":[0,0,0,\"" ZERO
                         "\"]}],\"multicast\":[],\"ws1\":[],\"ws2\":[]}", &config, error, sizeof(error)));
  assert(!txfilter_parse("{\"udp\":[],\"multicast\":[],\"ws1\":[],\"other\":[]}", &config, error, sizeof(error)));
  puts("txfilter tests passed");
  return 0;
}
