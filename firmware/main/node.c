/*
  node.c - The VSCP node of the smart meter interface

  VSCP Smart HAN port interface (vscp-smart-han-port-interface)

  The Level II firmware (vscp-firmware) runs in its own task, the node task.
  It answers the protocol events (register read/write, who is there, ...)
  that the transports receive. The user registers (node.h) give the zone,
  the heartbeat settings, status and counters and (from 0x100) the meter
  readings, all on page 0. The MDF (mdf/smp1_0.json) describes them.

  vscp-firmware is "callback" based: it never touches the hardware. It calls
  the functions in s_fw_ops (cb_...) when it needs to send an event, read a
  register, know the time and so on. vscp_frmw2_work() is called often,
  with an event or with NULL, to drive it.

  The node's heartbeat is not sent from here: main.c sends it, per transport
  (see the heartbeat settings), and multicastsrv.c on multicast.

  This file is part of the VSCP (https://www.vscp.org)

  The MIT License (MIT)
  Copyright (C) 2026 Ake Hedman, the VSCP project <info@vscp.org>
*/

#include <math.h>
#include <stddef.h>
#include <string.h>
#include <sys/time.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <nvs.h>

#include "vscp-compiler.h"
#include "vscp-projdefs.h"

#include <vscp-class.h>
#include <vscp-firmware-helper.h>
#include <vscp-firmware-level2.h>
#include <vscp-type.h>
#include <vscp.h>

#include "main.h"
#include "node.h"
#include "openbox.h"
#include "powerdata.h"

static const char *TAG = "node";

#define QUEUE_SIZE    16
#define TASK_STACK    6144
#define TASK_PRIORITY 5
#define LOOP_MS       10

#define NVS_KEY_USER_ID "vscpUserId" // Standard registers 0x84-0x88

#define METER_FRESH_MS 60000 // Meter data older than this is not "current"

extern nvs_handle_t g_nvsHandle;
extern node_persistent_config_t g_persistent;

static QueueHandle_t s_queue;
static vscp_frmw2_firmware_context_t s_fw;
static volatile bool s_restart;
static volatile uint32_t s_ip;
static int32_t s_snapshot[POWER_CH_COUNT]; // Meter values, taken at the MSB

static uint32_t
millis(void)
{
  return (uint32_t) (esp_timer_get_time() / 1000);
}

static uint64_t
timestamp_ns(void)
{
  struct timeval tv;
  gettimeofday(&tv, NULL);
  if (tv.tv_sec > 1600000000) { // Set by SNTP
    return (uint64_t) tv.tv_sec * 1000000000ull + (uint64_t) tv.tv_usec * 1000ull;
  }
  return (uint64_t) esp_timer_get_time() * 1000ull;
}

// ----------------------------------------------------------------------------
//                                 Registers
// ----------------------------------------------------------------------------

static void
nvs_save_u8(const char *key, uint8_t val)
{
  if ((ESP_OK != nvs_set_u8(g_nvsHandle, key, val)) || (ESP_OK != nvs_commit(g_nvsHandle))) {
    ESP_LOGE(TAG, "Failed to save %s", key);
  }
}

static uint8_t
heartbeat_bits(void)
{
  return (g_persistent.bLinkHbeat ? NODE_HB_LINK : 0) | (g_persistent.bLinkCliHbeat ? NODE_HB_LINKCLI : 0) |
         (g_persistent.bMqttHbeat ? NODE_HB_MQTT : 0) | (g_persistent.bUdpHbeat ? NODE_HB_UDP : 0) |
         (g_persistent.bWsHbeat ? NODE_HB_WS : 0);
}

static void
set_heartbeat_bits(uint8_t val)
{
  g_persistent.bLinkHbeat    = !!(val & NODE_HB_LINK);
  g_persistent.bLinkCliHbeat = !!(val & NODE_HB_LINKCLI);
  g_persistent.bMqttHbeat    = !!(val & NODE_HB_MQTT);
  g_persistent.bUdpHbeat     = !!(val & NODE_HB_UDP);
  g_persistent.bWsHbeat      = !!(val & NODE_HB_WS);
  nvs_set_u8(g_nvsHandle, "bLinkHbeat", g_persistent.bLinkHbeat);
  nvs_set_u8(g_nvsHandle, "bLcliHbeat", g_persistent.bLinkCliHbeat);
  nvs_set_u8(g_nvsHandle, "bMqttHbeat", g_persistent.bMqttHbeat);
  nvs_set_u8(g_nvsHandle, "bUdpHbeat", g_persistent.bUdpHbeat);
  nvs_save_u8("bWsHbeat", g_persistent.bWsHbeat); // Commits all
}

static uint8_t
transport_bits(void)
{
  return (g_persistent.enableVscpLink ? NODE_TR_LINK : 0) | (g_persistent.enableLinkCli ? NODE_TR_LINKCLI : 0) |
         (g_persistent.enableMqtt ? NODE_TR_MQTT : 0) | (g_persistent.enableMulticast ? NODE_TR_MULTICAST : 0) |
         (g_persistent.enableUdpRx ? NODE_TR_UDP_RX : 0) | (g_persistent.enableUdpTx ? NODE_TR_UDP_TX : 0) |
         (g_persistent.enableWebsock ? NODE_TR_WS : 0);
}

static uint8_t
status_bits(void)
{
  uint8_t st = 0;
  double v;
  int64_t age;
  if (power_data_get(POWER_CH_ENERGY_ACT_IMPORT, &v, &age) && (age >= 0) && (age < METER_FRESH_MS)) {
    st |= NODE_ST_METER;
  }
  if (time(NULL) > 1600000000) {
    st |= NODE_ST_CLOCK;
  }
  if (g_persistent.obEnable) {
    st |= NODE_ST_OB_ON;
    if (OPENBOX_OPEN == openbox_status(NULL, NULL, 0)) {
      st |= NODE_ST_OB_OPEN;
    }
  }
  return st;
}

// A meter reading in the register unit (node.h), NODE_METER_NONE if none
static int32_t
meter_value(power_channel_t ch)
{
  double v;
  int64_t age;
  if (!power_data_get(ch, &v, &age)) {
    return NODE_METER_NONE;
  }
  double scale;
  if (ch <= POWER_CH_POWER_REACT_EXPORT_L3) {
    scale = 1000.0; // kWh/kVArh -> Wh/varh, kW/kVAr -> W/var
  }
  else if (ch <= POWER_CH_VOLTAGE_L3) {
    scale = 10.0; // V -> 0.1 V
  }
  else {
    scale = 100.0; // A -> 0.01 A
  }
  double r = round(v * scale);
  if ((r >= 2147483647.0) || (r <= -2147483647.0)) {
    return NODE_METER_NONE;
  }
  return (int32_t) r;
}

static uint8_t
byte_of(uint32_t v, uint32_t pos) // pos 0 = MSB
{
  return (uint8_t) (v >> (8 * (3 - pos)));
}

// ----------------------------------------------------------------------------
//                         Level II firmware callbacks
// ----------------------------------------------------------------------------

static uint32_t
cb_get_milliseconds(vscp_frmw2_firmware_context_t *pctx)
{
  return millis();
}

static uint64_t
cb_get_timestamp(vscp_frmw2_firmware_context_t *pctx)
{
  return (uint64_t) esp_timer_get_time(); // Microseconds, used for pacing
}

static int
cb_send_event(vscp_frmw2_firmware_context_t *pctx, vscp_event_t *pev)
{
  if (NULL == pev) {
    return VSCP_ERROR_INVALID_POINTER;
  }
  return dispatch_event_to_transports(pev); // Copied by each transport
}

static int
cb_dm_action(vscp_frmw2_firmware_context_t *pctx, const vscp_event_t *pev, uint8_t action, const uint8_t *pparam)
{
  return VSCP_ERROR_SUCCESS; // No decision matrix
}

static int
cb_segment_ctrl_heartbeat(vscp_frmw2_firmware_context_t *pctx, uint16_t segcrc, uint32_t time)
{
  return VSCP_ERROR_SUCCESS;
}

static int
cb_report_events_of_interest(vscp_frmw2_firmware_context_t *pctx)
{
  return VSCP_ERROR_SUCCESS; // All events
}

static int
cb_set_event_time(vscp_frmw2_firmware_context_t *pctx, vscp_event_t *pev)
{
  if (NULL == pev) {
    return VSCP_ERROR_INVALID_POINTER;
  }
  pev->head |= VSCP_HEADER16_FRAME_VERSION_UNIX_NS;
  pev->timestamp_ns = timestamp_ns();
  return VSCP_ERROR_SUCCESS;
}

static int
cb_get_ip_addr(vscp_frmw2_firmware_context_t *pctx, uint8_t *ip, uint8_t size)
{
  if ((NULL == ip) || (size < 4)) {
    return VSCP_ERROR_INVALID_POINTER;
  }
  memset(ip, 0, size);
  uint32_t a = s_ip;
  memcpy(ip, &a, 4); // Network byte order
  return a ? VSCP_ERROR_SUCCESS : VSCP_ERROR_ERROR;
}

// Level I standard register (0x80-0xff) and where a Level II node has it
#define IS_LEVEL1_STDREG(reg) (((reg) >= 0x80) && ((reg) <= 0xff))
#define STDREG_LEVEL2(reg)    (0xffffff00 + (reg))

static int
cb_read_reg(vscp_frmw2_firmware_context_t *pctx, uint16_t page, uint32_t reg, uint8_t *pval)
{
  if (NULL == pval) {
    return VSCP_ERROR_INVALID_POINTER;
  }

  // Level I tools (VSCP Works by default) read the standard registers at
  // 0x80-0xff; the library has them at 0xffffff80-0xffffffff for a Level II
  // node. The user registers end below 0x80, so map them.
  if (IS_LEVEL1_STDREG(reg)) {
    return vscp_frmw2_read_reg(pctx, STDREG_LEVEL2(reg), pval);
  }

  // A register that is not there reads as zero (VSCP_ERROR_INDEX_OOB). Any
  // other error makes the library drop the whole read without an answer.
  if (0 != page) {
    return VSCP_ERROR_INDEX_OOB;
  }

  if ((reg >= NODE_REG_METER) && (reg < NODE_REG_METER + 4 * POWER_CH_COUNT)) {
    uint32_t n  = reg - NODE_REG_METER;
    uint32_t ch = n / 4;
    if (0 == (n % 4)) {
      s_snapshot[ch] = meter_value((power_channel_t) ch);
    }
    *pval = byte_of((uint32_t) s_snapshot[ch], n % 4);
    return VSCP_ERROR_SUCCESS;
  }

  switch (reg) {
    case NODE_REG_ZONE:
      *pval = g_persistent.nodeZone;
      break;
    case NODE_REG_SUBZONE:
      *pval = g_persistent.nodeSubzone;
      break;
    case NODE_REG_HEARTBEAT:
      *pval = heartbeat_bits();
      break;
    case NODE_REG_TRANSPORTS:
      *pval = transport_bits();
      break;
    case NODE_REG_STATUS:
      *pval = status_bits();
      break;
    default:
      if ((reg >= NODE_REG_BOOTCNT) && (reg < NODE_REG_ERRORS + 4)) {
        uint32_t v;
        switch ((reg - NODE_REG_BOOTCNT) / 4) {
          case 0:
            v = g_persistent.bootCnt;
            break;
          case 1:
            v = g_persistent.nSent;
            break;
          case 2:
            v = g_persistent.nRecv;
            break;
          default:
            v = g_persistent.nErr;
            break;
        }
        *pval = byte_of(v, reg % 4);
        break;
      }
      return VSCP_ERROR_INDEX_OOB;
  }
  return VSCP_ERROR_SUCCESS;
}

static int
cb_write_reg(vscp_frmw2_firmware_context_t *pctx, uint16_t page, uint32_t reg, uint8_t val)
{
  // Level I standard registers (see cb_read_reg)
  if (IS_LEVEL1_STDREG(reg)) {
    return vscp_frmw2_write_reg(pctx, STDREG_LEVEL2(reg), val);
  }
  // A read-only or missing register is left as it is (VSCP_ERROR_INDEX_OOB):
  // the answer then reads back the unchanged value, which is how VSCP tells
  // that a write failed. Other errors leave the tool without an answer.
  if (0 != page) {
    return VSCP_ERROR_INDEX_OOB; // Nothing there
  }
  switch (reg) {
    case NODE_REG_ZONE:
      g_persistent.nodeZone = s_fw.zone = val;
      nvs_save_u8("zone", val); // The key read at start
      break;
    case NODE_REG_SUBZONE:
      g_persistent.nodeSubzone = s_fw.subzone = val;
      nvs_save_u8("subzone", val);
      break;
    case NODE_REG_HEARTBEAT:
      set_heartbeat_bits(val);
      break;
    default:
      return VSCP_ERROR_INDEX_OOB; // Read only or not there
  }
  ESP_LOGI(TAG, "Register 0x%02X written: 0x%02X", (unsigned) reg, val);
  return VSCP_ERROR_SUCCESS;
}

static int
cb_stdreg_change(vscp_frmw2_firmware_context_t *pctx, uint32_t stdreg)
{
  if (VSCP_STD_REGISTER_USER_ID == stdreg) {
    if ((ESP_OK != nvs_set_blob(g_nvsHandle, NVS_KEY_USER_ID, pctx->userId, sizeof(pctx->userId))) ||
        (ESP_OK != nvs_commit(g_nvsHandle))) {
      ESP_LOGE(TAG, "Failed to save the user id");
    }
  }
  return VSCP_ERROR_SUCCESS;
}

static int
cb_restore_defaults(vscp_frmw2_firmware_context_t *pctx)
{
  // Only what the registers hold: zone, subzone, heartbeats, user id.
  // The full factory reset is on the web interface.
  g_persistent.nodeZone = s_fw.zone = DEFAULT_MODULE_ZONE;
  g_persistent.nodeSubzone = s_fw.subzone = DEFAULT_MODULE_SUBZONE;
  nvs_set_u8(g_nvsHandle, "zone", DEFAULT_MODULE_ZONE);
  nvs_set_u8(g_nvsHandle, "subzone", DEFAULT_MODULE_SUBZONE);
  set_heartbeat_bits((DEFAULT_LINK_HEARTBEAT ? NODE_HB_LINK : 0) | (DEFAULT_LINKCLI_HEARTBEAT ? NODE_HB_LINKCLI : 0) |
                     (DEFAULT_MQTT_HEARTBEAT ? NODE_HB_MQTT : 0) | (DEFAULT_UDP_HEARTBEAT ? NODE_HB_UDP : 0) |
                     (DEFAULT_WEBSOCK_HEARTBEAT ? NODE_HB_WS : 0));
  memset(pctx->userId, 0, sizeof(pctx->userId));
  cb_stdreg_change(pctx, VSCP_STD_REGISTER_USER_ID);
  ESP_LOGI(TAG, "Register defaults restored");
  return VSCP_ERROR_SUCCESS;
}

static void
cb_enter_bootloader(vscp_frmw2_firmware_context_t *pctx)
{
  // Firmware is updated with OTA from the web interface
}

static void
cb_reset(vscp_frmw2_firmware_context_t *pctx)
{
  s_restart = true;
}

static void
cb_feed_watchdog(vscp_frmw2_firmware_context_t *pctx)
{
}

static const vscp_frmw2_ops_t s_fw_ops = {
  .get_milliseconds          = cb_get_milliseconds,
  .get_timestamp             = cb_get_timestamp,
  .send_event                = cb_send_event,
  .dm_action                 = cb_dm_action,
  .segment_ctrl_heartbeat    = cb_segment_ctrl_heartbeat,
  .report_events_of_interest = cb_report_events_of_interest,
  .set_event_time            = cb_set_event_time,
  .get_ip_addr               = cb_get_ip_addr,
  .read_reg                  = cb_read_reg,
  .write_reg                 = cb_write_reg,
  .stdreg_change             = cb_stdreg_change,
  .restore_defaults          = cb_restore_defaults,
  .enter_bootloader          = cb_enter_bootloader,
  .reset                     = cb_reset,
  .feed_watchdog             = cb_feed_watchdog,
};

// ----------------------------------------------------------------------------
//                                    Task
// ----------------------------------------------------------------------------

static void
node_task(void *arg)
{
  uint32_t ip = 0;
  for (;;) {
    // Settings the web pages may have changed
    memcpy(s_fw.guid, g_persistent.guid, 16);
    s_fw.zone    = g_persistent.nodeZone;
    s_fw.subzone = g_persistent.nodeSubzone;
    if (ip != s_ip) {
      ip = s_ip;
      memset(s_fw.ipaddr, 0, sizeof(s_fw.ipaddr));
      memcpy(s_fw.ipaddr, &ip, 4);
    }

    // Wait at most LOOP_MS for an event; without one the firmware still gets
    // called (with NULL) for its timers
    vscp_event_t *pev = NULL;
    if (pdTRUE == xQueueReceive(s_queue, &pev, pdMS_TO_TICKS(LOOP_MS))) {
      vscp_frmw2_work(&s_fw, pev);
      vscp_fwhlp_deleteEvent(&pev);
    }
    else {
      vscp_frmw2_work(&s_fw, NULL);
    }

    if (s_restart) {
      ESP_LOGI(TAG, "Restart requested over VSCP");
      vTaskDelay(pdMS_TO_TICKS(200)); // Let replies go out
      esp_restart();
    }
  }
}

void
node_set_ip(uint32_t addr)
{
  s_ip = addr;
}

int
node_post_event(const vscp_event_t *pev)
{
  if ((NULL == pev) || (NULL == s_queue)) {
    return VSCP_ERROR_INVALID_POINTER;
  }
  // Only protocol events concern the node's firmware
  if ((VSCP_CLASS1_PROTOCOL != pev->vscp_class) && (VSCP_CLASS2_PROTOCOL != pev->vscp_class) &&
      (VSCP_CLASS2_LEVEL1_PROTOCOL != pev->vscp_class)) {
    return VSCP_ERROR_SUCCESS;
  }
  vscp_event_t *pnew = vscp_fwhlp_mkEventCopy(pev);
  if (NULL == pnew) {
    return VSCP_ERROR_MEMORY;
  }
  // A transport never waits for the node
  if (pdTRUE != xQueueSend(s_queue, &pnew, 0)) {
    vscp_fwhlp_deleteEvent(&pnew);
    return VSCP_ERROR_FIFO_FULL;
  }
  return VSCP_ERROR_SUCCESS;
}

void
node_start(void)
{
  memset(&s_fw, 0, sizeof(s_fw));
  s_fw.level                      = VSCP_LEVEL2;
  s_fw.state                      = FRMW2_STATE_NONE;
  s_fw.bEnableErrorReporting      = 1;
  s_fw.bInterestedInAllEvents     = 1;
  s_fw.interval_heartbeat         = 0; // main.c and multicastsrv.c send the heartbeat
  s_fw.interval_caps              = 0; // Capabilities only when asked (who is there)
  s_fw.pDm                        = NULL;
  s_fw.nDmRows                    = 0;
  s_fw.high_end_srv_port          = DEFAULT_VSCP_LINK_PORT;
  s_fw.vscp_major_version         = 1;
  s_fw.vscp_minor_version         = 6;
  s_fw.firmware_major_version     = THIS_FIRMWARE_MAJOR_VERSION;
  s_fw.firmware_minor_version     = THIS_FIRMWARE_MINOR_VERSION;
  s_fw.firmware_sub_minor_version = THIS_FIRMWARE_RELEASE_VERSION;
  s_fw.firmware_device_code       = THIS_FIRMWARE_CODE;
  memcpy(s_fw.guid, g_persistent.guid, 16);
  strncpy((char *) s_fw.mdfurl, NODE_MDF_URL, sizeof(s_fw.mdfurl) - 1);
  strncpy((char *) s_fw.deviceName, THIS_FIRMWARE_DEVICE_NAME, sizeof(s_fw.deviceName) - 1);
  s_fw.ops = &s_fw_ops;

  s_queue = xQueueCreate(QUEUE_SIZE, sizeof(vscp_event_t *));
  if (VSCP_ERROR_SUCCESS != vscp_frmw2_init(&s_fw)) {
    ESP_LOGE(TAG, "Failed to start the VSCP firmware");
  }

  // After init, which may reset them
  s_fw.zone    = g_persistent.nodeZone;
  s_fw.subzone = g_persistent.nodeSubzone;
  size_t size  = sizeof(s_fw.userId);
  nvs_get_blob(g_nvsHandle, NVS_KEY_USER_ID, s_fw.userId, &size);

  xTaskCreate(node_task, "vscp-node", TASK_STACK, NULL, TASK_PRIORITY, NULL);
  ESP_LOGI(TAG, "VSCP node started (MDF %s)", NODE_MDF_URL);
}
