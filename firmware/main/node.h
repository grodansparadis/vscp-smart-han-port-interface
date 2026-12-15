/*
  node.h - The VSCP node of the smart meter interface

  VSCP Smart HAN port interface (vscp-smart-han-port-interface)

  A Level II node (vscp-firmware, vscp-firmware-level2.c) with the standard
  registers and user registers for the meter. It answers the protocol
  events (register read/write, who is there, ...) that the transports give
  it (handle_incoming_event in main.c); its replies go to all transports
  (dispatch_event_to_transports). The registers are described by the MDF,
  mdf/smp1_0.json in the repository.

  This file is part of the VSCP (https://www.vscp.org)

  The MIT License (MIT)
  Copyright (C) 2026 Ake Hedman, the VSCP project <info@vscp.org>
*/

#ifndef _VSCP_NODE_H_
#define _VSCP_NODE_H_

#include <stdint.h>

#include <vscp.h>

// MDF location (standard register 0xE0..0xFF holds it, at most 32 characters)
#define NODE_MDF_URL "eurosource.se/smp1_0.json"

// ---------------------------------------------------------------------------
//                             User registers
// ---------------------------------------------------------------------------
// One flat register space, as a Level II node has it (VSCP Works in "Full
// Level II" mode ignores pages): everything is on page 0. The settings are
// below 0x80, so Level I tools reach them too; the meter readings are at
// 0x100 and up (0x80-0xff are the Level I standard registers).
//
// [P] = saved, the same settings as on the web pages

#define NODE_REG_ZONE       0x00 // Zone [P] (Module page)
#define NODE_REG_SUBZONE    0x01 // Subzone [P] (Module page)
#define NODE_REG_HEARTBEAT  0x02 // Heartbeat per transport [P], NODE_HB_* bits
#define NODE_REG_TRANSPORTS 0x03 // Enabled transports (read only), NODE_TR_* bits
#define NODE_REG_STATUS     0x04 // Status (read only), NODE_ST_* bits
#define NODE_REG_BOOTCNT    0x10 // Number of restarts, 32 bits MSB first (read only)
#define NODE_REG_SENT       0x14 // Events sent, 32 bits MSB first (read only)
#define NODE_REG_RECEIVED   0x18 // Events received, 32 bits MSB first (read only)
#define NODE_REG_ERRORS     0x1C // Errors, 32 bits MSB first (read only)

#define NODE_HB_LINK    0x01 // VSCP link server clients
#define NODE_HB_LINKCLI 0x02 // VSCP link client
#define NODE_HB_MQTT    0x04
#define NODE_HB_UDP     0x08
#define NODE_HB_WS      0x10 // Websockets

#define NODE_TR_LINK      0x01
#define NODE_TR_LINKCLI   0x02
#define NODE_TR_MQTT      0x04
#define NODE_TR_MULTICAST 0x08
#define NODE_TR_UDP_RX    0x10
#define NODE_TR_UDP_TX    0x20
#define NODE_TR_WS        0x40

#define NODE_ST_METER    0x01 // Meter data received in the last minute
#define NODE_ST_CLOCK    0x02 // Clock set (SNTP)
#define NODE_ST_OB_ON    0x04 // Open box alert on
#define NODE_ST_OB_OPEN  0x08 // Box open

// ---------------------------------------------------------------------------
//                    User registers: meter readings
// ---------------------------------------------------------------------------
// Read only. Four registers (32-bit signed, MSB first) per channel of
// power_channel_t (powerdata.h), channel n at NODE_REG_METER + 4 * n.
// Reading the first register of a value takes a snapshot that the other
// three return. 0x80000000 = no value.
//   Energy kWh/kVArh -> Wh/varh, power kW/kVAr -> W/var,
//   voltage V -> 0.1 V, current A -> 0.01 A

#define NODE_REG_METER   0x100
#define NODE_METER_NONE  ((int32_t) 0x80000000)

/*!
  Start the node task.
*/
void
node_start(void);

/*!
  Give an event received by a transport to the node. The node makes its own
  copy; the caller keeps pev.

  @return VSCP_ERROR_SUCCESS, VSCP_ERROR_MEMORY or VSCP_ERROR_FIFO_FULL
*/
int
node_post_event(const vscp_event_t *pev);

/*!
  Set the IPv4 address (network byte order) for the node's replies.
*/
void
node_set_ip(uint32_t addr);

#endif
