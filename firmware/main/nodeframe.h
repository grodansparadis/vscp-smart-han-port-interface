/*
  File: nodeframe.h

  VSCP Smart meter i/f (VSCP-SMP1)

  VSCP binary frames for UDP and multicast, with or without authentication.

  Without HMAC (the classic VSCP UDP frame):
    [type/encryption][frame body and CRC], AES-CBC encrypted after the first
    byte with the IV appended when encryption is on.

  With HMAC (packet version 1 of the VSCP binary frame, as in vscp-firmware
  and the VSCP helper library, so VSCP software can read it):
    [0x55][version 1 | length][type/encryption][ciphertext][IV][tag]
    AES-CBC with the key and level from the Module page, and a 128-bit
    HMAC-SHA-256 tag made with the node's separate 32-byte HMAC key. A frame
    whose tag doesn't match is dropped before anything is decrypted.

  With HMAC on for a transport the node sends only authenticated frames and
  drops every received frame that isn't one. With it off, authenticated
  frames from others are still accepted.

  The tag proves who sent the frame and that it wasn't changed. It doesn't
  stop a recorded frame being sent again (replay).

  This file is part of the VSCP (https://www.vscp.org)

  The MIT License (MIT)
  Copyright (C) 2025-2026 Ake Hedman, the VSCP project <info@vscp.org>
*/

#ifndef __VSCP_NODEFRAME_H__
#define __VSCP_NODEFRAME_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <vscp.h>

// Largest number of bytes a frame grows by: AES padding and IV (32), or the
// record header, padding, IV and tag of an authenticated frame (3 + 48)
#define NODEFRAME_OVERHEAD 51

// One per transport: its name for the log and what has been logged already
typedef struct {
  const char *name;    // "UDP", "multicast"
  uint32_t warned;     // Problems already logged (each once until it goes away)
  uint32_t dropped;    // Received frames dropped as not authenticated or not valid
} nodeframe_ctx_t;

/*!
  Make the frame to send for an event.

  @param ctx The transport
  @param out Buffer for the frame
  @param size Size of out (frame size of the event + NODEFRAME_OVERHEAD is enough)
  @param pev Event
  @param encrypt The transport's "Enable Encryption" setting
  @param hmac The transport's "Authenticate (HMAC)" setting. Authenticated
         frames are always encrypted, with the level from the Module page.
  @return Length of the frame, 0 if it must not be sent (the reason is logged)
*/
size_t
nodeframe_encode(nodeframe_ctx_t *ctx, uint8_t *out, size_t size, const vscp_event_t *pev, bool encrypt, bool hmac);

/*!
  Read an event from a received frame.

  @param ctx The transport
  @param pev Event to fill in. On success pev->pdata is allocated (free it).
  @param buf Received frame. Changed (decrypted in place).
  @param len Length of the received frame
  @param hmac Accept only authenticated frames
  @return true if pev holds an event
*/
bool
nodeframe_decode(nodeframe_ctx_t *ctx, vscp_event_t *pev, uint8_t *buf, size_t len, bool hmac);

#endif
