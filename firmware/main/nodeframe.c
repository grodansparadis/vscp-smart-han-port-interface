/*
  File: nodeframe.c

  VSCP Smart meter i/f (VSCP-SMP1)

  VSCP binary frames for UDP and multicast, with or without authentication
  (HMAC-SHA-256). See nodeframe.h.

  This file is part of the VSCP (https://www.vscp.org)

  The MIT License (MIT)
  Copyright (C) 2025-2026 Ake Hedman, the VSCP project <info@vscp.org>

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice and this permission notice shall be included in all
  copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
  SOFTWARE.
*/

#include <stdlib.h>
#include <string.h>

#include <esp_log.h>

#include <vscp.h>
#include <vscp-firmware-helper.h>

#include "main.h"
#include "nodeframe.h"

#include <esp_random.h>

static const char *TAG = "nodeframe";

extern node_persistent_config_t g_persistent;

// Problems logged once per transport (nodeframe_ctx_t.warned)
#define WARN_KEY_LENGTH  (1u << 0)
#define WARN_HMAC_NO_AES (1u << 1)
#define WARN_DROP_PLAIN  (1u << 2)
#define WARN_DROP_TAG    (1u << 3)
#define WARN_HMAC_SAMEKEY (1u << 4)

#define WORK_MAX 1024 // Largest frame handled (both transports receive at most this)

static bool
warn_once(nodeframe_ctx_t *ctx, uint32_t bit)
{
  if (ctx->warned & bit) {
    return false;
  }
  ctx->warned |= bit;
  return true;
}

// The HMAC key must not be the AES key (vscp-firmware: never use the AES
// key as HMAC key). The Module page refuses that, but check before use.
static bool
hmac_key_usable(void)
{
  return !((32 == g_persistent.pmkLen) && (0 == memcmp(g_persistent.pmk, g_persistent.hmacKey, 32)));
}

size_t
nodeframe_encode(nodeframe_ctx_t *ctx, uint8_t *out, size_t size, const vscp_event_t *pev, bool encrypt, bool hmac)
{
  size_t len = vscp_fwhlp_getFrameSizeFromEvent((vscp_event_t *) pev);
  if ((0 == len) || (len + NODEFRAME_OVERHEAD > size) || (len + NODEFRAME_OVERHEAD > WORK_MAX)) {
    ESP_LOGE(TAG, "%s: event too large for a frame (%u bytes)", ctx->name, (unsigned) len);
    return 0;
  }

  // With HMAC the frame is always encrypted, with the Module page level
  int encryption = node_frame_encryption(encrypt || hmac);
  if (encryption < 0) {
    if (warn_once(ctx, WARN_KEY_LENGTH)) {
      ESP_LOGE(TAG,
               "%s: security key is %u bytes, encryption level %u needs %u: events are not sent. "
               "Fix it under Configuration -> Module",
               ctx->name,
               g_persistent.pmkLen,
               g_persistent.encryptLvl,
               (unsigned) node_key_len(g_persistent.encryptLvl));
    }
    return 0;
  }
  ctx->warned &= ~WARN_KEY_LENGTH;

  if (hmac && (VSCP_ENCRYPTION_NONE == encryption)) {
    if (warn_once(ctx, WARN_HMAC_NO_AES)) {
      ESP_LOGE(TAG,
               "%s: HMAC needs encryption, but the encryption level is None: events are not sent. "
               "Choose AES under Configuration -> Module",
               ctx->name);
    }
    return 0;
  }
  ctx->warned &= ~WARN_HMAC_NO_AES;

  if (hmac && !hmac_key_usable()) {
    if (warn_once(ctx, WARN_HMAC_SAMEKEY)) {
      ESP_LOGE(TAG, "%s: the HMAC key is the same as the security key: events are not sent", ctx->name);
    }
    return 0;
  }
  ctx->warned &= ~WARN_HMAC_SAMEKEY;

  uint8_t *plain = (uint8_t *) malloc(WORK_MAX);
  if (NULL == plain) {
    return 0;
  }

  size_t outlen = 0;
  if (VSCP_ERROR_SUCCESS != vscp_fwhlp_writeEventToFrame(plain, WORK_MAX, (uint8_t) encryption, pev)) {
    ESP_LOGE(TAG, "%s: cannot make a frame from the event", ctx->name);
  }
  else if (hmac) {
    outlen = vscp_fwhlp_encodeAuthenticatedFrame(out,
                                                 size,
                                                 plain,
                                                 len,
                                                 g_persistent.pmk,
                                                 g_persistent.hmacKey,
                                                 NULL,
                                                 (uint8_t) encryption);
    if (0 == outlen) {
      ESP_LOGE(TAG, "%s: cannot make an authenticated frame", ctx->name);
    }
  }
  else {
    // Classic frame: encrypted after the first byte, IV appended (a plain
    // copy when encryption is off)
    outlen = vscp_fwhlp_encryptFrame(out, plain, len, g_persistent.pmk, NULL, plain[0] & 0x0F);
    if (0 == outlen) {
      ESP_LOGE(TAG, "%s: cannot encrypt the frame", ctx->name);
    }
  }

  free(plain);
  return outlen;
}

bool
nodeframe_decode(nodeframe_ctx_t *ctx, vscp_event_t *pev, uint8_t *buf, size_t len, bool hmac)
{
  memset(pev, 0, sizeof(*pev));
  if ((len < 2) || (len > WORK_MAX)) {
    ctx->dropped++;
    return false;
  }

  uint8_t *work = (uint8_t *) malloc(WORK_MAX);
  if (NULL == work) {
    return false;
  }

  bool ok = false;

  if (VSCP_FWHLP_FRAME_PREFIX == buf[0]) {
    // Authenticated frame (or another versioned record). Accepted with HMAC
    // on or off, when the tag matches. The algorithm must be the node's own.
    size_t n = 0;
    int encryption = node_frame_encryption(true);
    if ((encryption > 0) && hmac_key_usable()) {
      n = vscp_fwhlp_decodeAuthenticatedFrame(work,
                                              WORK_MAX,
                                              buf,
                                              len,
                                              g_persistent.pmk,
                                              g_persistent.hmacKey,
                                              (uint8_t) encryption);
    }
    if (0 == n) {
      ctx->dropped++;
      if (warn_once(ctx, WARN_DROP_TAG)) {
        ESP_LOGW(TAG,
                 "%s: dropped an authenticated frame that doesn't check out (other HMAC key, security key "
                 "or encryption level). Logged once",
                 ctx->name);
      }
    }
    else if (VSCP_ERROR_SUCCESS != vscp_fwhlp_getEventFromFrame(pev, work, n)) {
      ctx->dropped++;
      ESP_LOGW(TAG, "%s: authenticated frame without a valid event", ctx->name);
    }
    else {
      ok = true;
    }
  }
  else if (hmac) {
    // HMAC on: only authenticated frames
    ctx->dropped++;
    if (warn_once(ctx, WARN_DROP_PLAIN)) {
      ESP_LOGW(TAG,
               "%s: dropped a frame without HMAC (HMAC is on, so only authenticated frames are accepted). "
               "Logged once",
               ctx->name);
    }
  }
  else {
    // Classic frame, decrypted when the low nibble says it is encrypted
    if (buf[0] & 0x0F) {
      if ((len <= 17) || (VSCP_ERROR_SUCCESS != vscp_fwhlp_decryptFrame(work,
                                                                         buf,
                                                                         len - 16,
                                                                         g_persistent.pmk,
                                                                         buf + len - 16,
                                                                         VSCP_ENCRYPTION_FROM_TYPE_BYTE))) {
        ctx->dropped++;
        ESP_LOGW(TAG, "%s: cannot decrypt a frame (other key?)", ctx->name);
        free(work);
        return false;
      }
      memcpy(buf, work, len);
    }
    if (VSCP_ERROR_SUCCESS != vscp_fwhlp_getEventFromFrame(pev, buf, len)) {
      ctx->dropped++;
      ESP_LOGW(TAG, "%s: frame without a valid event", ctx->name);
    }
    else {
      ok = true;
    }
  }

  free(work);
  return ok;
}

///////////////////////////////////////////////////////////////////////////////
// __wrap_getRandomIV
//
// vscp-firmware's getRandomIV() reads /dev/urandom, which ESP-IDF doesn't
// have, so every encryption that leaves the IV to the library failed (UDP,
// multicast, ws1 binary). The firmware is linked with --wrap=getRandomIV
// (see CMakeLists.txt), so all callers in the library get this version,
// which uses the hardware random number generator (true random with the
// radio on).
//

size_t __wrap_getRandomIV(uint8_t *buf, size_t len);

size_t
__wrap_getRandomIV(uint8_t *buf, size_t len)
{
  if (NULL == buf) {
    return 0;
  }
  esp_fill_random(buf, len);
  return len;
}
