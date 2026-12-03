/*
  File: tcpsrv_tls.h

  VSCP Smart meter i/f (VSCP-SMP1)

  TLS for the VSCP link server: a self-signed certificate made by the node.

  This file is part of the VSCP (https://www.vscp.org)

  The MIT License (MIT)
  Copyright (C) 2025-2026 Ake Hedman, the VSCP project <info@vscp.org>
*/

#ifndef __VSCP_TCPSRV_TLS_H__
#define __VSCP_TCPSRV_TLS_H__

#include <stddef.h>
#include <esp_err.h>
#include <esp_tls.h>

// "AA:BB:...", 32 bytes of SHA-256
#define LINKTLS_FINGERPRINT_LEN (32 * 3 - 1)

/**
 * @brief TLS handshake on an accepted socket, as server
 *
 * Makes the node's certificate first if it has none. The handshake gives up
 * after 10 seconds.
 *
 * @param sock Connected socket. Not closed by this function.
 * @return The session, or NULL if the handshake failed. Free it with
 *         esp_tls_server_session_delete(), which leaves the socket open.
 */
esp_tls_t *
linktls_session_create(int sock);

/**
 * @brief Replace the node's certificate and key with new ones
 *
 * Clients that pinned the old fingerprint must be given the new one.
 *
 * @return ESP_OK on success
 */
esp_err_t
linktls_new_certificate(void);

/**
 * @brief SHA-256 fingerprint of the node's certificate
 *
 * @param out Receives "AA:BB:..." (95 characters), null terminated
 * @param size At least LINKTLS_FINGERPRINT_LEN + 1
 * @return ESP_OK on success
 */
esp_err_t
linktls_fingerprint(char *out, size_t size);

#endif
