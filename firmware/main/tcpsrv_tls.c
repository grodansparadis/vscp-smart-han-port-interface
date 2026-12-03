/*
  File: tcpsrv_tls.c

  VSCP Smart meter i/f (VSCP-SMP1)

  TLS for the VSCP link server. The node makes its own self-signed
  certificate (EC P-256) on first use and keeps it, with its private key, in
  NVS namespace "linktls". The link server (tcpsrv.c) uses it for every
  connection when "Use TLS" is on. Clients check the server by its
  certificate fingerprint, shown on the VSCP Link Srv page.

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

#include <stdio.h>
#include <string.h>

#include <esp_log.h>
#include <esp_random.h>
#include <esp_tls.h>
#include <nvs.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <psa/crypto.h>
#include <mbedtls/pk.h>
#include <mbedtls/x509_crt.h>

#include "main.h"
#include "tcpsrv_tls.h"

extern node_persistent_config_t g_persistent;

static const char *TAG = "linktls";

#define LINKTLS_NVS_NAMESPACE "linktls"
#define LINKTLS_PEM_MAX       1024 // Room for the EC P-256 certificate or key in PEM
#define LINKTLS_HANDSHAKE_MS  10000

static SemaphoreHandle_t s_mutex;
static char *s_cert; // PEM, null terminated, NULL until loaded
static char *s_key;

static void
lock(void)
{
  if (NULL == s_mutex) {
    s_mutex = xSemaphoreCreateMutex(); // First call is from the link server task
  }
  xSemaphoreTake(s_mutex, portMAX_DELAY);
}

static void
unlock(void)
{
  xSemaphoreGive(s_mutex);
}

static void
forget(void)
{
  if (NULL != s_key) {
    memset(s_key, 0, LINKTLS_PEM_MAX);
  }
  free(s_cert);
  free(s_key);
  s_cert = NULL;
  s_key  = NULL;
}

///////////////////////////////////////////////////////////////////////////////
// make_certificate
//
// New EC P-256 key and a self-signed certificate for it, as PEM in s_cert
// and s_key. Call locked.
//

static esp_err_t
make_certificate(void)
{
  esp_err_t err                = ESP_FAIL;
  mbedtls_svc_key_id_t key_id  = MBEDTLS_SVC_KEY_ID_INIT;
  psa_key_attributes_t attr    = PSA_KEY_ATTRIBUTES_INIT;
  mbedtls_pk_context pk;
  mbedtls_x509write_cert crt;
  char subject[64];
  uint8_t serial[16];
  int ret;

  mbedtls_pk_init(&pk);
  mbedtls_x509write_crt_init(&crt);
  forget();

  s_cert = calloc(1, LINKTLS_PEM_MAX);
  s_key  = calloc(1, LINKTLS_PEM_MAX);
  if ((NULL == s_cert) || (NULL == s_key)) {
    err = ESP_ERR_NO_MEM;
    goto done;
  }

  if (PSA_SUCCESS != psa_crypto_init()) {
    ESP_LOGE(TAG, "psa_crypto_init failed");
    goto done;
  }

  psa_set_key_type(&attr, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
  psa_set_key_bits(&attr, 256);
  psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_SIGN_HASH | PSA_KEY_USAGE_SIGN_MESSAGE | PSA_KEY_USAGE_EXPORT);
  psa_set_key_algorithm(&attr, PSA_ALG_ECDSA(PSA_ALG_SHA_256));
  if (PSA_SUCCESS != psa_generate_key(&attr, &key_id)) {
    ESP_LOGE(TAG, "Could not make a key");
    goto done;
  }
  ret = mbedtls_pk_copy_from_psa(key_id, &pk);
  psa_destroy_key(key_id);
  if (0 != ret) {
    ESP_LOGE(TAG, "mbedtls_pk_copy_from_psa -0x%04X", (unsigned) -ret);
    goto done;
  }

  // Name the certificate after the node's GUID, which is unique
  snprintf(subject,
           sizeof(subject),
           "CN=vscp-smp1-%02X%02X%02X%02X%02X%02X,O=VSCP",
           g_persistent.guid[8],
           g_persistent.guid[9],
           g_persistent.guid[10],
           g_persistent.guid[11],
           g_persistent.guid[12],
           g_persistent.guid[13]);

  esp_fill_random(serial, sizeof(serial));
  serial[0] &= 0x7F; // Positive
  serial[0] |= 0x01; // and not zero

  mbedtls_x509write_crt_set_version(&crt, MBEDTLS_X509_CRT_VERSION_3);
  mbedtls_x509write_crt_set_md_alg(&crt, MBEDTLS_MD_SHA256);
  mbedtls_x509write_crt_set_subject_key(&crt, &pk);
  mbedtls_x509write_crt_set_issuer_key(&crt, &pk);
  if ((0 != (ret = mbedtls_x509write_crt_set_serial_raw(&crt, serial, sizeof(serial)))) ||
      (0 != (ret = mbedtls_x509write_crt_set_subject_name(&crt, subject))) ||
      (0 != (ret = mbedtls_x509write_crt_set_issuer_name(&crt, subject))) ||
      // The node's clock is often not set; a wide validity avoids date errors
      (0 != (ret = mbedtls_x509write_crt_set_validity(&crt, "20250101000000", "20991231235959"))) ||
      (0 != (ret = mbedtls_x509write_crt_set_basic_constraints(&crt, 0, -1)))) {
    ESP_LOGE(TAG, "Certificate fields -0x%04X", (unsigned) -ret);
    goto done;
  }

  if (0 != (ret = mbedtls_x509write_crt_pem(&crt, (unsigned char *) s_cert, LINKTLS_PEM_MAX))) {
    ESP_LOGE(TAG, "mbedtls_x509write_crt_pem -0x%04X", (unsigned) -ret);
    goto done;
  }
  if (0 != (ret = mbedtls_pk_write_key_pem(&pk, (unsigned char *) s_key, LINKTLS_PEM_MAX))) {
    ESP_LOGE(TAG, "mbedtls_pk_write_key_pem -0x%04X", (unsigned) -ret);
    goto done;
  }

  // Keep them
  nvs_handle_t h;
  err = nvs_open(LINKTLS_NVS_NAMESPACE, NVS_READWRITE, &h);
  if (ESP_OK == err) {
    err = nvs_set_str(h, "cert", s_cert);
    if (ESP_OK == err) {
      err = nvs_set_str(h, "key", s_key);
    }
    if (ESP_OK == err) {
      err = nvs_commit(h);
    }
    nvs_close(h);
  }
  if (ESP_OK != err) {
    ESP_LOGE(TAG, "Could not store the certificate (%s)", esp_err_to_name(err));
  }
  else {
    ESP_LOGI(TAG, "New self-signed certificate %s", subject);
  }

done:
  mbedtls_x509write_crt_free(&crt);
  mbedtls_pk_free(&pk);
  psa_reset_key_attributes(&attr);
  if (ESP_OK != err) {
    forget();
  }
  return err;
}

///////////////////////////////////////////////////////////////////////////////
// load
//
// Certificate and key from NVS, or a new pair if there is none. Call locked.
//

static esp_err_t
load(void)
{
  if ((NULL != s_cert) && (NULL != s_key)) {
    return ESP_OK;
  }

  forget();
  s_cert = calloc(1, LINKTLS_PEM_MAX);
  s_key  = calloc(1, LINKTLS_PEM_MAX);
  if ((NULL == s_cert) || (NULL == s_key)) {
    forget();
    return ESP_ERR_NO_MEM;
  }

  nvs_handle_t h;
  esp_err_t err = nvs_open(LINKTLS_NVS_NAMESPACE, NVS_READONLY, &h);
  if (ESP_OK == err) {
    size_t len = LINKTLS_PEM_MAX;
    err        = nvs_get_str(h, "cert", s_cert, &len);
    if (ESP_OK == err) {
      len = LINKTLS_PEM_MAX;
      err = nvs_get_str(h, "key", s_key, &len);
    }
    nvs_close(h);
  }
  if (ESP_OK == err) {
    return ESP_OK;
  }

  return make_certificate();
}

///////////////////////////////////////////////////////////////////////////////
// linktls_session_create
//

esp_tls_t *
linktls_session_create(int sock)
{
  esp_tls_t *tls = esp_tls_init();
  if (NULL == tls) {
    ESP_LOGE(TAG, "Out of memory for a TLS session");
    return NULL;
  }

  // Locked for the whole handshake, so a new certificate can't replace the
  // buffers while esp-tls reads them
  lock();
  esp_err_t err = load();
  if (ESP_OK == err) {
    esp_tls_cfg_server_t cfg = {
      .servercert_buf           = (const unsigned char *) s_cert,
      .servercert_bytes         = strlen(s_cert) + 1, // PEM: length includes the null
      .serverkey_buf            = (const unsigned char *) s_key,
      .serverkey_bytes          = strlen(s_key) + 1,
      .tls_handshake_timeout_ms = LINKTLS_HANDSHAKE_MS,
    };
    if (0 != esp_tls_server_session_create(&cfg, sock, tls)) {
      err = ESP_FAIL;
    }
  }
  unlock();

  if (ESP_OK != err) {
    ESP_LOGW(TAG, "TLS handshake failed or timed out");
    esp_tls_server_session_delete(tls);
    return NULL;
  }
  return tls;
}

///////////////////////////////////////////////////////////////////////////////
// linktls_new_certificate
//

esp_err_t
linktls_new_certificate(void)
{
  lock();
  esp_err_t err = make_certificate();
  unlock();
  return err;
}

///////////////////////////////////////////////////////////////////////////////
// linktls_fingerprint
//

esp_err_t
linktls_fingerprint(char *out, size_t size)
{
  if ((NULL == out) || (size < LINKTLS_FINGERPRINT_LEN + 1)) {
    return ESP_ERR_INVALID_ARG;
  }
  out[0] = '\0';

  mbedtls_x509_crt crt;
  mbedtls_x509_crt_init(&crt);

  lock();
  esp_err_t err = load();
  if (ESP_OK == err) {
    if (0 != mbedtls_x509_crt_parse(&crt, (const unsigned char *) s_cert, strlen(s_cert) + 1)) {
      err = ESP_FAIL;
    }
  }
  unlock();

  if (ESP_OK == err) {
    // SHA-256 of the DER certificate, as shown by browsers and openssl
    uint8_t hash[32];
    size_t hash_len = 0;
    if ((PSA_SUCCESS != psa_crypto_init()) ||
        (PSA_SUCCESS !=
         psa_hash_compute(PSA_ALG_SHA_256, crt.raw.p, crt.raw.len, hash, sizeof(hash), &hash_len)) ||
        (sizeof(hash) != hash_len)) {
      err = ESP_FAIL;
    }
    else {
      for (int i = 0; i < 32; i++) {
        sprintf(out + 3 * i, (i < 31) ? "%02X:" : "%02X", hash[i]);
      }
    }
  }

  mbedtls_x509_crt_free(&crt);
  return err;
}
