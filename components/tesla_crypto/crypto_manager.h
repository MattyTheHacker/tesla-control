#ifndef TESLA_CRYPTO_MANAGER_H
#define TESLA_CRYPTO_MANAGER_H

#include <stdint.h>
#include "esp_err.h"

#define ECC_KEY_SIZE 32
#define AES_KEY_SIZE 16

typedef struct {
    uint8_t private_key[ECC_KEY_SIZE];
    uint8_t public_key[ECC_KEY_SIZE * 2 + 1]; // Uncompressed P-256
} TeslaIdentity_t;

// Initialize the crypto engine and load/gen identity keys
esp_err_t crypto_init(void);

// Generate the shared secret for the session (ECDH)
esp_err_t crypto_generate_session_key(const uint8_t *vehicle_pub_key, uint8_t *out_session_key);

// Encrypt a payload using AES-GCM
esp_err_t crypto_encrypt_payload(const uint8_t *payload, size_t len, uint8_t *out_encrypted);

#endif