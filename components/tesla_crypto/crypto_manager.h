#ifndef TESLA_CRYPTO_MANAGER_H
#define TESLA_CRYPTO_MANAGER_H

#include <stdint.h>
#include "esp_err.h"

#define ECC_KEY_SIZE 32
#define ECC_PUB_KEY_SIZE 65

// The private key never leaves PSA storage, so only the public key is held here
typedef struct {
    uint8_t public_key[ECC_PUB_KEY_SIZE]; // Uncompressed P-256 (0x04 + X + Y)
} TeslaIdentity_t;

// Initialize the crypto engine and load/gen identity keys from NVS
esp_err_t crypto_init(void);

// Get a pointer to the loaded device identity (used by BLE)
const TeslaIdentity_t* crypto_get_identity(void);

// Generate the shared secret for the session (ECDH)
esp_err_t crypto_generate_session_key(const uint8_t *vehicle_pub_key, uint8_t *out_session_key);

// Encrypt a payload using AES-GCM
esp_err_t crypto_encrypt_payload(const uint8_t *payload, size_t len, uint8_t *out_encrypted);

#endif