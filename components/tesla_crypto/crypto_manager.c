#include "crypto_manager.h"
#include "psa/crypto.h"
#include "esp_log.h"

static const char *TAG = "TESLA_CRYPTO";

esp_err_t crypto_init(void) {
    // 1. Initialize the PSA Crypto subsystem (Mandatory in ESP-IDF v6.0+)
    psa_status_t status = psa_crypto_init();
    if (status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "Failed to initialize PSA Crypto: %ld", (long)status);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Generating new Tesla Identity keys via PSA Crypto...");

    // 2. Set up the key attributes for NIST P-256 (secp256r1)
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attributes, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
    psa_set_key_bits(&attributes, 256);
    
    // We only need the EXPORT flag right now so we can extract the raw bytes for the handshake
    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_EXPORT); 

    // 3. Generate the key inside the secure hardware enclave
    psa_key_id_t key_id = 0;
    status = psa_generate_key(&attributes, &key_id);
    if (status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "Failed to generate key: %ld", (long)status);
        return ESP_FAIL;
    }

    // 4. Export the raw private and public keys to our struct
    TeslaIdentity_t identity;
    size_t exported_len = 0;
    
    // Export Private Key (Exactly 32 bytes for P-256)
    status = psa_export_key(key_id, identity.private_key, sizeof(identity.private_key), &exported_len);
    if (status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "Failed to export private key: %ld", (long)status);
        psa_destroy_key(key_id);
        return ESP_FAIL;
    }

    // Export Public Key (Uncompressed format: 0x04 + X + Y = 65 bytes)
    // The PSA API natively exports ECC public keys in exactly the format Tesla expects!
    status = psa_export_public_key(key_id, identity.public_key, sizeof(identity.public_key), &exported_len);
    if (status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "Failed to export public key: %ld", (long)status);
        psa_destroy_key(key_id);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Keys generated successfully via hardware accelerator.");

    // 5. Clean up the key from volatile memory since we exported the raw bytes
    psa_destroy_key(key_id);

    return ESP_OK;
}