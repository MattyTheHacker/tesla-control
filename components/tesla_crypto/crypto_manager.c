#include "crypto_manager.h"
#include "psa/crypto.h"
#include "esp_log.h"

static const char *TAG = "TESLA_CRYPTO";

// Fixed ID for our Tesla key in PSA storage (Valid range: 0x01 to 0x3FFFFFFF).
// PSA keeps persistent keys in NVS (namespace "psa_its"). This is NOT encrypted unless
// flash encryption (and with it NVS encryption) is turned on.
#define TESLA_KEY_ID 0x1001 

static TeslaIdentity_t g_identity = {0};
static bool g_is_initialized = false;

const TeslaIdentity_t* crypto_get_identity(void) {
    if (!g_is_initialized) return NULL;
    return &g_identity;
}

esp_err_t crypto_init(void) {
    // 1. Initialize the PSA Crypto subsystem
    psa_status_t status = psa_crypto_init();
    if (status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "Failed to initialize PSA Crypto: %ld", (long)status);
        return ESP_FAIL;
    }

    size_t exported_len = 0;

    // Let's attempt to export the public key using our hardcoded TESLA_KEY_ID.
    status = psa_export_public_key(TESLA_KEY_ID, g_identity.public_key, ECC_PUB_KEY_SIZE, &exported_len);
    
    if (status == PSA_SUCCESS) {
        ESP_LOGI(TAG, "Found existing Tesla Identity in PSA storage.");
    } else if (status != PSA_ERROR_INVALID_HANDLE) {
        // PSA returns INVALID_HANDLE only when no key exists under this ID. Any other error
        // means a key may exist but can't be read, so don't try to replace it.
        ESP_LOGE(TAG, "Failed to read existing key: %ld. Not replacing it. To reset, run "
                      "'idf.py -p PORT erase-flash flash', then pair with the car again.", (long)status);
        return ESP_FAIL;
    } else {
        ESP_LOGW(TAG, "No key found. Generating new Tesla Identity...");
        
        // Prepare the hardware constraints for a PERSISTENT key
        psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
        psa_set_key_type(&attributes, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
        psa_set_key_bits(&attributes, 256);
        psa_set_key_id(&attributes, TESLA_KEY_ID); // Lock it to this specific ID
        psa_set_key_lifetime(&attributes, PSA_KEY_LIFETIME_PERSISTENT); // Save to Flash
        psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_DERIVE);
        psa_set_key_algorithm(&attributes, PSA_ALG_ECDH);
        
        psa_key_id_t newly_generated_id;
        
        // Generate and automatically save the key into PSA storage (NVS)
        status = psa_generate_key(&attributes, &newly_generated_id);
        if (status != PSA_SUCCESS) {
            ESP_LOGE(TAG, "Failed to generate persistent key: %ld", (long)status);
            return ESP_FAIL;
        }
        
        ESP_LOGI(TAG, "New Identity saved to PSA storage.");
        
        // Export the PUBLIC Key to our struct so the Bluetooth task can broadcast it later
        status = psa_export_public_key(TESLA_KEY_ID, g_identity.public_key, ECC_PUB_KEY_SIZE, &exported_len);
        if (status != PSA_SUCCESS) {
            ESP_LOGE(TAG, "Failed to export public key after generation: %ld", (long)status);
            return ESP_FAIL;
        }
    }

    ESP_LOGI(TAG, "Tesla Crypto Engine Initialized Successfully.");
    g_is_initialized = true;
    return ESP_OK;
}