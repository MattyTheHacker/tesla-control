#include "crypto_manager.h"
#include "psa/crypto.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <string.h>

static const char *TAG = "TESLA_CRYPTO";

// Store the identity in RAM so we can access it quickly during BLE handshakes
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

    // 2. Open NVS to check for an existing key
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open("tesla_kvs", NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error opening NVS handle: %s", esp_err_to_name(err));
        return err;
    }

    size_t required_size = ECC_KEY_SIZE;
    err = nvs_get_blob(nvs_handle, "priv_key", g_identity.private_key, &required_size);

    // Prepare the hardware constraints for the key
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attributes, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
    psa_set_key_bits(&attributes, 256);
    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_EXPORT); 

    psa_key_id_t key_id = 0;
    size_t exported_len = 0;

    // 3. Load or Generate
    if (err == ESP_OK && required_size == ECC_KEY_SIZE) {
        ESP_LOGI(TAG, "Found existing Tesla Identity in NVS. Loading...");
        
        // Import the saved raw bytes back into the secure hardware enclave
        status = psa_import_key(&attributes, g_identity.private_key, ECC_KEY_SIZE, &key_id);
        if (status != PSA_SUCCESS) {
            ESP_LOGE(TAG, "Failed to import saved key into PSA: %ld", (long)status);
            nvs_close(nvs_handle);
            return ESP_FAIL;
        }
    } else {
        ESP_LOGW(TAG, "No existing key found. Generating a new Tesla Identity...");
        
        // Generate a new key in hardware
        status = psa_generate_key(&attributes, &key_id);
        if (status != PSA_SUCCESS) {
            ESP_LOGE(TAG, "Failed to generate new key: %ld", (long)status);
            nvs_close(nvs_handle);
            return ESP_FAIL;
        }

        // Export the private key to our struct so we can save it
        status = psa_export_key(key_id, g_identity.private_key, ECC_KEY_SIZE, &exported_len);
        if (status == PSA_SUCCESS) {
            nvs_set_blob(nvs_handle, "priv_key", g_identity.private_key, ECC_KEY_SIZE);
            nvs_commit(nvs_handle);
            ESP_LOGI(TAG, "New private key securely saved to NVS.");
        }
    }

    // 4. Export the Public Key to our struct (we need this to give to the car)
    // PSA automatically derives the public key from the private key during import/generation
    status = psa_export_public_key(key_id, g_identity.public_key, ECC_PUB_KEY_SIZE, &exported_len);
    if (status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "Failed to export public key: %ld", (long)status);
        psa_destroy_key(key_id);
        nvs_close(nvs_handle);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Tesla Crypto Engine Initialized Successfully.");

    // 5. Clean up the hardware enclave reference (we have the bytes in RAM now)
    psa_destroy_key(key_id);
    nvs_close(nvs_handle);
    
    g_is_initialized = true;
    return ESP_OK;
}