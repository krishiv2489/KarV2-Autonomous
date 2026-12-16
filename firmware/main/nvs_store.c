#include "nvs_store.h"

#include <string.h>

#include "nvs.h"
#include "nvs_flash.h"

#define KV2_NVS_NAMESPACE "kv2cfg"
#define KV2_NVS_SLOT_A "slot_a"
#define KV2_NVS_SLOT_B "slot_b"

static bool s_nvs_ready = false;

static bool read_slot(nvs_handle_t handle, const char *key, Kv2Config *out_cfg)
{
    Kv2ConfigBlob blob;
    size_t length = sizeof(blob);
    const esp_err_t err = nvs_get_blob(handle, key, &blob, &length);
    return err == ESP_OK && length == sizeof(blob) && kv2_config_from_blob(&blob, out_cfg);
}

bool kv2_nvs_init(void)
{
    /* Never erase NVS blindly on init error; fall back to safe RAM defaults if NVS unavailable. */
    const esp_err_t err = nvs_flash_init();
    s_nvs_ready = (err == ESP_OK || err == ESP_ERR_INVALID_STATE);
    return s_nvs_ready;
}

bool kv2_nvs_load(Kv2Config *out_cfg)
{
    if (!s_nvs_ready || out_cfg == NULL) {
        return false;
    }
    nvs_handle_t handle = 0;
    if (nvs_open(KV2_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    Kv2Config slot_a;
    Kv2Config slot_b;
    const bool valid_a = read_slot(handle, KV2_NVS_SLOT_A, &slot_a);
    const bool valid_b = read_slot(handle, KV2_NVS_SLOT_B, &slot_b);
    nvs_close(handle);

    if (!valid_a && !valid_b) {
        return false;
    }
    if (valid_a && (!valid_b || slot_a.generation >= slot_b.generation)) {
        *out_cfg = slot_a;
    } else {
        *out_cfg = slot_b;
    }
    return true;
}

esp_err_t kv2_nvs_save(const Kv2Config *cfg)
{
    if (!s_nvs_ready || cfg == NULL || !kv2_config_validate(cfg) || cfg->generation == 0u) {
        return ESP_ERR_INVALID_STATE;
    }
    Kv2ConfigBlob blob;
    kv2_config_to_blob(cfg, &blob);
    const char *key = ((blob.generation & 1u) != 0u) ? KV2_NVS_SLOT_A : KV2_NVS_SLOT_B;

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(KV2_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(handle, key, &blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK) {
        return err;
    }

    /* Readback & verify CRC and contents before acknowledging persistence. */
    err = nvs_open(KV2_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return err;
    }
    Kv2Config verified;
    const bool ok = read_slot(handle, key, &verified);
    nvs_close(handle);
    if (!ok || verified.revision != cfg->revision || verified.generation != cfg->generation ||
        memcmp(verified.encoder_ppr, cfg->encoder_ppr, sizeof(cfg->encoder_ppr)) != 0 ||
        memcmp(verified.motor_invert, cfg->motor_invert, sizeof(cfg->motor_invert)) != 0) {
        return ESP_ERR_INVALID_CRC;
    }
    return ESP_OK;
}
