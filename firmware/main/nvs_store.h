#pragma once

#include <stdbool.h>

#include "esp_err.h"
#include "karv2/config_store.h"

#ifdef __cplusplus
extern "C" {
#endif

bool kv2_nvs_init(void);
bool kv2_nvs_load(Kv2Config *out_cfg);
esp_err_t kv2_nvs_save(const Kv2Config *cfg);

#ifdef __cplusplus
}
#endif
