#pragma once
#include <stdint.h>
#include "esp_timer.h"
using boolean = bool;
inline uint32_t millis() { return (uint32_t)(esp_timer_get_time() / 1000); }
