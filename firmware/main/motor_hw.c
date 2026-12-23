#include "motor_hw.h"
#include "karv2/wheel_output.h"

#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "sdkconfig.h"

#define KV2_LEDC_MODE LEDC_LOW_SPEED_MODE

static const gpio_num_t k_rpwm_pins[KV2_WHEEL_COUNT] = {
    [KV2_WHEEL_FL] = (gpio_num_t)KV2_RPWM_FL_GPIO,
    [KV2_WHEEL_FR] = (gpio_num_t)KV2_RPWM_FR_GPIO,
    [KV2_WHEEL_RL] = (gpio_num_t)KV2_RPWM_RL_GPIO,
    [KV2_WHEEL_RR] = (gpio_num_t)KV2_RPWM_RR_GPIO,
};

static const gpio_num_t k_lpwm_pins[KV2_WHEEL_COUNT] = {
    [KV2_WHEEL_FL] = (gpio_num_t)KV2_LPWM_FL_GPIO,
    [KV2_WHEEL_FR] = (gpio_num_t)KV2_LPWM_FR_GPIO,
    [KV2_WHEEL_RL] = (gpio_num_t)KV2_LPWM_RL_GPIO,
    [KV2_WHEEL_RR] = (gpio_num_t)KV2_LPWM_RR_GPIO,
};

#ifdef CONFIG_KARV2_INHIBIT_GPIO_ENABLED
/* Set only after GPIO4 has been configured successfully.  A failed or
 * incomplete feedback-input setup must never be interpreted as RELEASED_RUN. */
static bool s_inhibit_feedback_ready = false;
#endif

static bool safe_output_pin(gpio_num_t pin)
{
    return gpio_set_level(pin, 0) == ESP_OK &&
           gpio_set_direction(pin, GPIO_MODE_OUTPUT) == ESP_OK &&
           gpio_set_level(pin, 0) == ESP_OK;
}

void kv2_motor_hw_safe_boot(void)
{
    (void)safe_output_pin((gpio_num_t)KV2_ENABLE_GPIO);
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        (void)safe_output_pin(k_rpwm_pins[i]);
        (void)safe_output_pin(k_lpwm_pins[i]);
    }
}

esp_err_t kv2_motor_hw_init(void)
{
#ifdef CONFIG_KARV2_INHIBIT_GPIO_ENABLED
    s_inhibit_feedback_ready = false;
#endif
    if (!safe_output_pin((gpio_num_t)KV2_ENABLE_GPIO)) {
        return ESP_FAIL;
    }
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        if (!safe_output_pin(k_rpwm_pins[i]) || !safe_output_pin(k_lpwm_pins[i])) {
            return ESP_FAIL;
        }
    }

#ifdef CONFIG_KARV2_INHIBIT_GPIO_ENABLED
    const gpio_config_t inhibit_cfg = {
        .pin_bit_mask = (1ULL << KV2_INHIBIT_FEEDBACK_GPIO),
        .mode = GPIO_MODE_INPUT,
#ifdef CONFIG_KARV2_INHIBIT_ACTIVE_LOW
        /* Released/run actively drives HIGH; open/lost feedback is biased LOW. */
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
#else
        /* Opposite polarity keeps an open/lost feedback input asserted. */
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
#endif
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t inh_err = gpio_config(&inhibit_cfg);
    if (inh_err != ESP_OK) {
        return inh_err;
    }
    s_inhibit_feedback_ready = true;
#endif

    const ledc_timer_config_t timer = {
        .speed_mode = KV2_LEDC_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz = KV2_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
        .deconfigure = false,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        return err;
    }

    for (int i = 0; i < KV2_WHEEL_COUNT * 2; ++i) {
        const ledc_channel_config_t ch = {
            .gpio_num = (i % 2 == 0) ? k_rpwm_pins[i / 2] : k_lpwm_pins[i / 2],
            .speed_mode = KV2_LEDC_MODE,
            .channel = (ledc_channel_t)i,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
            .sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD,
            .flags = {.output_invert = 0},
        };
        err = ledc_channel_config(&ch);
        if (err != ESP_OK) {
            return err;
        }
    }
    return kv2_motor_hw_force_zero() ? ESP_OK : ESP_FAIL;
}

static int8_t s_last_dir[KV2_WHEEL_COUNT] = {0, 0, 0, 0};

bool kv2_motor_hw_force_zero(void)
{
    bool ok = (gpio_set_level((gpio_num_t)KV2_ENABLE_GPIO, 0) == ESP_OK);
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        s_last_dir[i] = 0;
    }
    for (int i = 0; i < KV2_WHEEL_COUNT * 2; ++i) {
        if (ledc_set_duty(KV2_LEDC_MODE, (ledc_channel_t)i, 0) != ESP_OK) {
            ok = false;
        }
        if (ledc_update_duty(KV2_LEDC_MODE, (ledc_channel_t)i) != ESP_OK) {
            ok = false;
        }
    }
    return ok;
}

bool kv2_motor_hw_apply(const int16_t applied_duty_pct[KV2_WHEEL_COUNT],
                        const uint8_t motor_invert[KV2_WHEEL_COUNT])
{
    bool any_nonzero = false;
    bool need_disable_before_update = false;
    int directed_vals[KV2_WHEEL_COUNT] = {0};
    int8_t next_dir[KV2_WHEEL_COUNT] = {0};

    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        int req = (int)applied_duty_pct[i];
        if (!kv2_bridge_duty(req, motor_invert[i], &directed_vals[i])) {
            (void)kv2_motor_hw_force_zero();
            return false;
        }
        const int directed = directed_vals[i];
        next_dir[i] = (directed > 0) ? 1 : ((directed < 0) ? -1 : 0);
        if (directed != 0) {
            any_nonzero = true;
        }
        if (s_last_dir[i] != 0 && next_dir[i] != 0 && next_dir[i] != s_last_dir[i]) {
            need_disable_before_update = true;
        }
    }

    if (!any_nonzero || need_disable_before_update) {
        if (gpio_set_level((gpio_num_t)KV2_ENABLE_GPIO, 0) != ESP_OK) {
            return false;
        }
    }

    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        const int directed = directed_vals[i];
        const uint32_t pwm = (uint32_t)((abs(directed) * (int)KV2_LEDC_MAX_DUTY + 50) / 100);
        if (ledc_set_duty(KV2_LEDC_MODE, (ledc_channel_t)(2 * i), directed > 0 ? pwm : 0u) != ESP_OK ||
            ledc_set_duty(KV2_LEDC_MODE, (ledc_channel_t)(2 * i + 1), directed < 0 ? pwm : 0u) != ESP_OK) {
            (void)kv2_motor_hw_force_zero();
            return false;
        }
    }
    for (int i = 0; i < KV2_WHEEL_COUNT * 2; ++i) {
        if (ledc_update_duty(KV2_LEDC_MODE, (ledc_channel_t)i) != ESP_OK) {
            (void)kv2_motor_hw_force_zero();
            return false;
        }
    }
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        s_last_dir[i] = next_dir[i];
    }
    return gpio_set_level((gpio_num_t)KV2_ENABLE_GPIO, any_nonzero ? 1 : 0) == ESP_OK;
}

uint8_t kv2_motor_hw_read_inhibit(void)
{
#ifdef CONFIG_KARV2_INHIBIT_GPIO_ENABLED
    if (!s_inhibit_feedback_ready) {
        return 0u; /* KV2_INHIBIT_UNKNOWN; never infer release after init failure. */
    }
    const int lvl = gpio_get_level((gpio_num_t)KV2_INHIBIT_FEEDBACK_GPIO);
    if (lvl != 0 && lvl != 1) {
        return 0u; /* KV2_INHIBIT_UNKNOWN; invalid GPIO read is fail-closed. */
    }
#ifdef CONFIG_KARV2_INHIBIT_ACTIVE_LOW
    return (lvl == 0) ? 1u : 2u; /* 1=ASSERTED_STOP, 2=RELEASED_RUN */
#else
    return (lvl != 0) ? 1u : 2u;
#endif
#else
    return 0u; /* KV2_INHIBIT_UNKNOWN */
#endif
}
