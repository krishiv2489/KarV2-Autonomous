#include "ranges.h"
#ifdef KV2_RANGES
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "karv2/hw_pins.h"
#include "karv2/ranging.h"

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static struct { uint64_t stamp; uint16_t mm; } latest[3];

void kv2_range_record(uint8_t sensor, uint16_t mm)
{
    if (sensor >= 3) return;
    portENTER_CRITICAL(&mux);
    latest[sensor].stamp = esp_timer_get_time();
    latest[sensor].mm = mm;
    portEXIT_CRITICAL(&mux);
}

bool kv2_range_take(uint8_t *sensor, uint64_t *stamp, uint16_t *mm)
{
    static unsigned cursor;
    bool found = false;
    portENTER_CRITICAL(&mux);
    for (int n = 0; n < 3; ++n) {
        unsigned i = cursor;
        cursor = (cursor + 1) % 3;
        if (!latest[i].stamp) continue;
        *sensor = i;
        *mm = latest[i].mm;
        *stamp = latest[i].stamp;
        latest[i].stamp = 0;
        found = true;
        break;
    }
    portEXIT_CRITICAL(&mux);
    return found;
}

#ifdef CONFIG_KARV2_SONAR
#ifndef CONFIG_KARV2_SONAR_PINS_REVIEWED
#error "Sonar requires explicit GPIO reservation and strapping review"
#endif
#include "driver/gpio.h"
#include "driver/rmt_tx.h"

static const gpio_num_t trig[] = {GPIO_NUM_13, GPIO_NUM_15};
static const gpio_num_t echo[] = {GPIO_NUM_32, GPIO_NUM_33};
static Kv2Echo pulses[2];
static rmt_channel_handle_t tx[2];
static rmt_encoder_handle_t encoder[2];

static void edge(void *arg)
{
    unsigned i = (uintptr_t)arg;
    portENTER_CRITICAL_ISR(&mux);
    kv2_echo_edge(&pulses[i], esp_timer_get_time(), gpio_get_level(echo[i]));
    portEXIT_CRITICAL_ISR(&mux);
}

static bool setup_sonar(void)
{
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;
    for (unsigned i = 0; i < 2; i++) {
        gpio_config_t input = {.pin_bit_mask = 1ULL << echo[i], .mode = GPIO_MODE_INPUT,
                               .intr_type = GPIO_INTR_ANYEDGE};
        rmt_tx_channel_config_t out = {.gpio_num = trig[i], .clk_src = RMT_CLK_SRC_DEFAULT,
            .resolution_hz = 1000000, .mem_block_symbols = 64, .trans_queue_depth = 1};
        rmt_copy_encoder_config_t copy = {};  /* No fields in ESP-IDF 5.5.7. */
        if (gpio_config(&input) != ESP_OK ||
            gpio_isr_handler_add(echo[i], edge, (void *)(uintptr_t)i) != ESP_OK ||
            rmt_new_tx_channel(&out, &tx[i]) != ESP_OK ||
            rmt_new_copy_encoder(&copy, &encoder[i]) != ESP_OK ||
            rmt_enable(tx[i]) != ESP_OK) return false;
    }
    return true;
}

static void sonar_task(void *arg)
{
    (void)arg;
    static const rmt_symbol_word_t pulse = {.level0=1, .duration0=12, .level1=0, .duration1=2};
    const rmt_transmit_config_t send = {.flags.queue_nonblocking = 1};
    uint64_t next = 0;
    unsigned i = 0;
    for (;;) {
        uint64_t now = esp_timer_get_time();
        uint16_t mm = 0;
        portENTER_CRITICAL(&mux);
        bool done = kv2_echo_poll(&pulses[i], now, &mm);
        portEXIT_CRITICAL(&mux);
        if (done) {
            kv2_range_record(i, mm);
            i ^= 1;
        }
        if (now >= next) {
            next = now + KV2_SONAR_INTERVAL_US;
            portENTER_CRITICAL(&mux);
            pulses[i] = (Kv2Echo){.fired=now, .waiting=true};
            portEXIT_CRITICAL(&mux);
            if (gpio_get_level(echo[i]) ||
                rmt_transmit(tx[i], encoder[i], &pulse, sizeof(pulse), &send) != ESP_OK) {
                portENTER_CRITICAL(&mux);
                pulses[i].waiting = false;
                portEXIT_CRITICAL(&mux);
                kv2_range_record(i, 0);
                i ^= 1;
            }
        }
        vTaskDelay(2);
    }
}
#endif

void kv2_ranges_start(i2c_master_bus_handle_t bus)
{
    (void)bus;
#ifdef CONFIG_KARV2_SONAR
    if (setup_sonar()) xTaskCreate(sonar_task, "kv2_sonar", 3072, NULL, 3, NULL);
#endif
#ifdef CONFIG_KARV2_TOF
    if (bus) kv2_tof_start(bus);
#endif
}
#endif
