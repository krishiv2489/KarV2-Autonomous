#include "esp32_serial_transport.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"

#define KV2_UART_RX_BUF_SIZE 2048
#define KV2_UART_TX_BUF_SIZE 2048

/* UART0 is the physical CP2102 link on the verified ESP32 board.  Keep this
 * guard close to the transport so a future config cannot silently restore the
 * old "no change" pin mapping while the console remains disabled. */
#if CONFIG_IDF_TARGET_ESP32 && (CONFIG_MICROROS_UART_TXD != 1 || CONFIG_MICROROS_UART_RXD != 3)
#error "KarV2 UART0 transport must explicitly map TX=GPIO1 and RX=GPIO3"
#endif

bool kv2_serial_open(struct uxrCustomTransport *transport)
{
    if (transport == NULL || transport->args == NULL) {
        return false;
    }
    const uart_port_t port = (uart_port_t)(*(const size_t *)transport->args);
    if (uart_is_driver_installed(port)) {
        (void)uart_driver_delete(port);
    }

    const uart_config_t uart_cfg = {
        .baud_rate = CONFIG_KARV2_MICROROS_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_param_config(port, &uart_cfg) != ESP_OK) {
        return false;
    }
    if (uart_set_pin(port,
                     CONFIG_MICROROS_UART_TXD,
                     CONFIG_MICROROS_UART_RXD,
                     CONFIG_MICROROS_UART_RTS,
                     CONFIG_MICROROS_UART_CTS) != ESP_OK) {
        return false;
    }
    if (uart_driver_install(port, KV2_UART_RX_BUF_SIZE, KV2_UART_TX_BUF_SIZE, 0, NULL, 0) != ESP_OK) {
        return false;
    }
    (void)uart_flush_input(port);
    return true;
}

bool kv2_serial_close(struct uxrCustomTransport *transport)
{
    if (transport == NULL || transport->args == NULL) {
        return false;
    }
    const uart_port_t port = (uart_port_t)(*(const size_t *)transport->args);
    if (!uart_is_driver_installed(port)) {
        return true;
    }
    return uart_driver_delete(port) == ESP_OK;
}

size_t kv2_serial_write(struct uxrCustomTransport *transport,
                        const uint8_t *buf,
                        size_t len,
                        uint8_t *err)
{
    if (transport == NULL || transport->args == NULL || buf == NULL) {
        if (err) {
            *err = 1;
        }
        return 0;
    }
    const uart_port_t port = (uart_port_t)(*(const size_t *)transport->args);
    const int tx_bytes = uart_write_bytes(port, (const char *)buf, len);
    if (tx_bytes < 0) {
        if (err) {
            *err = 1;
        }
        return 0;
    }
    if (err) {
        *err = 0;
    }
    return (size_t)tx_bytes;
}

size_t kv2_serial_read(struct uxrCustomTransport *transport,
                       uint8_t *buf,
                       size_t len,
                       int timeout_ms,
                       uint8_t *err)
{
    if (transport == NULL || transport->args == NULL || buf == NULL) {
        if (err) {
            *err = 1;
        }
        return 0;
    }
    const uart_port_t port = (uart_port_t)(*(const size_t *)transport->args);
    TickType_t ticks = 0;
    if (timeout_ms > 0) {
        ticks = pdMS_TO_TICKS((uint32_t)timeout_ms);
        if (ticks == 0) {
            ticks = 1;
        }
    }
    const int rx_bytes = uart_read_bytes(port, buf, len, ticks);
    if (rx_bytes < 0) {
        if (err) {
            *err = 1;
        }
        return 0;
    }
    if (err) {
        *err = 0;
    }
    return (size_t)rx_bytes;
}
