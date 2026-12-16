#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <uxr/client/transport.h>

#ifdef __cplusplus
extern "C" {
#endif

bool kv2_serial_open(struct uxrCustomTransport *transport);
bool kv2_serial_close(struct uxrCustomTransport *transport);
size_t kv2_serial_write(struct uxrCustomTransport *transport,
                        const uint8_t *buf,
                        size_t len,
                        uint8_t *err);
size_t kv2_serial_read(struct uxrCustomTransport *transport,
                       uint8_t *buf,
                       size_t len,
                       int timeout_ms,
                       uint8_t *err);

#ifdef __cplusplus
}
#endif
