#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum { KV2_NO_IMU, KV2_MPU6050, KV2_MPU6500 } Kv2Imu;
Kv2Imu kv2_imu_type(bool read_ok, uint8_t who);
bool kv2_imu_decode(uint8_t who, const uint8_t bytes[14], int16_t accel[3], int16_t gyro[3],
                    int16_t *temp, float ms2[3], float rad_s[3], float *celsius);

/* Skip missed slots without drifting the phase or bursting stale data. */
bool kv2_due(uint64_t now, uint64_t *next, uint32_t period, uint32_t *missed);
