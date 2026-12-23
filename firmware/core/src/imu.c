#include "karv2/imu.h"

Kv2Imu kv2_imu_type(bool read_ok, uint8_t who)
{
    if (!read_ok) return KV2_NO_IMU;
    return who == 0x68 ? KV2_MPU6050 : who == 0x70 ? KV2_MPU6500 : KV2_NO_IMU;
}

static int16_t be16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] << 8 | p[1]);
}

bool kv2_imu_decode(uint8_t who, const uint8_t bytes[14], int16_t accel[3], int16_t gyro[3],
                    int16_t *temp, float ms2[3], float rad_s[3], float *celsius)
{
    const Kv2Imu kind = kv2_imu_type(bytes != 0, who);
    if (!kind) return false;
    for (int i = 0; i < 3; ++i) {
        accel[i] = be16(bytes + 2*i);
        gyro[i] = be16(bytes + 8 + 2*i);
        ms2[i] = accel[i] * (9.80665f / 16384.0f);
        rad_s[i] = gyro[i] * (3.14159265f / (180.0f * 131.0f));
    }
    *temp = be16(bytes + 6);
    *celsius = kind == KV2_MPU6500 ? 21.0f + *temp / 333.87f : 36.53f + *temp / 340.0f;
    return true;
}

bool kv2_due(uint64_t now, uint64_t *next, uint32_t period, uint32_t *missed)
{
    if (!period || now < *next) return false;
    const uint64_t late = (now - *next) / period;
    *missed += (uint32_t)late;
    *next += (late + 1) * period;
    return true;
}
