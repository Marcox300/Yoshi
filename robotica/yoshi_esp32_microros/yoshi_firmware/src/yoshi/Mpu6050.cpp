#include "yoshi/Mpu6050.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "yoshi/config.hpp"

namespace yoshi {

static const char* TAG = "mpu6050";
static constexpr uint8_t REG_SMPLRT_DIV = 0x19, REG_CONFIG = 0x1A, REG_GYRO_CFG = 0x1B, REG_ACCEL_CFG = 0x1C,
                         REG_ACCEL_OUT = 0x3B, REG_PWR_MGMT_1 = 0x6B, REG_WHO_AM_I = 0x75;
static constexpr float ACC_LSB_PER_G = 4096.0f;     // +-8 g
static constexpr float GYR_LSB_PER_DPS = 65.5f;     // +-500 dps
static constexpr int I2C_TIMEOUT_MS = 100;

esp_err_t Mpu6050::writeReg(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = {reg, val};
    esp_err_t e = i2c_master_transmit(dev_, b, 2, I2C_TIMEOUT_MS);
    bus_.noteError(e);
    return e;
}

esp_err_t Mpu6050::readRegs(uint8_t reg, uint8_t* dst, size_t len)
{
    esp_err_t e = i2c_master_transmit_receive(dev_, &reg, 1, dst, len, I2C_TIMEOUT_MS);
    bus_.noteError(e);
    return e;
}

bool Mpu6050::begin()
{
    if (bus_.addDevice(cfg::MPU_ADDR, cfg::I2C_HZ, &dev_) != ESP_OK) return false;
    uint8_t who = 0;
    if (readRegs(REG_WHO_AM_I, &who, 1) != ESP_OK) {
        ESP_LOGW(TAG, "MPU6050 no responde en 0x%02X", cfg::MPU_ADDR);
        return false;
    }
    ESP_LOGI(TAG, "WHO_AM_I=0x%02X", who);       // 0x68 original; algunos clones dan 0x70 / 0x72
    if (writeReg(REG_PWR_MGMT_1, 0x80) != ESP_OK) return false;   // reset
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_err_t e = writeReg(REG_PWR_MGMT_1, 0x01);                 // reloj PLL del giroscopio X
    e |= writeReg(REG_CONFIG, 0x03);                              // DLPF 44 Hz
    e |= writeReg(REG_SMPLRT_DIV, 9);                             // 1 kHz / 10 = 100 Hz
    e |= writeReg(REG_GYRO_CFG, 0x08);
    e |= writeReg(REG_ACCEL_CFG, 0x10);
    vTaskDelay(pdMS_TO_TICKS(50));
    return e == ESP_OK;
}

bool Mpu6050::calibrate(int samples)
{
    ESP_LOGI(TAG, "Calibrando giroscopio, robot quieto...");
    bx_ = by_ = bz_ = 0;
    float sx = 0, sy = 0, sz = 0;
    int n = 0;
    for (int i = 0; i < samples; i++) {
        ImuSample s;
        if (read(s) == ESP_OK) { sx += s.gx; sy += s.gy; sz += s.gz; n++; }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (n < samples / 2) return false;
    bx_ = sx / n; by_ = sy / n; bz_ = sz / n;
    ESP_LOGI(TAG, "offset gyro: %.2f %.2f %.2f dps", bx_, by_, bz_);
    return true;
}

esp_err_t Mpu6050::read(ImuSample& o)
{
    uint8_t r[14];
    esp_err_t e = readRegs(REG_ACCEL_OUT, r, sizeof(r));
    if (e != ESP_OK) return e;
    auto s16 = [&](int i) { return static_cast<int16_t>((r[i] << 8) | r[i + 1]); };
    o.ax = s16(0) / ACC_LSB_PER_G;
    o.ay = s16(2) / ACC_LSB_PER_G;
    o.az = s16(4) / ACC_LSB_PER_G;
    o.tempC = s16(6) / 340.0f + 36.53f;
    o.gx = s16(8) / GYR_LSB_PER_DPS - bx_;
    o.gy = s16(10) / GYR_LSB_PER_DPS - by_;
    o.gz = s16(12) / GYR_LSB_PER_DPS - bz_;
    return ESP_OK;
}

}  // namespace yoshi
