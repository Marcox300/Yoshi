#include "yoshi/Gy85.hpp"
#include <cmath>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "yoshi/config.hpp"

namespace yoshi {

static const char* TAG = "gy85";
static constexpr uint8_t ADXL_ADDR[2] = {0x53, 0x1D}, ITG_ADDR[2] = {0x68, 0x69};
static constexpr uint8_t ADXL_BW_RATE = 0x2C, ADXL_POWER_CTL = 0x2D, ADXL_DATA_FORMAT = 0x31, ADXL_DATAX0 = 0x32;
static constexpr uint8_t ITG_WHO_AM_I = 0x00, ITG_SMPLRT_DIV = 0x15, ITG_DLPF_FS = 0x16, ITG_TEMP_OUT_H = 0x1B,
                         ITG_PWR_MGM = 0x3E;
static constexpr float ACC_LSB_PER_G = 256.0f;      // resolucion completa: 3.9 mg/LSB en cualquier rango
static constexpr float GYR_LSB_PER_DPS = 14.375f;
static constexpr int I2C_TIMEOUT_MS = 100;

esp_err_t Gy85::write(i2c_master_dev_handle_t d, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = {reg, val};
    esp_err_t e = i2c_master_transmit(d, b, 2, I2C_TIMEOUT_MS);
    bus_.noteError(e);
    return e;
}

esp_err_t Gy85::readRegs(i2c_master_dev_handle_t d, uint8_t reg, uint8_t* dst, size_t len)
{
    esp_err_t e = i2c_master_transmit_receive(d, &reg, 1, dst, len, I2C_TIMEOUT_MS);
    bus_.noteError(e);
    return e;
}

bool Gy85::begin()
{
    auto attach = [&](const uint8_t (&addrs)[2], i2c_master_dev_handle_t* dev, const char* name) {
        for (uint8_t a : addrs) {
            if (bus_.probe(a) && bus_.addDevice(a, cfg::I2C_HZ, dev) == ESP_OK) {
                ESP_LOGI(TAG, "%s en 0x%02X", name, a);
                return true;
            }
        }
        ESP_LOGW(TAG, "%s de la GY-85 no responde (0x%02X/0x%02X)", name, addrs[0], addrs[1]);
        return false;
    };
    if (!attach(ADXL_ADDR, &acc_, "ADXL345") || !attach(ITG_ADDR, &gyr_, "ITG-3205")) return false;

    uint8_t id = 0;
    if (readRegs(acc_, 0x00, &id, 1) == ESP_OK && id != 0xE5) ESP_LOGW(TAG, "ADXL345 DEVID=0x%02X (esperado 0xE5)", id);
    if (readRegs(gyr_, ITG_WHO_AM_I, &id, 1) == ESP_OK) ESP_LOGI(TAG, "ITG-3205 WHO_AM_I=0x%02X", id);

    esp_err_t e = write(acc_, ADXL_BW_RATE, 0x0A);        // 100 Hz
    e |= write(acc_, ADXL_DATA_FORMAT, 0x0B);              // resolucion completa, +-16 g
    e |= write(acc_, ADXL_POWER_CTL, 0x08);                // medir
    e |= write(gyr_, ITG_PWR_MGM, 0x00);                   // oscilador interno, como la prueba
    vTaskDelay(pdMS_TO_TICKS(50));
    e |= write(gyr_, ITG_SMPLRT_DIV, 9);                   // 1 kHz / 10 = 100 Hz
    e |= write(gyr_, ITG_DLPF_FS, 0x1B);                   // +-2000 dps, DLPF 42 Hz
    vTaskDelay(pdMS_TO_TICKS(50));
    return e == ESP_OK;
}

// Ademas comprueba que el sensor mide de verdad: en reposo |a| ~ 1 g y las muestras cambian (ruido).
// Si no, devuelve false (imuOk = false): la mision acaba en ERROR en vez de guiarse con datos falsos.
bool Gy85::calibrate(int samples)
{
    ESP_LOGI(TAG, "Calibrando giroscopio, robot quieto...");
    bx_ = by_ = bz_ = 0;
    float sx = 0, sy = 0, sz = 0, sa = 0;
    int n = 0;
    bool changed = false;
    ImuSample first;
    for (int i = 0; i < samples; i++) {
        ImuSample s;
        if (read(s) == ESP_OK) {
            if (n == 0) first = s;
            else if (s.ax != first.ax || s.ay != first.ay || s.az != first.az || s.gx != first.gx ||
                     s.gy != first.gy || s.gz != first.gz)
                changed = true;
            sx += s.gx; sy += s.gy; sz += s.gz;
            sa += std::sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
            n++;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (n < samples / 2) return false;
    float g = sa / n;
    if (!changed) {
        ESP_LOGE(TAG, "datos congelados: %d lecturas identicas (a = %.3f %.3f %.3f g)", n, first.ax, first.ay, first.az);
        return false;
    }
    if (g < 0.7f || g > 1.3f) {
        ESP_LOGE(TAG, "en reposo el acelerometro mide %.2f g (deberia ser ~1 g)", g);
        return false;
    }
    bx_ = sx / n; by_ = sy / n; bz_ = sz / n;
    ESP_LOGI(TAG, "offset gyro: %.2f %.2f %.2f dps, |a| en reposo %.2f g", bx_, by_, bz_, g);
    return true;
}

esp_err_t Gy85::read(ImuSample& o)
{
    uint8_t a[6], g[8];
    esp_err_t e = readRegs(acc_, ADXL_DATAX0, a, sizeof(a));
    if (e == ESP_OK) e = readRegs(gyr_, ITG_TEMP_OUT_H, g, sizeof(g));
    if (e != ESP_OK) return e;
    auto le = [&](int i) { return static_cast<int16_t>((a[i + 1] << 8) | a[i]); };   // ADXL345: little endian
    auto be = [&](int i) { return static_cast<int16_t>((g[i] << 8) | g[i + 1]); };   // ITG-3205: big endian
    o.ax = le(0) / ACC_LSB_PER_G;
    o.ay = le(2) / ACC_LSB_PER_G;
    o.az = le(4) / ACC_LSB_PER_G;
    o.tempC = 35.0f + (be(0) + 13200.0f) / 280.0f;
    o.gx = be(2) / GYR_LSB_PER_DPS - bx_;
    o.gy = be(4) / GYR_LSB_PER_DPS - by_;
    o.gz = be(6) / GYR_LSB_PER_DPS - bz_;
    return ESP_OK;
}

}  // namespace yoshi
