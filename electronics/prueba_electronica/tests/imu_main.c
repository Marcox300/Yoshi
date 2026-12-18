#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "prueba_hw579";

// Bus I2C coincidente con electronics/README.md (compartido con los VL53L0X)
#define PIN_I2C_SDA         GPIO_NUM_25
#define PIN_I2C_SCL         GPIO_NUM_22
#define I2C_CLK_HZ          100000
#define I2C_TIMEOUT_MS      100
#define RAD_TO_DEG          57.2957795f

// --- Direcciones I2C de la IMU 9-DOF HW-579 (GY-85) ---
// 1) Acelerometro ADXL345
#define ADXL345_ADDR_ALT    0x53
#define ADXL345_ADDR_MAIN   0x1D
#define ADXL_REG_DEVID      0x00
#define ADXL_REG_BW_RATE    0x2C
#define ADXL_REG_POWER_CTL  0x2D
#define ADXL_REG_DATA_FMT   0x31
#define ADXL_REG_DATAX0     0x32
#define ADXL_G_PER_LSB      0.00390625f   // Full-res: 3.9 mg/LSB (1/256 g)

// 2) Giroscopio + Temperatura ITG-3205 / ITG-3200
#define ITG3205_ADDR_LOW    0x68
#define ITG3205_ADDR_HIGH   0x69
#define ITG_REG_WHO_AM_I    0x00
#define ITG_REG_SMPLRT_DIV  0x15
#define ITG_REG_DLPF_FS     0x16
#define ITG_REG_TEMP_OUT_H  0x1B
#define ITG_REG_PWR_MGM     0x3E
#define ITG_LSB_PER_DPS     14.375f       // FS_SEL=3 -> +-2000 deg/s

// 3) Magnetometro HMC5883L (0x1E) o clon QMC5883L (0x0D)
#define HMC5883L_ADDR       0x1E
#define QMC5883L_ADDR       0x0D

typedef enum {
    MAG_NONE = 0,
    MAG_HMC5883L,
    MAG_QMC5883L,
} mag_type_t;

static i2c_master_bus_handle_t i2c_bus = NULL;
static i2c_master_dev_handle_t adxl_dev = NULL;
static i2c_master_dev_handle_t itg_dev  = NULL;
static i2c_master_dev_handle_t mag_dev  = NULL;
static mag_type_t mag_type = MAG_NONE;

static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;

static esp_err_t i2c_write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t i2c_read_regs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *dst, size_t len)
{
    return i2c_master_transmit_receive(dev, &reg, 1, dst, len, I2C_TIMEOUT_MS);
}

static esp_err_t add_i2c_dev(uint8_t addr, i2c_master_dev_handle_t *out)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = I2C_CLK_HZ,
    };
    return i2c_master_bus_add_device(i2c_bus, &cfg, out);
}

static void i2c_scan_bus(void)
{
    ESP_LOGI(TAG, "Escaneando bus I2C (SDA=GPIO%d, SCL=GPIO%d)...", PIN_I2C_SDA, PIN_I2C_SCL);
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(i2c_bus, addr, 50) == ESP_OK) {
            const char *hint = "";
            if (addr == 0x53 || addr == 0x1D) hint = " (ADXL345 acelerometro)";
            else if (addr == 0x68 || addr == 0x69) hint = " (ITG-3205 giroscopio)";
            else if (addr == 0x1E) hint = " (HMC5883L magnetometro)";
            else if (addr == 0x0D) hint = " (QMC5883L magnetometro)";
            ESP_LOGI(TAG, "  -> Dispositivo I2C en 0x%02X%s", addr, hint);
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGW(TAG, "  -> Ningun dispositivo encontrado (revisa 3V3, GND, SDA=25, SCL=22)");
    }
}

// ---------- 1) ADXL345 ----------
static bool adxl345_init(void)
{
    uint8_t addr = 0;
    if (i2c_master_probe(i2c_bus, ADXL345_ADDR_ALT, 50) == ESP_OK) {
        addr = ADXL345_ADDR_ALT;
    } else if (i2c_master_probe(i2c_bus, ADXL345_ADDR_MAIN, 50) == ESP_OK) {
        addr = ADXL345_ADDR_MAIN;
    } else {
        ESP_LOGW(TAG, "[--] ADXL345 no detectado");
        return false;
    }

    if (add_i2c_dev(addr, &adxl_dev) != ESP_OK) return false;

    uint8_t devid = 0;
    i2c_read_regs(adxl_dev, ADXL_REG_DEVID, &devid, 1);

    // 100 Hz, Full-Res +-2g (3.9 mg/LSB), modo medida activo
    if (i2c_write_reg(adxl_dev, ADXL_REG_BW_RATE, 0x0A) != ESP_OK) return false;
    if (i2c_write_reg(adxl_dev, ADXL_REG_DATA_FMT, 0x08) != ESP_OK) return false;
    if (i2c_write_reg(adxl_dev, ADXL_REG_POWER_CTL, 0x08) != ESP_OK) return false;

    ESP_LOGI(TAG, "[OK] ADXL345 inicializado en 0x%02X (DEVID=0x%02X)", addr, devid);
    return true;
}

static esp_err_t adxl345_read(float *ax_g, float *ay_g, float *az_g)
{
    uint8_t raw[6] = {0};
    esp_err_t err = i2c_read_regs(adxl_dev, ADXL_REG_DATAX0, raw, sizeof(raw));
    if (err != ESP_OK) return err;

    // ADXL345 entrega los datos en little-endian (LSB primero)
    int16_t rx = (int16_t)((raw[1] << 8) | raw[0]);
    int16_t ry = (int16_t)((raw[3] << 8) | raw[2]);
    int16_t rz = (int16_t)((raw[5] << 8) | raw[4]);

    *ax_g = (float)rx * ADXL_G_PER_LSB;
    *ay_g = (float)ry * ADXL_G_PER_LSB;
    *az_g = (float)rz * ADXL_G_PER_LSB;
    return ESP_OK;
}

// ---------- 2) ITG-3205 ----------
static esp_err_t itg3205_read_raw(float *gx_dps, float *gy_dps, float *gz_dps, float *temp_c)
{
    uint8_t raw[8] = {0};
    esp_err_t err = i2c_read_regs(itg_dev, ITG_REG_TEMP_OUT_H, raw, sizeof(raw));
    if (err != ESP_OK) return err;

    // ITG-3205 entrega los datos en big-endian (MSB primero): TEMP, GX, GY, GZ
    int16_t rt = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t rx = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t ry = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t rz = (int16_t)((raw[6] << 8) | raw[7]);

    *temp_c = 35.0f + (((float)rt + 13200.0f) / 280.0f);
    *gx_dps = ((float)rx / ITG_LSB_PER_DPS) - gyro_bias_x;
    *gy_dps = ((float)ry / ITG_LSB_PER_DPS) - gyro_bias_y;
    *gz_dps = ((float)rz / ITG_LSB_PER_DPS) - gyro_bias_z;
    return ESP_OK;
}

static bool itg3205_init(void)
{
    uint8_t addr = 0;
    if (i2c_master_probe(i2c_bus, ITG3205_ADDR_LOW, 50) == ESP_OK) {
        addr = ITG3205_ADDR_LOW;
    } else if (i2c_master_probe(i2c_bus, ITG3205_ADDR_HIGH, 50) == ESP_OK) {
        addr = ITG3205_ADDR_HIGH;
    } else {
        ESP_LOGW(TAG, "[--] ITG-3205 no detectado");
        return false;
    }

    if (add_i2c_dev(addr, &itg_dev) != ESP_OK) return false;

    uint8_t who = 0;
    i2c_read_regs(itg_dev, ITG_REG_WHO_AM_I, &who, 1);

    // Despertar (oscilador interno), 100 Hz, FS_SEL=3 (+-2000 deg/s) + DLPF 42 Hz
    if (i2c_write_reg(itg_dev, ITG_REG_PWR_MGM, 0x00) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(50));
    if (i2c_write_reg(itg_dev, ITG_REG_SMPLRT_DIV, 9) != ESP_OK) return false;
    if (i2c_write_reg(itg_dev, ITG_REG_DLPF_FS, 0x1B) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(50));

    ESP_LOGI(TAG, "[OK] ITG-3205 inicializado en 0x%02X (WHO_AM_I=0x%02X)", addr, who);

    // Calibracion rapida de offset del giroscopio (~1 s quieto)
    gyro_bias_x = gyro_bias_y = gyro_bias_z = 0.0f;
    float sx = 0.0f, sy = 0.0f, sz = 0.0f;
    int valid = 0;
    ESP_LOGI(TAG, "Calibrando giroscopio ITG-3205... deja el sensor quieto (~1 s)");
    for (int i = 0; i < 100; i++) {
        float gx, gy, gz, tc;
        if (itg3205_read_raw(&gx, &gy, &gz, &tc) == ESP_OK) {
            sx += gx;
            sy += gy;
            sz += gz;
            valid++;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (valid > 0) {
        gyro_bias_x = sx / (float)valid;
        gyro_bias_y = sy / (float)valid;
        gyro_bias_z = sz / (float)valid;
        ESP_LOGI(TAG, "Offset giroscopio: X=%.2f Y=%.2f Z=%.2f dps",
                 gyro_bias_x, gyro_bias_y, gyro_bias_z);
    }
    return true;
}

// ---------- 3) HMC5883L / QMC5883L ----------
static bool mag_init(void)
{
    if (i2c_master_probe(i2c_bus, HMC5883L_ADDR, 50) == ESP_OK) {
        if (add_i2c_dev(HMC5883L_ADDR, &mag_dev) != ESP_OK) return false;
        // CRA: 8 muestras, 15 Hz; CRB: +-1.3 Ga (1090 LSB/Ga); MODE: continuo
        if (i2c_write_reg(mag_dev, 0x00, 0x70) != ESP_OK) return false;
        if (i2c_write_reg(mag_dev, 0x01, 0x20) != ESP_OK) return false;
        if (i2c_write_reg(mag_dev, 0x02, 0x00) != ESP_OK) return false;
        mag_type = MAG_HMC5883L;
        ESP_LOGI(TAG, "[OK] Magnetometro HMC5883L inicializado en 0x%02X", HMC5883L_ADDR);
        return true;
    }

    if (i2c_master_probe(i2c_bus, QMC5883L_ADDR, 50) == ESP_OK) {
        if (add_i2c_dev(QMC5883L_ADDR, &mag_dev) != ESP_OK) return false;
        // SET/RESET = 0x01; CTRL1 = OSR 512, RNG 2G, ODR 50Hz, modo continuo (0x05)
        if (i2c_write_reg(mag_dev, 0x0B, 0x01) != ESP_OK) return false;
        if (i2c_write_reg(mag_dev, 0x09, 0x05) != ESP_OK) return false;
        mag_type = MAG_QMC5883L;
        ESP_LOGI(TAG, "[OK] Magnetometro QMC5883L inicializado en 0x%02X", QMC5883L_ADDR);
        return true;
    }

    ESP_LOGW(TAG, "[--] Magnetometro (HMC5883L/QMC5883L) no detectado");
    mag_type = MAG_NONE;
    return false;
}

static esp_err_t mag_read(float *mx_ut, float *my_ut, float *mz_ut)
{
    uint8_t raw[6] = {0};
    if (mag_type == MAG_HMC5883L) {
        esp_err_t err = i2c_read_regs(mag_dev, 0x03, raw, sizeof(raw));
        if (err != ESP_OK) return err;
        // HMC5883L: big-endian, orden X, Z, Y (10.9 LSB/uT en +-1.3 Ga)
        int16_t rx = (int16_t)((raw[0] << 8) | raw[1]);
        int16_t rz = (int16_t)((raw[2] << 8) | raw[3]);
        int16_t ry = (int16_t)((raw[4] << 8) | raw[5]);
        *mx_ut = (float)rx / 10.9f;
        *my_ut = (float)ry / 10.9f;
        *mz_ut = (float)rz / 10.9f;
        return ESP_OK;
    } else if (mag_type == MAG_QMC5883L) {
        esp_err_t err = i2c_read_regs(mag_dev, 0x00, raw, sizeof(raw));
        if (err != ESP_OK) return err;
        // QMC5883L: little-endian, orden X, Y, Z (120 LSB/uT en +-2 G)
        int16_t rx = (int16_t)((raw[1] << 8) | raw[0]);
        int16_t ry = (int16_t)((raw[3] << 8) | raw[2]);
        int16_t rz = (int16_t)((raw[5] << 8) | raw[4]);
        *mx_ut = (float)rx / 120.0f;
        *my_ut = (float)ry / 120.0f;
        *mz_ut = (float)rz / 120.0f;
        return ESP_OK;
    }
    return ESP_ERR_INVALID_STATE;
}

static void imu_task(void *arg)
{
    (void)arg;

    i2c_scan_bus();

    bool has_acc = adxl345_init();
    bool has_gyr = itg3205_init();
    bool has_mag = mag_init();

    if (!has_acc && !has_gyr && !has_mag) {
        ESP_LOGE(TAG, "No se detecto ningun sensor de la HW-579. Revisa conexiones.");
    } else {
        ESP_LOGI(TAG, "Lectura iniciada. Mueve, inclina y gira la HW-579 para comprobar los 9 ejes...");
    }

    while (1) {
        char line[220];
        int pos = 0;

        if (has_acc) {
            float ax, ay, az;
            if (adxl345_read(&ax, &ay, &az) == ESP_OK) {
                float roll  = atan2f(ay, az) * RAD_TO_DEG;
                float pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
                pos += snprintf(line + pos, sizeof(line) - pos,
                                "Acc[g]:%+5.2f,%+5.2f,%+5.2f R/P:%+5.1f/%+5.1f | ",
                                ax, ay, az, roll, pitch);
            } else {
                pos += snprintf(line + pos, sizeof(line) - pos, "Acc:ERR | ");
            }
        }

        if (has_gyr) {
            float gx, gy, gz, tc;
            if (itg3205_read_raw(&gx, &gy, &gz, &tc) == ESP_OK) {
                pos += snprintf(line + pos, sizeof(line) - pos,
                                "Gyr[dps]:%+6.1f,%+6.1f,%+6.1f T:%4.1fC | ",
                                gx, gy, gz, tc);
            } else {
                pos += snprintf(line + pos, sizeof(line) - pos, "Gyr:ERR | ");
            }
        }

        if (has_mag) {
            float mx, my, mz;
            if (mag_read(&mx, &my, &mz) == ESP_OK) {
                float heading = atan2f(my, mx) * RAD_TO_DEG;
                if (heading < 0.0f) heading += 360.0f;
                pos += snprintf(line + pos, sizeof(line) - pos,
                                "Mag[uT]:%+5.1f,%+5.1f,%+5.1f Hdg:%5.1f",
                                mx, my, mz, heading);
            } else {
                pos += snprintf(line + pos, sizeof(line) - pos, "Mag:ERR");
            }
        }

        if (pos > 0) {
            ESP_LOGI(TAG, "%s", line);
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Prueba IMU 9-DOF HW-579 / GY-85 (ADXL345 + ITG-3205 + HMC/QMC5883L) ===");

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_bus));

    xTaskCreate(imu_task, "imu_task", 4096, NULL, 5, NULL);
}
