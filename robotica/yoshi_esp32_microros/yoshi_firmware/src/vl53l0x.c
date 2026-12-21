#include "vl53l0x.h"

#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "vl53l0x";

#define I2C_XFER_TIMEOUT_MS 100

// VL53L0X register addresses (ST API / Pololu VL53L0X)
enum {
    REG_SYSRANGE_START                              = 0x00,
    REG_SYSTEM_SEQUENCE_CONFIG                      = 0x01,
    REG_SYSTEM_INTERRUPT_CONFIG_GPIO                = 0x0A,
    REG_SYSTEM_INTERRUPT_CLEAR                      = 0x0B,
    REG_RESULT_INTERRUPT_STATUS                     = 0x13,
    REG_RESULT_RANGE_STATUS                         = 0x14,
    REG_ALGO_PHASECAL_LIM                           = 0x30,
    REG_ALGO_PHASECAL_CONFIG_TIMEOUT                = 0x30,
    REG_GLOBAL_CONFIG_VCSEL_WIDTH                   = 0x32,
    REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT = 0x44,
    REG_MSRC_CONFIG_TIMEOUT_MACROP                  = 0x46,
    REG_FINAL_RANGE_CONFIG_VALID_PHASE_LOW          = 0x47,
    REG_FINAL_RANGE_CONFIG_VALID_PHASE_HIGH         = 0x48,
    REG_PRE_RANGE_CONFIG_VCSEL_PERIOD               = 0x50,
    REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI          = 0x51,
    REG_PRE_RANGE_CONFIG_VALID_PHASE_LOW            = 0x56,
    REG_PRE_RANGE_CONFIG_VALID_PHASE_HIGH           = 0x57,
    REG_MSRC_CONFIG_CONTROL                         = 0x60,
    REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD             = 0x70,
    REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI        = 0x71,
    REG_GPIO_HV_MUX_ACTIVE_HIGH                     = 0x84,
    REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV           = 0x89,
    REG_I2C_SLAVE_DEVICE_ADDRESS                    = 0x8A,
    REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0            = 0xB0,
    REG_IDENTIFICATION_MODEL_ID                     = 0xC0,
};

typedef struct {
    bool tcc;
    bool msrc;
    bool dss;
    bool pre_range;
    bool final_range;
} seq_step_enables_t;

typedef struct {
    uint16_t pre_range_vcsel_period_pclks;
    uint16_t final_range_vcsel_period_pclks;
    uint16_t msrc_dss_tcc_mclks;
    uint16_t pre_range_mclks;
    uint16_t final_range_mclks;
    uint32_t msrc_dss_tcc_us;
    uint32_t pre_range_us;
    uint32_t final_range_us;
} seq_step_timeouts_t;

static esp_err_t write_reg(vl53l0x_t *s, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s->dev, buf, sizeof(buf), I2C_XFER_TIMEOUT_MS);
}

static esp_err_t write_reg16(vl53l0x_t *s, uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    return i2c_master_transmit(s->dev, buf, sizeof(buf), I2C_XFER_TIMEOUT_MS);
}

static esp_err_t write_multi(vl53l0x_t *s, uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[1 + 16];
    if (len > 16) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    return i2c_master_transmit(s->dev, buf, 1 + len, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t read_reg(vl53l0x_t *s, uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s->dev, &reg, 1, val, 1, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t read_reg16(vl53l0x_t *s, uint8_t reg, uint16_t *val)
{
    uint8_t buf[2] = {0};
    esp_err_t err = i2c_master_transmit_receive(s->dev, &reg, 1, buf, 2, I2C_XFER_TIMEOUT_MS);
    if (err == ESP_OK) {
        *val = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    }
    return err;
}

static esp_err_t read_multi(vl53l0x_t *s, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s->dev, &reg, 1, data, len, I2C_XFER_TIMEOUT_MS);
}

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static uint8_t encode_vcsel_period(uint8_t period_pclks)
{
    return (period_pclks >> 1) - 1;
}

static uint8_t decode_vcsel_period(uint8_t reg_val)
{
    return (uint8_t)((reg_val + 1) << 1);
}

static uint32_t calc_macro_period_ns(uint8_t vcsel_period_pclks)
{
    return ((((uint32_t)2304 * vcsel_period_pclks * 1655) + 500) / 1000);
}

static uint16_t decode_timeout(uint16_t reg_val)
{
    return (uint16_t)(((reg_val & 0x00FF) << ((reg_val & 0xFF00) >> 8)) + 1);
}

static uint16_t encode_timeout(uint32_t timeout_mclks)
{
    if (timeout_mclks == 0) {
        return 0;
    }
    uint32_t ls_byte = timeout_mclks - 1;
    uint16_t ms_byte = 0;
    while ((ls_byte & 0xFFFFFF00U) > 0) {
        ls_byte >>= 1;
        ms_byte++;
    }
    return (uint16_t)((ms_byte << 8) | (ls_byte & 0xFF));
}

static uint32_t timeout_mclks_to_us(uint16_t timeout_mclks, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = calc_macro_period_ns(vcsel_period_pclks);
    return (uint32_t)((((uint64_t)timeout_mclks * macro_period_ns) + 500) / 1000);
}

static uint32_t timeout_us_to_mclks(uint32_t timeout_us, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = calc_macro_period_ns(vcsel_period_pclks);
    return (uint32_t)((((uint64_t)timeout_us * 1000) + (macro_period_ns / 2)) / macro_period_ns);
}

static esp_err_t get_sequence_step_enables(vl53l0x_t *s, seq_step_enables_t *en)
{
    uint8_t sc = 0;
    esp_err_t err = read_reg(s, REG_SYSTEM_SEQUENCE_CONFIG, &sc);
    if (err != ESP_OK) return err;

    en->tcc         = ((sc >> 4) & 0x01) != 0;
    en->dss         = ((sc >> 3) & 0x01) != 0;
    en->msrc        = ((sc >> 2) & 0x01) != 0;
    en->pre_range   = ((sc >> 6) & 0x01) != 0;
    en->final_range = ((sc >> 7) & 0x01) != 0;
    return ESP_OK;
}

static esp_err_t get_sequence_step_timeouts(vl53l0x_t *s,
                                            const seq_step_enables_t *en,
                                            seq_step_timeouts_t *to)
{
    esp_err_t err;
    uint8_t reg8 = 0;
    uint16_t reg16 = 0;

    if ((err = read_reg(s, REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, &reg8)) != ESP_OK) return err;
    to->pre_range_vcsel_period_pclks = decode_vcsel_period(reg8);

    if ((err = read_reg(s, REG_MSRC_CONFIG_TIMEOUT_MACROP, &reg8)) != ESP_OK) return err;
    to->msrc_dss_tcc_mclks = (uint16_t)(reg8 + 1);
    to->msrc_dss_tcc_us = timeout_mclks_to_us(to->msrc_dss_tcc_mclks,
                                              (uint8_t)to->pre_range_vcsel_period_pclks);

    if ((err = read_reg16(s, REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, &reg16)) != ESP_OK) return err;
    to->pre_range_mclks = decode_timeout(reg16);
    to->pre_range_us = timeout_mclks_to_us(to->pre_range_mclks,
                                           (uint8_t)to->pre_range_vcsel_period_pclks);

    if ((err = read_reg(s, REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, &reg8)) != ESP_OK) return err;
    to->final_range_vcsel_period_pclks = decode_vcsel_period(reg8);

    if ((err = read_reg16(s, REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, &reg16)) != ESP_OK) return err;
    to->final_range_mclks = decode_timeout(reg16);
    if (en->pre_range && to->final_range_mclks > to->pre_range_mclks) {
        to->final_range_mclks -= to->pre_range_mclks;
    }
    to->final_range_us = timeout_mclks_to_us(to->final_range_mclks,
                                             (uint8_t)to->final_range_vcsel_period_pclks);
    return ESP_OK;
}

static esp_err_t get_timing_budget_us(vl53l0x_t *s, uint32_t *budget_us)
{
    seq_step_enables_t en;
    seq_step_timeouts_t to;
    esp_err_t err;

    if ((err = get_sequence_step_enables(s, &en)) != ESP_OK) return err;
    if ((err = get_sequence_step_timeouts(s, &en, &to)) != ESP_OK) return err;

    uint32_t total = 1910 + 960; // StartOverhead + EndOverhead
    if (en.tcc) total += to.msrc_dss_tcc_us + 590;
    if (en.dss) {
        total += 2 * (to.msrc_dss_tcc_us + 690);
    } else if (en.msrc) {
        total += to.msrc_dss_tcc_us + 660;
    }
    if (en.pre_range) total += to.pre_range_us + 660;
    if (en.final_range) total += to.final_range_us + 550;

    *budget_us = total;
    return ESP_OK;
}

static esp_err_t get_spad_info(vl53l0x_t *s, uint8_t *count, bool *type_is_aperture)
{
    esp_err_t err;
    uint8_t tmp = 0;

    if ((err = write_reg(s, 0x80, 0x01)) != ESP_OK) return err;
    if ((err = write_reg(s, 0xFF, 0x01)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x00, 0x00)) != ESP_OK) return err;

    if ((err = write_reg(s, 0xFF, 0x06)) != ESP_OK) return err;
    if ((err = read_reg(s, 0x83, &tmp)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x83, tmp | 0x04)) != ESP_OK) return err;
    if ((err = write_reg(s, 0xFF, 0x07)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x81, 0x01)) != ESP_OK) return err;

    if ((err = write_reg(s, 0x80, 0x01)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x94, 0x6B)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x83, 0x00)) != ESP_OK) return err;

    int64_t start = now_ms();
    do {
        if ((err = read_reg(s, 0x83, &tmp)) != ESP_OK) return err;
        if (now_ms() - start > (int64_t)s->timeout_ms) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    } while (tmp == 0x00);

    if ((err = write_reg(s, 0x83, 0x01)) != ESP_OK) return err;
    if ((err = read_reg(s, 0x92, &tmp)) != ESP_OK) return err;

    *count = tmp & 0x7F;
    *type_is_aperture = ((tmp >> 7) & 0x01) != 0;

    if ((err = write_reg(s, 0x81, 0x00)) != ESP_OK) return err;
    if ((err = write_reg(s, 0xFF, 0x06)) != ESP_OK) return err;
    if ((err = read_reg(s, 0x83, &tmp)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x83, tmp & (uint8_t)~0x04)) != ESP_OK) return err;
    if ((err = write_reg(s, 0xFF, 0x01)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x00, 0x01)) != ESP_OK) return err;

    if ((err = write_reg(s, 0xFF, 0x00)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x80, 0x00)) != ESP_OK) return err;

    return ESP_OK;
}

static esp_err_t perform_single_ref_calibration(vl53l0x_t *s, uint8_t vhv_init_byte)
{
    esp_err_t err;
    uint8_t status = 0;

    if ((err = write_reg(s, REG_SYSRANGE_START, 0x01 | vhv_init_byte)) != ESP_OK) return err;

    int64_t start = now_ms();
    do {
        if ((err = read_reg(s, REG_RESULT_INTERRUPT_STATUS, &status)) != ESP_OK) return err;
        if (now_ms() - start > (int64_t)s->timeout_ms) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    } while ((status & 0x07) == 0);

    if ((err = write_reg(s, REG_SYSTEM_INTERRUPT_CLEAR, 0x01)) != ESP_OK) return err;
    if ((err = write_reg(s, REG_SYSRANGE_START, 0x00)) != ESP_OK) return err;

    return ESP_OK;
}

static esp_err_t load_default_tuning_settings(vl53l0x_t *s)
{
    static const uint8_t tuning[][2] = {
        {0xFF, 0x01}, {0x00, 0x00},
        {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00}, {0x11, 0x00},
        {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00},
        {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00}, {0x30, 0x20},
        {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00}, {0x31, 0x04},
        {0x32, 0x03}, {0x40, 0x83}, {0x46, 0x25}, {0x60, 0x00},
        {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00}, {0x52, 0x96},
        {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00},
        {0x64, 0x00}, {0x65, 0x00}, {0x66, 0xA0},
        {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF}, {0x4A, 0x00},
        {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00}, {0x78, 0x21},
        {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF},
        {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40}, {0x0E, 0x06},
        {0x20, 0x1A}, {0x43, 0x40},
        {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44},
        {0xFF, 0x01}, {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04},
        {0xFF, 0x00}, {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08},
        {0x48, 0x28}, {0x67, 0x00}, {0x70, 0x04}, {0x71, 0x01},
        {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00},
        {0xFF, 0x01}, {0x0D, 0x01},
        {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8},
        {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01},
        {0xFF, 0x00}, {0x80, 0x00},
    };

    for (size_t i = 0; i < sizeof(tuning) / sizeof(tuning[0]); i++) {
        esp_err_t err = write_reg(s, tuning[i][0], tuning[i][1]);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

esp_err_t vl53l0x_set_signal_rate_limit(vl53l0x_t *s, float limit_mcps)
{
    if (limit_mcps < 0.0f || limit_mcps > 511.99f) {
        return ESP_ERR_INVALID_ARG;
    }
    uint16_t raw = (uint16_t)(limit_mcps * 128.0f);
    return write_reg16(s, REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, raw);
}

esp_err_t vl53l0x_set_timing_budget_us(vl53l0x_t *s, uint32_t budget_us)
{
    seq_step_enables_t en;
    seq_step_timeouts_t to;
    esp_err_t err;

    if ((err = get_sequence_step_enables(s, &en)) != ESP_OK) return err;
    if ((err = get_sequence_step_timeouts(s, &en, &to)) != ESP_OK) return err;

    uint32_t used = 1910 + 960;
    if (en.tcc) used += to.msrc_dss_tcc_us + 590;
    if (en.dss) {
        used += 2 * (to.msrc_dss_tcc_us + 690);
    } else if (en.msrc) {
        used += to.msrc_dss_tcc_us + 660;
    }
    if (en.pre_range) used += to.pre_range_us + 660;

    if (en.final_range) {
        used += 550;
        if (used > budget_us) {
            return ESP_ERR_INVALID_ARG;
        }
        uint32_t final_us = budget_us - used;
        uint32_t final_mclks = timeout_us_to_mclks(final_us,
                                                   (uint8_t)to.final_range_vcsel_period_pclks);
        if (en.pre_range) {
            final_mclks += to.pre_range_mclks;
        }
        if ((err = write_reg16(s, REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI,
                               encode_timeout(final_mclks))) != ESP_OK) {
            return err;
        }
        s->measurement_timing_budget_us = budget_us;
    }
    return ESP_OK;
}

esp_err_t vl53l0x_set_vcsel_pulse_period(vl53l0x_t *s,
                                         vl53l0x_vcsel_period_t type,
                                         uint8_t period_pclks)
{
    uint8_t vcsel_reg = encode_vcsel_period(period_pclks);
    seq_step_enables_t en;
    seq_step_timeouts_t to;
    esp_err_t err;

    if ((err = get_sequence_step_enables(s, &en)) != ESP_OK) return err;
    if ((err = get_sequence_step_timeouts(s, &en, &to)) != ESP_OK) return err;

    if (type == VL53L0X_VCSEL_PERIOD_PRE_RANGE) {
        uint8_t phase_hi;
        switch (period_pclks) {
            case 12: phase_hi = 0x18; break;
            case 14: phase_hi = 0x30; break;
            case 16: phase_hi = 0x40; break;
            case 18: phase_hi = 0x50; break;
            default: return ESP_ERR_INVALID_ARG;
        }
        if ((err = write_reg(s, REG_PRE_RANGE_CONFIG_VALID_PHASE_HIGH, phase_hi)) != ESP_OK) return err;
        if ((err = write_reg(s, REG_PRE_RANGE_CONFIG_VALID_PHASE_LOW, 0x08)) != ESP_OK) return err;
        if ((err = write_reg(s, REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, vcsel_reg)) != ESP_OK) return err;

        uint32_t new_pre = timeout_us_to_mclks(to.pre_range_us, period_pclks);
        if ((err = write_reg16(s, REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI,
                               encode_timeout(new_pre))) != ESP_OK) return err;

        uint32_t new_msrc = timeout_us_to_mclks(to.msrc_dss_tcc_us, period_pclks);
        uint8_t msrc_reg = (new_msrc > 256) ? 255 : (uint8_t)(new_msrc - 1);
        if ((err = write_reg(s, REG_MSRC_CONFIG_TIMEOUT_MACROP, msrc_reg)) != ESP_OK) return err;
    } else if (type == VL53L0X_VCSEL_PERIOD_FINAL_RANGE) {
        uint8_t phase_hi, vcsel_w, phasecal_to, phasecal_lim;
        switch (period_pclks) {
            case 8:  phase_hi = 0x10; vcsel_w = 0x02; phasecal_to = 0x0C; phasecal_lim = 0x30; break;
            case 10: phase_hi = 0x28; vcsel_w = 0x03; phasecal_to = 0x09; phasecal_lim = 0x20; break;
            case 12: phase_hi = 0x38; vcsel_w = 0x03; phasecal_to = 0x08; phasecal_lim = 0x20; break;
            case 14: phase_hi = 0x48; vcsel_w = 0x03; phasecal_to = 0x07; phasecal_lim = 0x20; break;
            default: return ESP_ERR_INVALID_ARG;
        }
        if ((err = write_reg(s, REG_FINAL_RANGE_CONFIG_VALID_PHASE_HIGH, phase_hi)) != ESP_OK) return err;
        if ((err = write_reg(s, REG_FINAL_RANGE_CONFIG_VALID_PHASE_LOW, 0x08)) != ESP_OK) return err;
        if ((err = write_reg(s, REG_GLOBAL_CONFIG_VCSEL_WIDTH, vcsel_w)) != ESP_OK) return err;
        if ((err = write_reg(s, REG_ALGO_PHASECAL_CONFIG_TIMEOUT, phasecal_to)) != ESP_OK) return err;
        if ((err = write_reg(s, 0xFF, 0x01)) != ESP_OK) return err;
        if ((err = write_reg(s, REG_ALGO_PHASECAL_LIM, phasecal_lim)) != ESP_OK) return err;
        if ((err = write_reg(s, 0xFF, 0x00)) != ESP_OK) return err;
        if ((err = write_reg(s, REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, vcsel_reg)) != ESP_OK) return err;

        uint32_t new_final = timeout_us_to_mclks(to.final_range_us, period_pclks);
        if (en.pre_range) {
            new_final += to.pre_range_mclks;
        }
        if ((err = write_reg16(s, REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI,
                               encode_timeout(new_final))) != ESP_OK) return err;
    } else {
        return ESP_ERR_INVALID_ARG;
    }

    if ((err = vl53l0x_set_timing_budget_us(s, s->measurement_timing_budget_us)) != ESP_OK) return err;

    uint8_t seq_cfg = 0;
    if ((err = read_reg(s, REG_SYSTEM_SEQUENCE_CONFIG, &seq_cfg)) != ESP_OK) return err;
    if ((err = write_reg(s, REG_SYSTEM_SEQUENCE_CONFIG, 0x02)) != ESP_OK) return err;
    if ((err = perform_single_ref_calibration(s, 0x00)) != ESP_OK) return err;
    if ((err = write_reg(s, REG_SYSTEM_SEQUENCE_CONFIG, seq_cfg)) != ESP_OK) return err;

    return ESP_OK;
}

esp_err_t vl53l0x_configure_long_range(vl53l0x_t *s)
{
    if (!s->initialized) return ESP_ERR_INVALID_STATE;
    esp_err_t err;
    if ((err = vl53l0x_set_signal_rate_limit(s, 0.1f)) != ESP_OK) return err;
    if ((err = vl53l0x_set_vcsel_pulse_period(s, VL53L0X_VCSEL_PERIOD_PRE_RANGE, 18)) != ESP_OK) return err;
    if ((err = vl53l0x_set_vcsel_pulse_period(s, VL53L0X_VCSEL_PERIOD_FINAL_RANGE, 14)) != ESP_OK) return err;
    if ((err = vl53l0x_set_timing_budget_us(s, 60000)) != ESP_OK) return err;
    return ESP_OK;
}

esp_err_t vl53l0x_init(vl53l0x_t *s,
                       i2c_master_bus_handle_t bus,
                       uint8_t address,
                       uint32_t i2c_clk_hz)
{
    memset(s, 0, sizeof(*s));
    s->bus = bus;
    s->address = address;
    s->i2c_clk_hz = i2c_clk_hz;
    s->timeout_ms = 500;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = i2c_clk_hz,
    };

    esp_err_t err = i2c_master_bus_add_device(bus, &dev_cfg, &s->dev);
    if (err != ESP_OK) {
        return err;
    }

    // Check VL53L0X Model ID (expected 0xEE)
    uint8_t model_id = 0;
    err = read_reg(s, REG_IDENTIFICATION_MODEL_ID, &model_id);
    if (err != ESP_OK || model_id != 0xEE) {
        ESP_LOGW(TAG, "No VL53L0X at 0x%02X (err=%s, id=0x%02X)",
                 address, esp_err_to_name(err), model_id);
        vl53l0x_deinit(s);
        return (err != ESP_OK) ? err : ESP_ERR_NOT_FOUND;
    }

    // 2.8V I/O mode (standard for 3.3V breakout boards)
    uint8_t val = 0;
    if ((err = read_reg(s, REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, &val)) != ESP_OK) goto fail;
    if ((err = write_reg(s, REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, val | 0x01)) != ESP_OK) goto fail;

    // Set I2C standard mode and read stop_variable
    if ((err = write_reg(s, 0x88, 0x00)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0x80, 0x01)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0xFF, 0x01)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0x00, 0x00)) != ESP_OK) goto fail;
    if ((err = read_reg(s, 0x91, &s->stop_variable)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0x00, 0x01)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0xFF, 0x00)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0x80, 0x00)) != ESP_OK) goto fail;

    // Disable SIGNAL_RATE_MSRC and SIGNAL_RATE_PRE_RANGE limit checks
    if ((err = read_reg(s, REG_MSRC_CONFIG_CONTROL, &val)) != ESP_OK) goto fail;
    if ((err = write_reg(s, REG_MSRC_CONFIG_CONTROL, val | 0x12)) != ESP_OK) goto fail;

    // Set final range signal rate limit to 0.25 MCPS
    if ((err = vl53l0x_set_signal_rate_limit(s, 0.25f)) != ESP_OK) goto fail;
    if ((err = write_reg(s, REG_SYSTEM_SEQUENCE_CONFIG, 0xFF)) != ESP_OK) goto fail;

    // SPAD configuration
    uint8_t spad_count = 0;
    bool spad_is_aperture = false;
    if ((err = get_spad_info(s, &spad_count, &spad_is_aperture)) != ESP_OK) goto fail;

    uint8_t ref_spad_map[6] = {0};
    if ((err = read_multi(s, REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6)) != ESP_OK) goto fail;

    if ((err = write_reg(s, 0xFF, 0x01)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0x4F, 0x00)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0x4E, 0x2C)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0xFF, 0x00)) != ESP_OK) goto fail;
    if ((err = write_reg(s, 0xB6, 0xB4)) != ESP_OK) goto fail;

    uint8_t first_spad = spad_is_aperture ? 12 : 0;
    uint8_t spads_enabled = 0;
    for (uint8_t i = 0; i < 48; i++) {
        if (i < first_spad || spads_enabled == spad_count) {
            ref_spad_map[i / 8] &= (uint8_t)~(1U << (i % 8));
        } else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x01) {
            spads_enabled++;
        }
    }
    if ((err = write_multi(s, REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6)) != ESP_OK) goto fail;

    // Load ST default tuning settings
    if ((err = load_default_tuning_settings(s)) != ESP_OK) goto fail;

    // Configure interrupt: new sample ready, active low
    if ((err = write_reg(s, REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04)) != ESP_OK) goto fail;
    if ((err = read_reg(s, REG_GPIO_HV_MUX_ACTIVE_HIGH, &val)) != ESP_OK) goto fail;
    if ((err = write_reg(s, REG_GPIO_HV_MUX_ACTIVE_HIGH, val & (uint8_t)~0x10)) != ESP_OK) goto fail;
    if ((err = write_reg(s, REG_SYSTEM_INTERRUPT_CLEAR, 0x01)) != ESP_OK) goto fail;

    // Read default timing budget, disable MSRC/TCC, and re-apply timing budget
    if ((err = get_timing_budget_us(s, &s->measurement_timing_budget_us)) != ESP_OK) goto fail;
    if ((err = write_reg(s, REG_SYSTEM_SEQUENCE_CONFIG, 0xE8)) != ESP_OK) goto fail;
    if ((err = vl53l0x_set_timing_budget_us(s, s->measurement_timing_budget_us)) != ESP_OK) goto fail;

    // Perform VHV and phase reference calibrations
    if ((err = write_reg(s, REG_SYSTEM_SEQUENCE_CONFIG, 0x01)) != ESP_OK) goto fail;
    if ((err = perform_single_ref_calibration(s, 0x40)) != ESP_OK) goto fail;

    if ((err = write_reg(s, REG_SYSTEM_SEQUENCE_CONFIG, 0x02)) != ESP_OK) goto fail;
    if ((err = perform_single_ref_calibration(s, 0x00)) != ESP_OK) goto fail;

    // Restore normal ranging sequence
    if ((err = write_reg(s, REG_SYSTEM_SEQUENCE_CONFIG, 0xE8)) != ESP_OK) goto fail;

    s->initialized = true;
    return ESP_OK;

fail:
    ESP_LOGE(TAG, "VL53L0X init failed at 0x%02X: %s", address, esp_err_to_name(err));
    vl53l0x_deinit(s);
    return err;
}

esp_err_t vl53l0x_set_address(vl53l0x_t *s, uint8_t new_addr)
{
    if (!s->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = write_reg(s, REG_I2C_SLAVE_DEVICE_ADDRESS, new_addr & 0x7F);
    if (err != ESP_OK) {
        return err;
    }

    i2c_master_bus_rm_device(s->dev);
    s->dev = NULL;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = new_addr,
        .scl_speed_hz = s->i2c_clk_hz,
    };

    err = i2c_master_bus_add_device(s->bus, &dev_cfg, &s->dev);
    if (err != ESP_OK) {
        s->initialized = false;
        return err;
    }

    s->address = new_addr;
    return ESP_OK;
}

esp_err_t vl53l0x_read_single(vl53l0x_t *s, vl53l0x_measurement_t *out)
{
    if (!s->initialized || out == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err;
    if ((err = write_reg(s, 0x80, 0x01)) != ESP_OK) return err;
    if ((err = write_reg(s, 0xFF, 0x01)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x00, 0x00)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x91, s->stop_variable)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x00, 0x01)) != ESP_OK) return err;
    if ((err = write_reg(s, 0xFF, 0x00)) != ESP_OK) return err;
    if ((err = write_reg(s, 0x80, 0x00)) != ESP_OK) return err;

    if ((err = write_reg(s, REG_SYSRANGE_START, 0x01)) != ESP_OK) return err;

    // Wait for start bit to clear
    uint8_t val = 0;
    int64_t start = now_ms();
    do {
        if ((err = read_reg(s, REG_SYSRANGE_START, &val)) != ESP_OK) return err;
        if (now_ms() - start > (int64_t)s->timeout_ms) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    } while (val & 0x01);

    // Wait for measurement ready
    start = now_ms();
    do {
        if ((err = read_reg(s, REG_RESULT_INTERRUPT_STATUS, &val)) != ESP_OK) return err;
        if (now_ms() - start > (int64_t)s->timeout_ms) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    } while ((val & 0x07) == 0);

    // Read 12 bytes starting at RESULT_RANGE_STATUS (0x14):
    // byte 0      = range status
    // bytes 6..7  = signal rate (9.7 MCPS)
    // bytes 8..9  = ambient rate (9.7 MCPS)
    // bytes 10..11 = distance in mm
    uint8_t buf[12] = {0};
    if ((err = read_multi(s, REG_RESULT_RANGE_STATUS, buf, sizeof(buf))) != ESP_OK) return err;

    write_reg(s, REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    uint16_t sig_raw = (uint16_t)(((uint16_t)buf[6] << 8) | buf[7]);
    uint16_t amb_raw = (uint16_t)(((uint16_t)buf[8] << 8) | buf[9]);

    out->range_status = (buf[0] & 0x78) >> 3;
    out->signal_mcps  = sig_raw / 128.0f;
    out->ambient_mcps = amb_raw / 128.0f;
    out->distance_mm  = (uint16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    out->valid        = (out->range_status == 11) && (out->distance_mm < 8190);

    return ESP_OK;
}

void vl53l0x_deinit(vl53l0x_t *s)
{
    if (s->dev != NULL) {
        i2c_master_bus_rm_device(s->dev);
        s->dev = NULL;
    }
    s->initialized = false;
}
