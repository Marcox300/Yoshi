#include "scaler/Encoder.hpp"
#include "esp_err.h"

namespace scaler {

static constexpr int PCNT_LIMIT = 10000;

Encoder::Encoder(gpio_num_t a, gpio_num_t b, float ticksPerRev, bool invert)
    : a_(a), b_(b), ticksPerRev_(ticksPerRev), quad_(b != GPIO_NUM_NC), invert_(invert) {}

void Encoder::begin()
{
    pcnt_unit_config_t uc = {};
    uc.high_limit = PCNT_LIMIT;
    uc.low_limit = -PCNT_LIMIT;
    uc.flags.accum_count = true;              // get_count() acumula mas alla de los limites
    ESP_ERROR_CHECK(pcnt_new_unit(&uc, &unit_));

    pcnt_glitch_filter_config_t f = {};
    f.max_glitch_ns = 1000;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit_, &f));

    if (quad_) {                              // cuadratura x4 (igual que la prueba del JGA25)
        pcnt_chan_config_t ca = {};
        ca.edge_gpio_num = a_;
        ca.level_gpio_num = b_;
        pcnt_channel_handle_t cha = nullptr;
        ESP_ERROR_CHECK(pcnt_new_channel(unit_, &ca, &cha));
        pcnt_chan_config_t cb = {};
        cb.edge_gpio_num = b_;
        cb.level_gpio_num = a_;
        pcnt_channel_handle_t chb = nullptr;
        ESP_ERROR_CHECK(pcnt_new_channel(unit_, &cb, &chb));
        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(cha, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
        ESP_ERROR_CHECK(pcnt_channel_set_level_action(cha, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
        ESP_ERROR_CHECK(pcnt_channel_set_level_action(chb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    } else {                                  // un canal: solo flancos de subida
        pcnt_chan_config_t ca = {};
        ca.edge_gpio_num = a_;
        ca.level_gpio_num = -1;
        pcnt_channel_handle_t cha = nullptr;
        ESP_ERROR_CHECK(pcnt_new_channel(unit_, &ca, &cha));
        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(cha, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD));
    }

    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit_, PCNT_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit_, -PCNT_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_enable(unit_));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit_));
    ESP_ERROR_CHECK(pcnt_unit_start(unit_));
    last_ = 0;
}

void Encoder::update()
{
    int c = 0;
    if (pcnt_unit_get_count(unit_, &c) != ESP_OK) return;
    int d = c - last_;
    last_ = c;
    if (quad_) {
        ticks_ += invert_ ? -d : d;
    } else {
        const int pulses = d < 0 ? -d : d;
        const int sign = invert_ ? -dir_ : dir_;
        ticks_ += pulses * sign; // un canal: signo según la última orden del motor
    }
}

int32_t Encoder::slot() const
{
    const int32_t n = static_cast<int32_t>(ticksPerRev_ + 0.5f);
    if (n <= 0) return 0;
    int32_t p = ticks_ % n;
    if (p < 0) p += n;
    return p;
}

void Encoder::reset()
{
    pcnt_unit_clear_count(unit_);
    last_ = 0;
    ticks_ = 0;
}

}  // namespace scaler
