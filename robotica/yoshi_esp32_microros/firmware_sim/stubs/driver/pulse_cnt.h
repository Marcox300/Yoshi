#pragma once
#include "esp_err.h"
struct SimPcnt { int gpio = -1; int count = 0; int risingInc = 0; };
typedef SimPcnt* pcnt_unit_handle_t; typedef SimPcnt* pcnt_channel_handle_t;
typedef struct { int low_limit, high_limit; struct { unsigned accum_count : 1; } flags; } pcnt_unit_config_t;
typedef struct { unsigned max_glitch_ns; } pcnt_glitch_filter_config_t;
typedef struct { int edge_gpio_num, level_gpio_num; } pcnt_chan_config_t;
typedef enum { PCNT_CHANNEL_EDGE_ACTION_HOLD, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE } pcnt_channel_edge_action_t;
typedef enum { PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE } pcnt_channel_level_action_t;
SimPcnt* simPcntNew();
inline esp_err_t pcnt_new_unit(const pcnt_unit_config_t*, pcnt_unit_handle_t* u) { *u = simPcntNew(); return ESP_OK; }
inline esp_err_t pcnt_unit_set_glitch_filter(pcnt_unit_handle_t, const pcnt_glitch_filter_config_t*) { return ESP_OK; }
inline esp_err_t pcnt_new_channel(pcnt_unit_handle_t u, const pcnt_chan_config_t* c, pcnt_channel_handle_t* ch) { u->gpio = c->edge_gpio_num; *ch = u; return ESP_OK; }
inline esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t c, pcnt_channel_edge_action_t pos, pcnt_channel_edge_action_t) { c->risingInc = pos == PCNT_CHANNEL_EDGE_ACTION_INCREASE; return ESP_OK; }
inline esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t, pcnt_channel_level_action_t, pcnt_channel_level_action_t) { return ESP_OK; }
inline esp_err_t pcnt_unit_add_watch_point(pcnt_unit_handle_t, int) { return ESP_OK; }
inline esp_err_t pcnt_unit_enable(pcnt_unit_handle_t) { return ESP_OK; }
inline esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t u) { u->count = 0; return ESP_OK; }
inline esp_err_t pcnt_unit_start(pcnt_unit_handle_t) { return ESP_OK; }
inline esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t u, int* c) { *c = u->count; return ESP_OK; }
