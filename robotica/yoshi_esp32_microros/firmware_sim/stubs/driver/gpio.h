#pragma once
#include <cstdint>
#include "esp_err.h"
typedef enum { GPIO_NUM_NC = -1,
 GPIO_NUM_0,GPIO_NUM_1,GPIO_NUM_2,GPIO_NUM_3,GPIO_NUM_4,GPIO_NUM_5,GPIO_NUM_6,GPIO_NUM_7,GPIO_NUM_8,GPIO_NUM_9,
 GPIO_NUM_10,GPIO_NUM_11,GPIO_NUM_12,GPIO_NUM_13,GPIO_NUM_14,GPIO_NUM_15,GPIO_NUM_16,GPIO_NUM_17,GPIO_NUM_18,GPIO_NUM_19,
 GPIO_NUM_20,GPIO_NUM_21,GPIO_NUM_22,GPIO_NUM_23,GPIO_NUM_24,GPIO_NUM_25,GPIO_NUM_26,GPIO_NUM_27,GPIO_NUM_28,GPIO_NUM_29,
 GPIO_NUM_30,GPIO_NUM_31,GPIO_NUM_32,GPIO_NUM_33,GPIO_NUM_34,GPIO_NUM_35,GPIO_NUM_36,GPIO_NUM_37,GPIO_NUM_38,GPIO_NUM_39 } gpio_num_t;
typedef enum { GPIO_MODE_INPUT, GPIO_MODE_OUTPUT } gpio_mode_t;
typedef enum { GPIO_PULLUP_DISABLE, GPIO_PULLUP_ENABLE } gpio_pullup_t;
typedef enum { GPIO_PULLDOWN_DISABLE, GPIO_PULLDOWN_ENABLE } gpio_pulldown_t;
typedef enum { GPIO_INTR_DISABLE } gpio_int_type_t;
typedef struct { uint64_t pin_bit_mask; gpio_mode_t mode; gpio_pullup_t pull_up_en; gpio_pulldown_t pull_down_en; gpio_int_type_t intr_type; } gpio_config_t;
extern int g_gpioLevel[40];
inline esp_err_t gpio_config(const gpio_config_t*) { return ESP_OK; }
inline int gpio_get_level(gpio_num_t p) { return g_gpioLevel[p]; }
inline esp_err_t gpio_set_level(gpio_num_t p, uint32_t l) { if (p >= 0 && p < 34) g_gpioLevel[p] = l; return ESP_OK; }
