#pragma once
#include <cstdio>
#include "esp_err.h"
extern double g_simT; extern bool g_quietLog;
#define ESP_LOG_(L, tag, fmt, ...) do { if (!g_quietLog) std::printf("%8.2f %s %s: " fmt "\n", g_simT, L, tag, ##__VA_ARGS__); } while (0)
#define ESP_LOGI(tag, fmt, ...) ESP_LOG_("I", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) ESP_LOG_("W", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGE(tag, fmt, ...) ESP_LOG_("E", tag, fmt, ##__VA_ARGS__)
