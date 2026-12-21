#pragma once
#include <cstdio>
#include <cstdlib>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERROR_CHECK(x) do { esp_err_t e_ = (x); if (e_ != ESP_OK) { std::printf("ESP_ERROR_CHECK %s\n", #x); std::abort(); } } while (0)
inline const char* esp_err_to_name(esp_err_t) { return "err"; }
