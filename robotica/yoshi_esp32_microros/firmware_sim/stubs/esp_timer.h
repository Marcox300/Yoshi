#pragma once
#include <cstdint>
extern double g_simT;
inline int64_t esp_timer_get_time() { return (int64_t)(g_simT * 1e6 + 0.5); }
