#pragma once
#include <cstdint>
typedef void* SemaphoreHandle_t; typedef uint32_t TickType_t; typedef unsigned UBaseType_t;
#define portMAX_DELAY 0xFFFFFFFF
#define pdMS_TO_TICKS(x) (x)
