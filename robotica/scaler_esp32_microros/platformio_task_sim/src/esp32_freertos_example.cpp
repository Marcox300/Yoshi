#include <stdio.h>
#include <stdint.h>
#include <initializer_list>

#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

namespace {

constexpr BaseType_t CORE_ROBOT = 1;
constexpr BaseType_t CORE_UROS = 0;
constexpr UBaseType_t PRIO_CONTROL = 8;
constexpr UBaseType_t PRIO_TOF = 7;
constexpr UBaseType_t PRIO_IMU = 6;
constexpr UBaseType_t PRIO_UROS = 5;

constexpr TickType_t CONTROL_PERIOD = pdMS_TO_TICKS(10);
constexpr TickType_t IMU_PERIOD = pdMS_TO_TICKS(10);
constexpr TickType_t UROS_PERIOD = pdMS_TO_TICKS(20);
constexpr TickType_t TOF_CONVERSION_WAIT = pdMS_TO_TICKS(31);
constexpr TickType_t TOF_GAP = pdMS_TO_TICKS(5);

SemaphoreHandle_t logMutex;

void trace(const char* task, const char* event, uint32_t cycle = 0)
{
    xSemaphoreTake(logMutex, portMAX_DELAY);
    const int64_t us = esp_timer_get_time();
    printf("%8.3f ms | core %d | %-7s | ciclo %lu | %s\n",
           static_cast<double>(us) / 1000.0,
           static_cast<int>(xPortGetCoreID()), task,
           static_cast<unsigned long>(cycle), event);
    xSemaphoreGive(logMutex);
}

// Trabajo activo de CPU (no una espera): ocupa el core durante el tiempo indicado.
void simulatedCpuWork(uint32_t durationMs)
{
    const int64_t until = esp_timer_get_time() + static_cast<int64_t>(durationMs) * 1000;
    while (esp_timer_get_time() < until) {
        // Bucle intencional para representar cómputo y permitir la preempción por prioridad.
        asm volatile("" ::: "memory");
    }
}

void controlTask(void*)
{
    uint32_t cycle = 0;
    vTaskDelay(pdMS_TO_TICKS(100)); // deja arrancar las demás tareas
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        ++cycle;
        trace("control", "INICIO (2 ms CPU)", cycle);
        simulatedCpuWork(2);
        trace("control", "FIN", cycle);
        vTaskDelayUntil(&lastWake, CONTROL_PERIOD);
    }
}

void imuTask(void*)
{
    uint32_t cycle = 0;
    vTaskDelay(pdMS_TO_TICKS(100));
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        ++cycle;
        trace("imu", "INICIO (2 ms CPU)", cycle);
        simulatedCpuWork(2);
        trace("imu", "FIN", cycle);
        vTaskDelayUntil(&lastWake, IMU_PERIOD);
    }
}

void tofTask(void*)
{
    uint32_t pair = 0;
    vTaskDelay(pdMS_TO_TICKS(100));
    for (;;) {
        ++pair;
        trace("tof", "INICIO par de medidas", pair);
        for (const char* sensor : {"izq", "der"}) {
            trace("tof", sensor, pair);
            simulatedCpuWork(2);
            vTaskDelay(TOF_CONVERSION_WAIT); // espera simulada; libera el core
            trace("tof", "medida lista", pair);
        }
        trace("tof", "par actualizado; espera 5 ms", pair);
        vTaskDelay(TOF_GAP);
    }
}

void urosTask(void*)
{
    uint32_t cycle = 0;
    vTaskDelay(pdMS_TO_TICKS(100));
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        ++cycle;
        trace("uros", "publica (2 ms CPU)", cycle);
        simulatedCpuWork(2);
        vTaskDelayUntil(&lastWake, UROS_PERIOD);
    }
}

} // namespace

extern "C" void app_main(void)
{
    printf("\nSimulacion de tareas FreeRTOS: control 8, ToF 7, IMU 6, uROS 5\n");
    printf("Control/ToF/IMU en core 1; tarea uROS simulada en core 0.\n");
    printf("2 ms de CPU por activacion; ToF espera 31 ms por sensor + 5 ms entre pares.\n\n");

    logMutex = xSemaphoreCreateMutex();
    configASSERT(logMutex != nullptr);

    configASSERT(xTaskCreatePinnedToCore(controlTask, "control", 3072, nullptr,
                                         PRIO_CONTROL, nullptr, CORE_ROBOT) == pdPASS);
    configASSERT(xTaskCreatePinnedToCore(tofTask, "tof", 3072, nullptr,
                                         PRIO_TOF, nullptr, CORE_ROBOT) == pdPASS);
    configASSERT(xTaskCreatePinnedToCore(imuTask, "imu", 3072, nullptr,
                                         PRIO_IMU, nullptr, CORE_ROBOT) == pdPASS);
    configASSERT(xTaskCreatePinnedToCore(urosTask, "uros", 3072, nullptr,
                                         PRIO_UROS, nullptr, CORE_UROS) == pdPASS);
}
