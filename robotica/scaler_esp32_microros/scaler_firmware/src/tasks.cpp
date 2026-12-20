#include <algorithm>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "scaler/Robot.hpp"

namespace scaler {

static const char* TAG = "tasks";

// Control y sensores en el core 1; micro-ROS en el core 0, junto al trabajo de red/WiFi.
// Prioridades en el core 1: control > tof > imu. micro-ROS usa CONFIG_MICRO_ROS_APP_TASK_PRIO.
static constexpr int CORE_ROBOT = 1;
static constexpr int CORE_UROS = 0;
static constexpr UBaseType_t PRIO_CONTROL = 8, PRIO_TOF = 7, PRIO_IMU = 6;

// IMU a 100 Hz -> RobotState
static void imuTask(void* arg)
{
    Robot& r = *static_cast<Robot*>(arg);
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        ImuSample s;
        if (r.state.get().imuOk && r.imu.read(s) == ESP_OK) {
            uint64_t us = esp_timer_get_time();
            r.state.modify([&](RobotData& d) { d.imu = s; d.imuStampUs = us; });
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    }
}

// ToF: lecturas bloqueantes (~33 ms cada una), por eso van en su propia tarea
static void tofTask(void* arg)
{
    Robot& r = *static_cast<Robot*>(arg);
    for (;;) {
        uint16_t l = r.tofL.readMm();
        uint16_t rr = r.tofR.readMm();
        r.state.modify([&](RobotData& d) { d.tofL = l; d.tofR = rr; });
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// Control a 100 Hz: actitud, patas, lanzador, odometria; la mision a 20 Hz (cada 5 ticks)
static void controlTask(void* arg)
{
    Robot& r = *static_cast<Robot*>(arg);
    TickType_t last = xTaskGetTickCount();
    uint64_t lastImuUs = 0;
    uint32_t n = 0;
    bool prevBtn = false;
    const float dt = 0.01f;
    for (;;) {
        RobotData d = r.state.get();
        if (d.imuStampUs != lastImuUs) {
            float idt = lastImuUs ? std::clamp((d.imuStampUs - lastImuUs) * 1e-6f, 0.001f, 0.05f) : dt;
            lastImuUs = d.imuStampUs;
            r.att.update(d.imu, idt);
        }
        r.startBtn.update(static_cast<uint32_t>(esp_timer_get_time() / 1000));
        bool btn = r.startBtn.pressed();
        if (btn && !prevBtn && r.autoMission) r.mission.buttonPressed();   // flanco de pulsacion
        prevBtn = btn;
        r.drive.update(dt);
        r.jump.update(dt);
        r.odom.update(r.drive.crankL(), r.drive.crankR(), r.att.yaw(), dt);
        if (++n % 5 == 0 && r.autoMission) r.mission.update(0.05f);

        MissionState ms = r.mission.state();
        r.led.setMode(ms == MissionState::ERROR ? Led::Mode::FAST
                      : ms == MissionState::DONE ? Led::Mode::ON : Led::Mode::SLOW);
        r.led.update(static_cast<uint32_t>(esp_timer_get_time() / 1000));

        r.state.modify([&](RobotData& s) {
            s.roll = r.att.roll(); s.pitch = r.att.pitch(); s.yaw = r.att.yaw();
            s.freeFall = r.att.freeFall(); s.impact = r.att.impact();
            s.crankL = r.drive.crankL(); s.crankR = r.drive.crankR();
            s.crankLSlot = static_cast<uint8_t>(r.encL.slot());
            s.crankRSlot = static_cast<uint8_t>(r.encR.slot());
            s.servoDeg = r.jump.servoDeg(); s.carriageM = r.jump.carriageStrokeM();
            s.latchSwitch = r.jump.switchPressed();
            s.jump = r.jump.state();
            s.odom = r.odom.pose(); s.speed = r.odom.speed();
        });
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    }
}

static void rosTask(void* arg)
{
    static_cast<Robot*>(arg)->ros.run();
}

void startTasks(Robot& r)
{
    xTaskCreatePinnedToCore(imuTask, "imu", 3072, &r, PRIO_IMU, nullptr, CORE_ROBOT);
    xTaskCreatePinnedToCore(tofTask, "tof", 4096, &r, PRIO_TOF, nullptr, CORE_ROBOT);
    xTaskCreatePinnedToCore(controlTask, "control", 6144, &r, PRIO_CONTROL, nullptr, CORE_ROBOT);
    xTaskCreatePinnedToCore(rosTask, "uros", CONFIG_MICRO_ROS_APP_STACK, &r, CONFIG_MICRO_ROS_APP_TASK_PRIO, nullptr, CORE_UROS);
    ESP_LOGI(TAG, "tareas lanzadas");
}

}  // namespace scaler
