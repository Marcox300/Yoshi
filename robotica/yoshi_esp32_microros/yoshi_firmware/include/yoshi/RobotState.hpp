#pragma once
#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "yoshi/Types.hpp"

namespace yoshi {

struct RobotData {
    bool imuOk = false, tofLOk = false, tofROk = false;
    ImuSample imu;                 uint64_t imuStampUs = 0;
    uint16_t tofL = TOF_INVALID, tofR = TOF_INVALID;
    uint32_t tofSeq = 0;                      // +1 por cada par de lecturas nuevo
    float roll = 0, pitch = 0, yaw = 0;       // rad
    bool freeFall = false, impact = false;
    float crankL = 0, crankR = 0;             // rad
    uint8_t crankLSlot = 0, crankRSlot = 0;   // ITR9608: posicion modular 0..19
    float servoDeg = 0, carriageM = 0;
    bool latchSwitch = false;
    JumpState jump = JumpState::UNKNOWN;
    MissionState mission = MissionState::INIT;
    Pose2D odom;  float speed = 0;
};

// Datos compartidos entre tareas, protegidos con mutex. RosBridge solo lee (get).
class RobotState {
public:
    RobotState() : mtx_(xSemaphoreCreateMutex()) {}
    RobotData get() const
    {
        xSemaphoreTake(mtx_, portMAX_DELAY);
        RobotData c = d_;
        xSemaphoreGive(mtx_);
        return c;
    }
    template <typename F>
    void modify(F&& f)
    {
        xSemaphoreTake(mtx_, portMAX_DELAY);
        f(d_);
        xSemaphoreGive(mtx_);
    }

private:
    mutable SemaphoreHandle_t mtx_;
    RobotData d_;
};

}  // namespace yoshi
