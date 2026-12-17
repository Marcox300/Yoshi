#pragma once
#include <cstdint>

namespace scaler {

constexpr uint16_t TOF_INVALID = 0xFFFF;   // lectura ToF no valida / fuera de rango

struct ImuSample {          // unidades: g y grados/s
    float ax = 0, ay = 0, az = 1;
    float gx = 0, gy = 0, gz = 0;
    float tempC = 0;
};

struct Pose2D {             // metros y radianes
    float x = 0, y = 0, yaw = 0;
};

enum class JumpState : int8_t { UNKNOWN = 0, LOADING, SLACKING, READY, FIRING, AIRBORNE, FAULT };

enum class MissionState : int8_t {
    INIT = 0, IDLE, APPROACH, AVOID, ALIGN, PARK, ARM, FIRE, FLIGHT, LAND_CHECK, REWIND, DONE, ERROR,
    SCAN, SIDESTEP      // 13 y 14, al final para no mover los numeros que ya usa scaler_ws
};

}  // namespace scaler
