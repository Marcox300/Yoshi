#pragma once
#include <cstdint>

namespace yoshi {

struct ObstacleInfo {
    float distLeft = 0, distRight = 0;   // mm (filtrado; sin lectura = TOF_MAX_MM)
    float minDist = 0;
    float gapMm = 0;                     // distancia media del frente del chasis a la superficie
    float angle = 0;                     // rad; + = izquierda mas lejos que la derecha
    bool blockedLeft = false, blockedRight = false, blocked = false;
    bool looksLikeRiser = false;         // ambos ven una superficie plana cercana
    bool leftOk = true;                  // false: discrepaba (ve mas cerca); distLeft = distRight
    float leftRaw = 0;                   // izquierdo filtrado aunque se ignore (para el log)
};

class ObstacleDetector {
public:
    // seq cambia con cada par de lecturas nuevo (los ToF van a ~8 Hz, el control a 20 Hz).
    ObstacleInfo evaluate(uint16_t left, uint16_t right, uint32_t seq);

private:
    struct Channel {                     // un sensor: ultimas 3 lecturas, lectura valida retenida
        float hist[3] = {0, 0, 0};
        int n = 0, invalidRun = 0;
        float lastValid = 0;
        bool haveValid = false;
        float push(uint16_t raw, const float* table);
    };
    Channel cl_, cr_;
    float ml_ = 0, mr_ = 0;              // medianas
    float fl_ = 0, fr_ = 0;
    uint32_t seq_ = 0;
    bool init_ = false;
};

}  // namespace yoshi
