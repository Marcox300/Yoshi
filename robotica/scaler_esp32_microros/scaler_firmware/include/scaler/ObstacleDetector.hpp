#pragma once
#include <cstdint>

namespace scaler {

struct ObstacleInfo {
    float distLeft = 0, distRight = 0;   // mm (filtrado; sin lectura = TOF_MAX_MM)
    float minDist = 0;
    float gapMm = 0;                     // distancia media del frente del chasis a la superficie
    float angle = 0;                     // rad; + = izquierda mas lejos que la derecha
    bool blockedLeft = false, blockedRight = false, blocked = false;
    bool looksLikeRiser = false;         // ambos ven una superficie plana cercana
};

class ObstacleDetector {
public:
    ObstacleInfo evaluate(uint16_t left, uint16_t right);

private:
    float fl_ = 0, fr_ = 0;
    bool init_ = false;
};

}  // namespace scaler
