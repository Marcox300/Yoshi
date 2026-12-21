#include "yoshi/ObstacleDetector.hpp"
#include <algorithm>
#include <cmath>
#include "yoshi/Types.hpp"
#include "yoshi/config.hpp"

namespace yoshi {

// Calibra una lectura nueva, rellena huecos cortos con la ultima valida y devuelve la mediana de 3.
float ObstacleDetector::Channel::push(uint16_t raw, const float* table)
{
    float mm;
    if (raw != TOF_INVALID) {
        mm = std::clamp(cfg::interpTable(raw, table, cfg::TOF_REAL, cfg::TOF_CAL_N), 0.0f, cfg::TOF_MAX_MM);
        lastValid = mm;
        haveValid = true;
        invalidRun = 0;
    } else {
        mm = (haveValid && ++invalidRun <= cfg::TOF_HOLD_READINGS) ? lastValid : cfg::TOF_MAX_MM;
    }
    if (n == 0) hist[0] = hist[1] = hist[2] = mm;
    hist[n % 3] = mm;
    n++;
    float a = hist[0], b = hist[1], c = hist[2];
    return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

ObstacleInfo ObstacleDetector::evaluate(uint16_t l, uint16_t r, uint32_t seq, bool moving)
{
    if (!init_ || seq != seq_) {                       // solo las lecturas nuevas entran en la mediana
        ml_ = cl_.push(l, cfg::TOF_L_RAW);
        mr_ = cr_.push(r, cfg::TOF_R_RAW);
        seq_ = seq;
    }
    if (!init_) { fl_ = ml_; fr_ = mr_; init_ = true; }
    fl_ += cfg::TOF_FILTER * (ml_ - fl_);
    fr_ += cfg::TOF_FILTER * (mr_ - fr_);

    movingHold_ = moving ? 6 : std::max(movingHold_ - 1, 0);   // 0.3 s a 20 Hz para que el chasis se asiente
    float thr = movingHold_ > 0 ? cfg::TOF_DISAGREE_MOVING_MM : cfg::TOF_DISAGREE_MM;
    float good = cfg::TOF_TRUST_LEFT ? fl_ : fr_, doubtful = cfg::TOF_TRUST_LEFT ? fr_ : fl_;

    ObstacleInfo o;
    o.rawLeft = fl_;
    o.rawRight = fr_;
    o.bothOk = !(thr > 0 && good - doubtful > thr);        // el dudoso ve mucho mas cerca: suelo
    float L = fl_, R = fr_;
    if (!o.bothOk) (cfg::TOF_TRUST_LEFT ? R : L) = good;
    o.distLeft = L;
    o.distRight = R;
    o.minDist = std::min(L, R);
    o.gapMm = 0.5f * (L + R) - cfg::TOF_FRONT_OFFSET_MM;
    o.angle = std::atan2(L - R, cfg::TOF_SEPARATION_MM);
    o.blockedLeft = L < cfg::OBSTACLE_MM;
    o.blockedRight = R < cfg::OBSTACLE_MM;
    o.blocked = o.blockedLeft || o.blockedRight;
    // ambos ven algo cercano y parecido -> superficie plana ancha (un muro tambien lo parece)
    o.looksLikeRiser = L < cfg::RISER_DETECT_MM && R < cfg::RISER_DETECT_MM && std::fabs(L - R) < cfg::RISER_DIFF_MM;
    return o;
}

}  // namespace yoshi
