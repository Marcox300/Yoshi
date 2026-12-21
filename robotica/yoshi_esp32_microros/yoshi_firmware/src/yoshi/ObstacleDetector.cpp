#include "yoshi/ObstacleDetector.hpp"
#include <algorithm>
#include <cmath>
#include "yoshi/Types.hpp"
#include "yoshi/config.hpp"

namespace yoshi {

ObstacleInfo ObstacleDetector::evaluate(uint16_t l, uint16_t r)
{
    auto cal = [](uint16_t raw, const float* table) {
        if (raw == TOF_INVALID) return cfg::TOF_MAX_MM;
        float mm = cfg::interpTable(raw, table, cfg::TOF_REAL, cfg::TOF_CAL_N);
        return std::clamp(mm, 0.0f, cfg::TOF_MAX_MM);
    };
    float rl = cal(l, cfg::TOF_L_RAW);
    float rr = cal(r, cfg::TOF_R_RAW);
    if (!init_) { fl_ = rl; fr_ = rr; init_ = true; }
    fl_ += cfg::TOF_FILTER * (rl - fl_);
    fr_ += cfg::TOF_FILTER * (rr - fr_);

    ObstacleInfo o;
    o.distLeft = fl_;
    o.distRight = fr_;
    o.minDist = std::min(fl_, fr_);
    o.gapMm = 0.5f * (fl_ + fr_) - cfg::TOF_FRONT_OFFSET_MM;
    o.angle = std::atan2(fl_ - fr_, cfg::TOF_SEPARATION_MM);
    o.blockedLeft = fl_ < cfg::OBSTACLE_MM;
    o.blockedRight = fr_ < cfg::OBSTACLE_MM;
    o.blocked = o.blockedLeft || o.blockedRight;
    // ambos ven algo cercano y parecido -> superficie plana ancha (un muro tambien lo parece)
    o.looksLikeRiser = fl_ < cfg::RISER_DETECT_MM && fr_ < cfg::RISER_DETECT_MM &&
                       std::fabs(fl_ - fr_) < cfg::RISER_DIFF_MM;
    return o;
}

}  // namespace yoshi
