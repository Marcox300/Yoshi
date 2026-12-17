#pragma once
// Analytical planar 6-bar hexapod linkage kinematics & neo-Hookean latex band physics,
// ported from Javi/sim/hexapod.py, Javi/sim/build_model.py and scaler_firmware/config.hpp.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace scaler_twin
{

enum class JumpState : int8_t {
  UNKNOWN = 0, LOADING = 1, SLACKING = 2, READY = 3, FIRING = 4, AIRBORNE = 5, FAULT = 6
};

enum class MissionState : int8_t {
  INIT = 0, IDLE = 1, APPROACH = 2, AVOID = 3, ALIGN = 4, PARK = 5,
  ARM = 6, FIRE = 7, FLIGHT = 8, LAND_CHECK = 9, REWIND = 10, DONE = 11, ERROR = 12,
  SCAN = 13, SIDESTEP = 14   // solo simulacion (no existen en el firmware)
};

inline const char * mission_state_name(int8_t s)
{
  static const char * NAMES[] = {
    "INIT", "IDLE", "APPROACH", "AVOID", "ALIGN", "PARK",
    "ARM", "FIRE", "FLIGHT", "LAND_CHECK", "REWIND", "DONE", "ERROR",
    "SCAN", "SIDESTEP"
  };
  return (s >= 0 && s <= 14) ? NAMES[s] : "INVALID";
}

inline const char * jump_state_name(int8_t s)
{
  static const char * NAMES[] = {
    "UNKNOWN", "LOADING", "SLACKING", "READY", "FIRING", "AIRBORNE", "FAULT"
  };
  return (s >= 0 && s <= 6) ? NAMES[s] : "INVALID";
}

struct Vec2
{
  double x{0.0};
  double y{0.0};
  Vec2 operator+(const Vec2 & o) const {return {x + o.x, y + o.y};}
  Vec2 operator-(const Vec2 & o) const {return {x - o.x, y - o.y};}
  Vec2 operator*(double s) const {return {x * s, y * s};}
};

inline double norm(const Vec2 & v) {return std::hypot(v.x, v.y);}
inline double angle_of(const Vec2 & v) {return std::atan2(v.y, v.x);}

inline double wrap_pi(double a)
{
  constexpr double PI = 3.14159265358979323846;
  constexpr double TWO_PI = 2.0 * PI;
  a = std::fmod(a + PI, TWO_PI);
  if (a < 0.0) {
    a += TWO_PI;
  }
  return a - PI;
}

inline Vec2 circle_intersect(const Vec2 & p1, double r1, const Vec2 & p2, double r2, double sign)
{
  const Vec2 d = p2 - p1;
  const double L = std::max(norm(d), 1e-9);
  const double x = (r1 * r1 - r2 * r2 + L * L) / (2.0 * L);
  const double h = std::sqrt(std::max(r1 * r1 - x * x, 0.0));
  const Vec2 e{d.x / L, d.y / L};
  const Vec2 n{-e.y, e.x};
  return p1 + e * x + n * (sign * h);
}

struct HexapodAngles
{
  double crank{0.0};
  double mid{0.0};
  double conn{0.0};
  double rear{0.0};
  double front{0.0};
  double link_rear{0.0};
  double link_front{0.0};
};

// Exact CAD points (mm in side frame) from Javi/sim/meshes/hexapod_layout.json
inline HexapodAngles solve_hexapod_side(double crank_rad)
{
  constexpr Vec2 C{0.0, 0.0};
  constexpr Vec2 A{-82.0, 0.0};
  constexpr Vec2 B{82.0, 0.0};
  constexpr Vec2 D{41.0, 40.0};
  constexpr Vec2 P0{10.0, 0.0};
  constexpr Vec2 Q0{3.026, 41.417};
  constexpr Vec2 Tr0{-63.853, 37.877};
  constexpr Vec2 Tf0{81.590, 41.998};

  const double r = norm(P0 - C);            // 10.0 mm
  const double phi0 = angle_of(P0 - C);     // 0.0 rad
  const double PQ = norm(P0 - Q0);          // 42.000054 mm
  const double DQ = norm(D - Q0);           // 38.000428 mm
  const double PTr = norm(P0 - Tr0);        // 82.999595 mm
  const double ATr = norm(A - Tr0);         // 41.999771 mm
  const double PTf = norm(P0 - Tf0);        // 82.999760 mm
  const double BTf = norm(B - Tf0);         // 42.000001 mm

  // Verified CAD assembly branches: sQ = +1, sR = +1, sF = -1
  const double phi = phi0 - crank_rad;
  const Vec2 P{C.x + r * std::cos(phi), C.y + r * std::sin(phi)};
  const Vec2 Q = circle_intersect(P, PQ, D, DQ, +1.0);
  const Vec2 Tr = circle_intersect(A, ATr, P, PTr, +1.0);
  const Vec2 Tf = circle_intersect(B, BTf, P, PTf, -1.0);

  auto rot_y = [](const Vec2 & o0, const Vec2 & x0, const Vec2 & o, const Vec2 & x) -> double {
      return -wrap_pi(angle_of(x - o) - angle_of(x0 - o0));
    };

  // Unwrapped relative to crank_rad so multi-turn rotation never jumps by 2*pi
  HexapodAngles out;
  out.crank = crank_rad;
  out.mid = rot_y(P0, Q0, P, Q) - crank_rad;
  out.link_rear = rot_y(P0, Tr0, P, Tr) - crank_rad;
  out.link_front = rot_y(P0, Tf0, P, Tf) - crank_rad;
  out.conn = rot_y(D, Q0, D, Q);
  out.rear = rot_y(A, Tr0, A, Tr);
  out.front = rot_y(B, Tf0, B, Tf);
  return out;
}

// Neo-Hookean latex band force (N) along +carriage (0.0 m = loaded, 0.081 m = fired)
// Matching Javi/sim/params.py & build_model.py: 4 strands 6x9 mm latex, PIN 3 (-44 mm), L0 = 75 mm
inline double latex_band_force_n(double stroke_m, bool releasing = true)
{
  constexpr double CARRIAGE_PIN_Z_MM = 102.0;
  constexpr double BASE_PIN_Z_MM = -44.0;   // PIN 3
  constexpr double BAND_L0_MM = 75.0;
  constexpr double BAND_STRANDS = 4.0;
  constexpr double BAND_G_MPA = 0.45;
  constexpr double BAND_AREA_MM2 = 35.3;
  constexpr double BAND_RETURN = 0.85;

  const double q_mm = stroke_m * 1000.0;
  const double d_mm = CARRIAGE_PIN_Z_MM - BASE_PIN_Z_MM - q_mm;
  const double lam = d_mm / BAND_L0_MM;
  if (lam <= 1.0) {
    return 0.0;
  }
  double f = BAND_STRANDS * BAND_G_MPA * BAND_AREA_MM2 * (lam - 1.0 / (lam * lam));
  if (releasing) {
    f *= BAND_RETURN;
  }
  return f;
}

}  // namespace scaler_twin
