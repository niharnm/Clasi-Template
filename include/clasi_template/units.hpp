#pragma once

namespace clasi_units {
constexpr double kPi = 3.14159265358979323846;

inline double deg_to_rad(double deg) { return deg * (kPi / 180.0); }
inline double rad_to_deg(double rad) { return rad * (180.0 / kPi); }

inline double in_to_mm(double in) { return in * 25.4; }
inline double mm_to_in(double mm) { return mm / 25.4; }
}
