#pragma once

#include <cmath>
#include <vector>

namespace clasi {

struct PathPoint {
  double x_in;
  double y_in;
};

inline std::vector<PathPoint> make_line(double x0_in, double y0_in, double x1_in, double y1_in, int segments) {
  if (segments < 2) segments = 2;
  std::vector<PathPoint> path;
  path.reserve(segments);
  for (int i = 0; i < segments; ++i) {
    double t = static_cast<double>(i) / static_cast<double>(segments - 1);
    path.push_back({x0_in + (x1_in - x0_in) * t, y0_in + (y1_in - y0_in) * t});
  }
  return path;
}

inline std::vector<PathPoint> make_arc(double center_x_in, double center_y_in, double radius_in,
                                       double start_deg, double end_deg, int segments) {
  if (segments < 3) segments = 3;
  std::vector<PathPoint> path;
  path.reserve(segments);
  double start_rad = start_deg * (3.14159265358979323846 / 180.0);
  double end_rad = end_deg * (3.14159265358979323846 / 180.0);
  for (int i = 0; i < segments; ++i) {
    double t = static_cast<double>(i) / static_cast<double>(segments - 1);
    double angle = start_rad + (end_rad - start_rad) * t;
    path.push_back({center_x_in + std::cos(angle) * radius_in,
                    center_y_in + std::sin(angle) * radius_in});
  }
  return path;
}

class Drive;

class PurePursuit {
 public:
  void follow_path(Drive& drive, const std::vector<PathPoint>& path, double lookahead_in, double max_pct);

 private:
  PathPoint find_lookahead(const std::vector<PathPoint>& path, double x, double y, double lookahead_in, int start_idx);
};

}  // namespace clasi
