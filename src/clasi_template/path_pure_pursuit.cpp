#include "clasi_template/path_pure_pursuit.hpp"
#include "clasi_template/drive.hpp"
#include "clasi_template/robot_config.hpp"
#include "clasi_template/units.hpp"

#include <cmath>

namespace clasi {

static double distance(double x1, double y1, double x2, double y2) {
  double dx = x2 - x1;
  double dy = y2 - y1;
  return std::sqrt(dx * dx + dy * dy);
}

void PurePursuit::follow_path(Drive& drive, const std::vector<PathPoint>& path, double lookahead_in, double max_pct) {
  if (path.empty()) return;

  int idx = 0;
  while (idx < static_cast<int>(path.size())) {
    Pose pose = drive.odom().pose();
    PathPoint look = find_lookahead(path, pose.x_in, pose.y_in, lookahead_in, idx);

    double dx = look.x_in - pose.x_in;
    double dy = look.y_in - pose.y_in;
    double target_heading = clasi_units::rad_to_deg(std::atan2(dy, dx));

    double heading_error = target_heading - pose.heading_deg;
    while (heading_error > 180.0) heading_error -= 360.0;
    while (heading_error < -180.0) heading_error += 360.0;

    double turn = (heading_error / 90.0) * max_pct;
    double forward = max_pct;

    drive.tank(forward + turn, forward - turn);

    if (distance(pose.x_in, pose.y_in, path.back().x_in, path.back().y_in) < lookahead_in / 2.0) {
      break;
    }

    if (distance(pose.x_in, pose.y_in, path[idx].x_in, path[idx].y_in) < lookahead_in / 2.0) {
      idx++;
    }

    vex::wait(10, vex::msec);
  }

  drive.stop();
}

PathPoint PurePursuit::find_lookahead(const std::vector<PathPoint>& path, double x, double y, double lookahead_in, int start_idx) {
  for (int i = start_idx; i < static_cast<int>(path.size()); ++i) {
    if (distance(x, y, path[i].x_in, path[i].y_in) >= lookahead_in) {
      return path[i];
    }
  }
  return path.back();
}

}  // namespace clasi
