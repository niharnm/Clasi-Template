#include "clasi_template/path_boomerang.hpp"
#include "clasi_template/drive.hpp"

namespace clasi {

void Boomerang::go_to(Drive& drive, double x_in, double y_in, double heading_deg, double max_pct) {
  drive.drive_to_pose(x_in, y_in, heading_deg, max_pct);
}

}  // namespace clasi
