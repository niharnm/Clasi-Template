#pragma once

namespace clasi {

class Drive;

class Boomerang {
 public:
  void go_to(Drive& drive, double x_in, double y_in, double heading_deg, double max_pct);
};

}  // namespace clasi
