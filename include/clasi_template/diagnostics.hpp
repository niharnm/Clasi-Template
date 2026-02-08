#pragma once

namespace clasi {

class Drive;

class Diagnostics {
 public:
  void show_pose(const Drive& drive);
  void print_calibration_status();
};

}  // namespace clasi
