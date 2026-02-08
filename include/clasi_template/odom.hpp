#pragma once

#include "vex.h"

namespace clasi {

struct Pose {
  double x_in;
  double y_in;
  double heading_deg;
};

class Odom {
 public:
  void init();
  void reset(double x_in = 0.0, double y_in = 0.0, double heading_deg = 0.0);
  void start();
  void stop();
  Pose pose() const;
  bool calibrated() const { return calibrated_; }

 private:
  static int update_task(void* instance);
  void update_once();

  Pose pose_;
  double last_left_in_;
  double last_right_in_;
  double last_back_in_;
  bool running_;
  bool calibrated_;
  vex::thread* thread_;
};

}  // namespace clasi
