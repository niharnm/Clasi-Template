#pragma once

#include "vex.h"
#include "clasi_template/odom.hpp"
#include "clasi_template/pid.hpp"

namespace clasi {

class Drive {
 public:
  void init();
  void set_brake(vex::brakeType mode);

  void arcade(double forward_pct, double turn_pct);
  void tank(double left_pct, double right_pct);
  void stop();

  void drive_distance(double inches, double max_pct);
  void turn_to_heading(double heading_deg, double max_pct);
  void turn_to_point(double x_in, double y_in, double max_pct);
  void swing_to_heading(double heading_deg, double max_pct, bool swing_left);
  void drive_to_point(double x_in, double y_in, double max_pct);
  void drive_to_pose(double x_in, double y_in, double heading_deg, double max_pct);

  void drive_distance_async(double inches, double max_pct);
  void turn_to_heading_async(double heading_deg, double max_pct);
  void turn_to_point_async(double x_in, double y_in, double max_pct);
  void drive_to_point_async(double x_in, double y_in, double max_pct);
  void drive_to_pose_async(double x_in, double y_in, double heading_deg, double max_pct);
  void stop_motion();
  bool motion_running() const { return motion_running_; }

  Odom& odom() { return odom_; }
  PID& drive_pid() { return drive_pid_; }
  PID& turn_pid() { return turn_pid_; }

 private:
  static int motion_task(void* instance);
  void run_motion();

  enum class MotionType {
    kNone,
    kDriveDistance,
    kTurnHeading,
    kTurnPoint,
    kDrivePoint,
    kDrivePose
  };

  MotionType motion_type_ = MotionType::kNone;
  double motion_a_ = 0.0;
  double motion_b_ = 0.0;
  double motion_c_ = 0.0;
  double motion_max_pct_ = 0.0;
  bool motion_running_ = false;
  bool motion_cancel_ = false;
  bool motion_internal_ = false;
  vex::thread* motion_thread_ = nullptr;

  Odom odom_;
  PID drive_pid_{0, 0, 0};
  PID turn_pid_{0, 0, 0};
};

}  // namespace clasi
