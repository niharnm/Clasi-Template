#include "clasi_template/drive.hpp"
#include "clasi_template/robot_config.hpp"
#include "clasi_template/robot_devices.hpp"
#include "clasi_template/units.hpp"

#include <cmath>
#include <limits>

namespace clasi {

namespace {

int drive_timeout_ms(double inches) {
  if (!clasi_config::kEnableTimeouts) return std::numeric_limits<int>::max();
  int base = clasi_config::kDriveTimeoutBaseMs;
  int per = clasi_config::kDriveTimeoutPerInMs;
  return base + static_cast<int>(std::fabs(inches) * per);
}

int pose_timeout_ms(double inches) {
  if (!clasi_config::kEnableTimeouts) return std::numeric_limits<int>::max();
  int base = clasi_config::kPoseTimeoutBaseMs;
  int per = clasi_config::kPoseTimeoutPerInMs;
  return base + static_cast<int>(std::fabs(inches) * per);
}

int turn_timeout_ms(double deg) {
  if (!clasi_config::kEnableTimeouts) return std::numeric_limits<int>::max();
  int base = clasi_config::kTurnTimeoutBaseMs;
  int per = clasi_config::kTurnTimeoutPerDegMs;
  return base + static_cast<int>(std::fabs(deg) * per);
}

double wrap_heading_error(double error) {
  while (error > 180.0) error -= 360.0;
  while (error < -180.0) error += 360.0;
  return error;
}

}  // namespace

void Drive::init() {
  odom_.init();
  odom_.start();
  drive_pid_.set_gains(clasi_config::kDriveKp, clasi_config::kDriveKi, clasi_config::kDriveKd);
  turn_pid_.set_gains(clasi_config::kTurnKp, clasi_config::kTurnKi, clasi_config::kTurnKd);
  drive_pid_.set_limits(-clasi_config::kMaxDrivePct, clasi_config::kMaxDrivePct);
  turn_pid_.set_limits(-clasi_config::kMaxTurnPct, clasi_config::kMaxTurnPct);
}

void Drive::set_brake(vex::brakeType mode) {
  clasi_devices::LeftDrive.setBrake(mode);
  clasi_devices::RightDrive.setBrake(mode);
}

void Drive::arcade(double forward_pct, double turn_pct) {
  double left = forward_pct + turn_pct;
  double right = forward_pct - turn_pct;
  tank(left, right);
}

void Drive::tank(double left_pct, double right_pct) {
  clasi_devices::LeftDrive.spin(vex::forward, left_pct, vex::percent);
  clasi_devices::RightDrive.spin(vex::forward, right_pct, vex::percent);
}

void Drive::stop() {
  clasi_devices::LeftDrive.stop();
  clasi_devices::RightDrive.stop();
}

void Drive::drive_distance(double inches, double max_pct) {
  if (motion_running_ && !motion_internal_) stop_motion();
  Pose start = odom_.pose();
  drive_pid_.set_limits(-max_pct, max_pct);
  drive_pid_.reset();

  int elapsed_ms = 0;
  int stall_ms = 0;
  double last_dist = 0.0;
  int timeout_ms = drive_timeout_ms(inches);

  while (true) {
    if (motion_cancel_) break;
    Pose now = odom_.pose();
    double dx = now.x_in - start.x_in;
    double dy = now.y_in - start.y_in;
    double dist = std::sqrt(dx * dx + dy * dy);
    double error = inches - dist;
    if (std::fabs(error) < 0.5) break;

    double output = drive_pid_.step(error, 0.01);
    tank(output, output);

    double delta = std::fabs(dist - last_dist);
    last_dist = dist;
    if (delta < clasi_config::kStallMinDeltaIn) {
      stall_ms += 10;
    } else {
      stall_ms = 0;
    }

    vex::wait(10, vex::msec);
    elapsed_ms += 10;
    if (elapsed_ms > timeout_ms || stall_ms > clasi_config::kStallWindowMs) break;
  }
  stop();
}

void Drive::turn_to_heading(double heading_deg, double max_pct) {
  if (motion_running_ && !motion_internal_) stop_motion();
  turn_pid_.set_limits(-max_pct, max_pct);
  turn_pid_.reset();

  Pose start = odom_.pose();
  double start_error = wrap_heading_error(heading_deg - start.heading_deg);
  int elapsed_ms = 0;
  int stall_ms = 0;
  double last_error = 0.0;
  int timeout_ms = turn_timeout_ms(start_error);

  while (true) {
    if (motion_cancel_) break;
    Pose now = odom_.pose();
    double error = wrap_heading_error(heading_deg - now.heading_deg);
    if (std::fabs(error) < 1.0) break;

    double output = turn_pid_.step(error, 0.01);
    tank(output, -output);

    double delta = std::fabs(error - last_error);
    last_error = error;
    if (delta < 0.2) {
      stall_ms += 10;
    } else {
      stall_ms = 0;
    }

    vex::wait(10, vex::msec);
    elapsed_ms += 10;
    if (elapsed_ms > timeout_ms || stall_ms > clasi_config::kStallWindowMs) break;
  }
  stop();
}

void Drive::turn_to_point(double x_in, double y_in, double max_pct) {
  Pose now = odom_.pose();
  double dx = x_in - now.x_in;
  double dy = y_in - now.y_in;
  double target_heading = clasi_units::rad_to_deg(std::atan2(dy, dx));
  turn_to_heading(target_heading, max_pct);
}

void Drive::swing_to_heading(double heading_deg, double max_pct, bool swing_left) {
  if (motion_running_ && !motion_internal_) stop_motion();
  turn_pid_.set_limits(-max_pct, max_pct);
  turn_pid_.reset();

  Pose start = odom_.pose();
  double start_error = wrap_heading_error(heading_deg - start.heading_deg);
  int elapsed_ms = 0;
  int stall_ms = 0;
  double last_error = 0.0;
  int timeout_ms = turn_timeout_ms(start_error);

  while (true) {
    if (motion_cancel_) break;
    Pose now = odom_.pose();
    double error = wrap_heading_error(heading_deg - now.heading_deg);
    if (std::fabs(error) < 1.0) break;

    double output = turn_pid_.step(error, 0.01);
    if (swing_left) {
      tank(0.0, -output);
    } else {
      tank(output, 0.0);
    }

    double delta = std::fabs(error - last_error);
    last_error = error;
    if (delta < 0.2) {
      stall_ms += 10;
    } else {
      stall_ms = 0;
    }

    vex::wait(10, vex::msec);
    elapsed_ms += 10;
    if (elapsed_ms > timeout_ms || stall_ms > clasi_config::kStallWindowMs) break;
  }
  stop();
}

void Drive::drive_to_point(double x_in, double y_in, double max_pct) {
  Pose now = odom_.pose();
  double dx = x_in - now.x_in;
  double dy = y_in - now.y_in;
  double target_heading = clasi_units::rad_to_deg(std::atan2(dy, dx));
  drive_to_pose(x_in, y_in, target_heading, max_pct);
}

void Drive::drive_to_pose(double x_in, double y_in, double heading_deg, double max_pct) {
  if (motion_running_ && !motion_internal_) stop_motion();
  drive_pid_.set_limits(-max_pct, max_pct);
  turn_pid_.set_limits(-max_pct, max_pct);
  drive_pid_.reset();
  turn_pid_.reset();

  int elapsed_ms = 0;
  int stall_ms = 0;
  double last_dist = 0.0;
  Pose start = odom_.pose();
  double start_dx = x_in - start.x_in;
  double start_dy = y_in - start.y_in;
  int timeout_ms = pose_timeout_ms(std::sqrt(start_dx * start_dx + start_dy * start_dy));

  while (true) {
    if (motion_cancel_) break;
    Pose now = odom_.pose();
    double dx = x_in - now.x_in;
    double dy = y_in - now.y_in;
    double dist = std::sqrt(dx * dx + dy * dy);

    double target_heading = clasi_units::rad_to_deg(std::atan2(dy, dx));
    double heading_error = wrap_heading_error(target_heading - now.heading_deg);
    double turn_error = wrap_heading_error(heading_deg - now.heading_deg);

    if (dist < 1.0 && std::fabs(turn_error) < 2.0) break;

    double drive_out = drive_pid_.step(dist, 0.01);
    double turn_out = turn_pid_.step(heading_error, 0.01);

    tank(drive_out + turn_out, drive_out - turn_out);

    double delta = std::fabs(dist - last_dist);
    last_dist = dist;
    if (delta < clasi_config::kStallMinDeltaIn) {
      stall_ms += 10;
    } else {
      stall_ms = 0;
    }

    vex::wait(10, vex::msec);
    elapsed_ms += 10;
    if (elapsed_ms > timeout_ms || stall_ms > clasi_config::kStallWindowMs) break;
  }
  stop();
}

void Drive::drive_distance_async(double inches, double max_pct) {
  stop_motion();
  motion_type_ = MotionType::kDriveDistance;
  motion_a_ = inches;
  motion_max_pct_ = max_pct;
  motion_cancel_ = false;
  motion_running_ = true;
  motion_thread_ = new vex::thread(motion_task, this);
}

void Drive::turn_to_heading_async(double heading_deg, double max_pct) {
  stop_motion();
  motion_type_ = MotionType::kTurnHeading;
  motion_a_ = heading_deg;
  motion_max_pct_ = max_pct;
  motion_cancel_ = false;
  motion_running_ = true;
  motion_thread_ = new vex::thread(motion_task, this);
}

void Drive::turn_to_point_async(double x_in, double y_in, double max_pct) {
  stop_motion();
  motion_type_ = MotionType::kTurnPoint;
  motion_a_ = x_in;
  motion_b_ = y_in;
  motion_max_pct_ = max_pct;
  motion_cancel_ = false;
  motion_running_ = true;
  motion_thread_ = new vex::thread(motion_task, this);
}

void Drive::drive_to_point_async(double x_in, double y_in, double max_pct) {
  stop_motion();
  motion_type_ = MotionType::kDrivePoint;
  motion_a_ = x_in;
  motion_b_ = y_in;
  motion_max_pct_ = max_pct;
  motion_cancel_ = false;
  motion_running_ = true;
  motion_thread_ = new vex::thread(motion_task, this);
}

void Drive::drive_to_pose_async(double x_in, double y_in, double heading_deg, double max_pct) {
  stop_motion();
  motion_type_ = MotionType::kDrivePose;
  motion_a_ = x_in;
  motion_b_ = y_in;
  motion_c_ = heading_deg;
  motion_max_pct_ = max_pct;
  motion_cancel_ = false;
  motion_running_ = true;
  motion_thread_ = new vex::thread(motion_task, this);
}

void Drive::stop_motion() {
  motion_cancel_ = true;
  if (!motion_running_) {
    if (motion_thread_) {
      delete motion_thread_;
      motion_thread_ = nullptr;
    }
    motion_cancel_ = false;
    motion_type_ = MotionType::kNone;
    return;
  }
  int waited_ms = 0;
  while (motion_running_ && waited_ms < 500) {
    vex::wait(10, vex::msec);
    waited_ms += 10;
  }
  if (motion_thread_) {
    delete motion_thread_;
    motion_thread_ = nullptr;
  }
  motion_cancel_ = false;
  motion_running_ = false;
  motion_type_ = MotionType::kNone;
}

int Drive::motion_task(void* instance) {
  Drive* self = static_cast<Drive*>(instance);
  self->run_motion();
  self->motion_running_ = false;
  return 0;
}

void Drive::run_motion() {
  motion_internal_ = true;
  switch (motion_type_) {
    case MotionType::kDriveDistance:
      drive_distance(motion_a_, motion_max_pct_);
      break;
    case MotionType::kTurnHeading:
      turn_to_heading(motion_a_, motion_max_pct_);
      break;
    case MotionType::kTurnPoint:
      turn_to_point(motion_a_, motion_b_, motion_max_pct_);
      break;
    case MotionType::kDrivePoint:
      drive_to_point(motion_a_, motion_b_, motion_max_pct_);
      break;
    case MotionType::kDrivePose:
      drive_to_pose(motion_a_, motion_b_, motion_c_, motion_max_pct_);
      break;
    case MotionType::kNone:
    default:
      break;
  }
  motion_internal_ = false;
}

}  // namespace clasi
