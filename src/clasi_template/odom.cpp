#include "clasi_template/odom.hpp"
#include "clasi_template/robot_config.hpp"
#include "clasi_template/robot_devices.hpp"
#include "clasi_template/units.hpp"

#include <cmath>

namespace clasi {

static double tracking_deg_to_in(double deg) {
  double rotations = deg / 360.0;
  double circumference = clasi_config::kTrackingWheelDiameterIn * clasi_units::kPi;
  return rotations * circumference;
}

static double drive_deg_to_in(double deg) {
  double rotations = deg / 360.0;
  double wheel_rot = rotations * clasi_config::kDriveGearRatio;
  double circumference = clasi_config::kWheelDiameterIn * clasi_units::kPi;
  return wheel_rot * circumference;
}

void Odom::init() {
  running_ = false;
  calibrated_ = false;
  thread_ = nullptr;
  pose_ = {0.0, 0.0, 0.0};
  last_left_in_ = 0.0;
  last_right_in_ = 0.0;
  last_back_in_ = 0.0;

  clasi_devices::init_optional_devices();

  if (clasi_devices::Imu) {
    clasi_devices::Imu->calibrate();
    while (clasi_devices::Imu->isCalibrating()) {
      vex::wait(20, vex::msec);
    }
  }

  if (clasi_devices::LeftTracking) clasi_devices::LeftTracking->resetPosition();
  if (clasi_devices::RightTracking) clasi_devices::RightTracking->resetPosition();
  if (clasi_devices::BackTracking) clasi_devices::BackTracking->resetPosition();
  clasi_devices::LeftFront.resetPosition();
  clasi_devices::LeftBack.resetPosition();
  clasi_devices::RightFront.resetPosition();
  clasi_devices::RightBack.resetPosition();

  calibrated_ = true;
}

void Odom::reset(double x_in, double y_in, double heading_deg) {
  pose_ = {x_in, y_in, heading_deg};
  last_left_in_ = 0.0;
  last_right_in_ = 0.0;
  last_back_in_ = 0.0;
  if (clasi_devices::LeftTracking) clasi_devices::LeftTracking->resetPosition();
  if (clasi_devices::RightTracking) clasi_devices::RightTracking->resetPosition();
  if (clasi_devices::BackTracking) clasi_devices::BackTracking->resetPosition();
  clasi_devices::LeftFront.resetPosition();
  clasi_devices::LeftBack.resetPosition();
  clasi_devices::RightFront.resetPosition();
  clasi_devices::RightBack.resetPosition();
  if (clasi_devices::Imu) clasi_devices::Imu->setHeading(heading_deg, vex::degrees);
}

void Odom::start() {
  if (running_) return;
  running_ = true;
  thread_ = new vex::thread(update_task, this);
}

void Odom::stop() {
  running_ = false;
}

Pose Odom::pose() const {
  return pose_;
}

int Odom::update_task(void* instance) {
  Odom* self = static_cast<Odom*>(instance);
  while (self->running_) {
    self->update_once();
    vex::wait(clasi_config::kOdomUpdateMs, vex::msec);
  }
  return 0;
}

void Odom::update_once() {
  double left_in = 0.0;
  double right_in = 0.0;
  double back_in = 0.0;

  bool has_left_tracking = clasi_devices::LeftTracking != nullptr;
  bool has_right_tracking = clasi_devices::RightTracking != nullptr;

  if (has_left_tracking && has_right_tracking) {
    left_in = tracking_deg_to_in(clasi_devices::LeftTracking->position(vex::degrees));
    right_in = tracking_deg_to_in(clasi_devices::RightTracking->position(vex::degrees));
  } else {
    left_in = drive_deg_to_in(clasi_devices::LeftFront.position(vex::degrees));
    right_in = drive_deg_to_in(clasi_devices::RightFront.position(vex::degrees));
  }

  if (clasi_devices::BackTracking) {
    back_in = tracking_deg_to_in(clasi_devices::BackTracking->position(vex::degrees));
  }

  double d_left = left_in - last_left_in_;
  double d_right = right_in - last_right_in_;
  double d_back = back_in - last_back_in_;

  last_left_in_ = left_in;
  last_right_in_ = right_in;
  last_back_in_ = back_in;

  double d_theta_deg = 0.0;
  if (clasi_devices::Imu) {
    d_theta_deg = clasi_devices::Imu->rotation(vex::degrees) - pose_.heading_deg;
  } else {
    double track_width = clasi_config::kLeftTrackingOffsetIn + clasi_config::kRightTrackingOffsetIn;
    if (track_width > 0.001) {
      d_theta_deg = clasi_units::rad_to_deg((d_right - d_left) / track_width);
    }
  }

  double heading_rad = clasi_units::deg_to_rad(pose_.heading_deg + (d_theta_deg / 2.0));
  double d_forward = (d_left + d_right) / 2.0;

  pose_.x_in += d_forward * std::cos(heading_rad) + d_back * std::sin(heading_rad);
  pose_.y_in += d_forward * std::sin(heading_rad) - d_back * std::cos(heading_rad);
  pose_.heading_deg += d_theta_deg;
}

}  // namespace clasi
