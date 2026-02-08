#pragma once

#include "vex.h"
#include "clasi_template/drive.hpp"
#include "clasi_template/robot_config.hpp"
#include "clasi_template/selector.hpp"

#include <cmath>

namespace clasi_easy {

inline double clamp(double value, double min_value, double max_value) {
  if (value < min_value) return min_value;
  if (value > max_value) return max_value;
  return value;
}

inline double apply_deadzone(double pct, double deadzone_pct) {
  if (std::fabs(pct) < deadzone_pct) return 0.0;
  return pct;
}

inline double apply_curve(double pct, double expo) {
  double sign = (pct < 0.0) ? -1.0 : 1.0;
  double mag = std::fabs(pct) / 100.0;
  double curved = std::pow(mag, expo);
  return sign * curved * 100.0;
}

inline double apply_min_output(double pct, double min_pct) {
  if (pct == 0.0) return 0.0;
  if (std::fabs(pct) < min_pct) return (pct < 0.0) ? -min_pct : min_pct;
  return pct;
}

inline double filter_drive_input(double pct) {
  if (!clasi_config::kEnableInputCurve) return clamp(pct, -100.0, 100.0);
  double out = apply_deadzone(pct, clasi_config::kDriveDeadzonePct);
  out = apply_curve(out, clasi_config::kDriveExpo);
  out = apply_min_output(out, clasi_config::kMinOutputPct);
  return clamp(out, -100.0, 100.0);
}

inline double filter_turn_input(double pct) {
  if (!clasi_config::kEnableInputCurve) return clamp(pct, -100.0, 100.0);
  double out = apply_deadzone(pct, clasi_config::kTurnDeadzonePct);
  out = apply_curve(out, clasi_config::kTurnExpo);
  out = apply_min_output(out, clasi_config::kMinOutputPct);
  return clamp(out, -100.0, 100.0);
}

inline void arcade(clasi::Drive& drive, double forward_pct, double turn_pct) {
  drive.arcade(filter_drive_input(forward_pct), filter_turn_input(turn_pct));
}

inline void tank(clasi::Drive& drive, double left_pct, double right_pct) {
  drive.tank(filter_drive_input(left_pct), filter_drive_input(right_pct));
}

inline void controller_arcade(clasi::Drive& drive, vex::controller& controller) {
  double forward = controller.Axis3.position(vex::percent);
  double turn = controller.Axis1.position(vex::percent);
  arcade(drive, forward, turn);
}

inline void controller_tank(clasi::Drive& drive, vex::controller& controller) {
  double left = controller.Axis3.position(vex::percent);
  double right = controller.Axis2.position(vex::percent);
  tank(drive, left, right);
}

inline void drive_forward(clasi::Drive& drive, double inches, double max_pct = clasi_config::kMaxDrivePct) {
  drive.drive_distance(inches, max_pct);
}

inline void turn_deg(clasi::Drive& drive, double heading_deg, double max_pct = clasi_config::kMaxTurnPct) {
  drive.turn_to_heading(heading_deg, max_pct);
}

inline void go_to(clasi::Drive& drive, double x_in, double y_in, double max_pct = clasi_config::kMaxDrivePct) {
  drive.drive_to_point(x_in, y_in, max_pct);
}

inline void go_to_pose(clasi::Drive& drive, double x_in, double y_in, double heading_deg, double max_pct = clasi_config::kMaxDrivePct) {
  drive.drive_to_pose(x_in, y_in, heading_deg, max_pct);
}

inline void auton_add(clasi::AutonSelector& selector, const char* name, void (*fn)()) {
  selector.add(name, fn);
}

}  // namespace clasi_easy
