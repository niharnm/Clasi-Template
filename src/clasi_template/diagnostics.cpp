#include "clasi_template/diagnostics.hpp"
#include "clasi_template/drive.hpp"
#include "clasi_template/robot_devices.hpp"

namespace clasi {

void Diagnostics::show_pose(const Drive& drive) {
  Pose pose = drive.odom().pose();
  clasi_devices::Brain.Screen.clearScreen();
  clasi_devices::Brain.Screen.setCursor(1, 1);
  clasi_devices::Brain.Screen.print("Pose");
  clasi_devices::Brain.Screen.setCursor(3, 1);
  clasi_devices::Brain.Screen.print("X: %.2f", pose.x_in);
  clasi_devices::Brain.Screen.setCursor(4, 1);
  clasi_devices::Brain.Screen.print("Y: %.2f", pose.y_in);
  clasi_devices::Brain.Screen.setCursor(5, 1);
  clasi_devices::Brain.Screen.print("H: %.2f", pose.heading_deg);
}

void Diagnostics::print_calibration_status() {
  clasi_devices::Brain.Screen.setCursor(7, 1);
  clasi_devices::Brain.Screen.print("IMU: %s", clasi_devices::Imu ? "OK" : "Disabled");
  clasi_devices::Brain.Screen.setCursor(8, 1);
  clasi_devices::Brain.Screen.print("Tracking: %s",
                                 (clasi_devices::LeftTracking && clasi_devices::RightTracking) ? "OK" : "Disabled");
}

}  // namespace clasi
