#include "clasi_template/robot_devices.hpp"
#include "clasi_template/robot_config.hpp"

namespace clasi_devices {

vex::brain Brain;
vex::controller Controller = vex::controller(vex::controllerType::primary);

vex::motor LeftFront = vex::motor(clasi_config::kLeftFrontPort, vex::gearSetting::ratio18_1, clasi_config::kLeftReversed);
vex::motor LeftBack = vex::motor(clasi_config::kLeftBackPort, vex::gearSetting::ratio18_1, clasi_config::kLeftReversed);

vex::motor RightFront = vex::motor(clasi_config::kRightFrontPort, vex::gearSetting::ratio18_1, clasi_config::kRightReversed);
vex::motor RightBack = vex::motor(clasi_config::kRightBackPort, vex::gearSetting::ratio18_1, clasi_config::kRightReversed);

vex::motor HoloLeft = vex::motor(clasi_config::kHoloLeftPort, vex::gearSetting::ratio18_1, clasi_config::kHoloLeftReversed);
vex::motor HoloRight = vex::motor(clasi_config::kHoloRightPort, vex::gearSetting::ratio18_1, clasi_config::kHoloRightReversed);

vex::motor_group LeftDrive(LeftFront, LeftBack);
vex::motor_group RightDrive(RightFront, RightBack);

vex::inertial* Imu = nullptr;
vex::rotation* LeftTracking = nullptr;
vex::rotation* RightTracking = nullptr;
vex::rotation* BackTracking = nullptr;

void init_optional_devices() {
  if (clasi_config::kUseImu) {
    Imu = new vex::inertial(clasi_config::kImuPort);
  }
  if (clasi_config::kUseTrackingWheels) {
    LeftTracking = new vex::rotation(clasi_config::kLeftTrackingPort);
    RightTracking = new vex::rotation(clasi_config::kRightTrackingPort);
    BackTracking = new vex::rotation(clasi_config::kBackTrackingPort);
  }
}

}  // namespace clasi_devices
