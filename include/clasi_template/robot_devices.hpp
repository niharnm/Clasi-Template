#pragma once

#include "vex.h"

namespace clasi_devices {

extern vex::brain Brain;
extern vex::controller Controller;

extern vex::motor LeftFront;
extern vex::motor LeftBack;
extern vex::motor RightFront;
extern vex::motor RightBack;

extern vex::motor HoloLeft;
extern vex::motor HoloRight;

extern vex::motor_group LeftDrive;
extern vex::motor_group RightDrive;

extern vex::inertial* Imu;
extern vex::rotation* LeftTracking;
extern vex::rotation* RightTracking;
extern vex::rotation* BackTracking;

void init_optional_devices();

}  // namespace clasi_devices
