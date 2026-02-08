#include "vex.h"
#include "clasi_template.hpp"

using namespace vex;

competition Competition;

clasi::Drive drive;
clasi::AutonSelector selector;
clasi::PurePursuit pure_pursuit;
clasi::Boomerang boomerang;
clasi::Tuner tuner;

void auton_drive_forward() {
  drive.odom().reset(0, 0, 0);
  clasi_easy::drive_forward(drive, 24, 60);
}

void auton_turn_90() {
  drive.odom().reset(0, 0, 0);
  clasi_easy::turn_deg(drive, 90, 50);
}

void auton_drive_to_point() {
  drive.odom().reset(0, 0, 0);
  drive.drive_to_point(24, 0, 60);
  drive.turn_to_heading(90, 50);
  drive.drive_distance(12, 50);
}

void auton_curved_path() {
  drive.odom().reset(0, 0, 0);
  std::vector<clasi::PathPoint> path = clasi::make_arc(0, 0, 24, 0, 60, 8);
  pure_pursuit.follow_path(drive, path, clasi_config::kLookaheadIn, clasi_config::kPathMaxPct);
}

void auton_boomerang() {
  drive.odom().reset(0, 0, 0);
  boomerang.go_to(drive, 30, 18, 45, 60);
}

void pre_auton() {
  vexcodeInit();
  drive.init();

  if (clasi_config::kProfile == clasi_config::Profile::kBeginner) {
    clasi_easy::auton_add(selector, "DriveForward", auton_drive_forward);
    clasi_easy::auton_add(selector, "Turn90", auton_turn_90);
  } else {
    selector.add("DriveToPoint", auton_drive_to_point);
    selector.add("CurvedPath", auton_curved_path);
    selector.add("Boomerang", auton_boomerang);
  }
  selector.show();
}

void autonomous() {
  selector.run_selected();
}

void usercontrol() {
  while (true) {
    if (clasi_config::kProfile == clasi_config::Profile::kBeginner) {
      if (clasi_config::kDriveType == clasi_config::DriveType::kArcade) {
        clasi_easy::controller_arcade(drive, Controller);
      } else {
        clasi_easy::controller_tank(drive, Controller);
      }
    } else {
      double forward = Controller.Axis3.position(percent);
      double turn = Controller.Axis1.position(percent);
      double left = Controller.Axis3.position(percent);
      double right = Controller.Axis2.position(percent);

      if (clasi_config::kDriveType == clasi_config::DriveType::kArcade) {
        drive.arcade(forward, turn);
      } else {
        drive.tank(left, right);
      }

      if (clasi_config::kEnableTuner && Controller.ButtonY.pressing()) {
        tuner.run(drive);
      }
    }

    vex::wait(20, msec);
  }
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  pre_auton();
  while (true) {
    vex::wait(100, msec);
  }
}
