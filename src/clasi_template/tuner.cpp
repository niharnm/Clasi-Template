#include "clasi_template/tuner.hpp"
#include "clasi_template/drive.hpp"
#include "clasi_template/robot_devices.hpp"

namespace clasi {

void Tuner::draw(double drive_kp, double drive_ki, double drive_kd,
                 double turn_kp, double turn_ki, double turn_kd) {
  clasi_devices::Brain.Screen.clearScreen();
  clasi_devices::Brain.Screen.setCursor(1, 1);
  clasi_devices::Brain.Screen.print("PID Tuner");

  clasi_devices::Brain.Screen.setCursor(3, 1);
  clasi_devices::Brain.Screen.print("Drive Kp: %.2f", drive_kp);
  clasi_devices::Brain.Screen.setCursor(4, 1);
  clasi_devices::Brain.Screen.print("Drive Ki: %.2f", drive_ki);
  clasi_devices::Brain.Screen.setCursor(5, 1);
  clasi_devices::Brain.Screen.print("Drive Kd: %.2f", drive_kd);

  clasi_devices::Brain.Screen.setCursor(7, 1);
  clasi_devices::Brain.Screen.print("Turn Kp: %.2f", turn_kp);
  clasi_devices::Brain.Screen.setCursor(8, 1);
  clasi_devices::Brain.Screen.print("Turn Ki: %.2f", turn_ki);
  clasi_devices::Brain.Screen.setCursor(9, 1);
  clasi_devices::Brain.Screen.print("Turn Kd: %.2f", turn_kd);

  clasi_devices::Brain.Screen.setCursor(11, 1);
  clasi_devices::Brain.Screen.print("L/R: select  A: +  B: -  Y: done");
}

void Tuner::run(Drive& drive) {
  int selection = 0;
  while (true) {
    draw(drive.drive_pid().kp(), drive.drive_pid().ki(), drive.drive_pid().kd(),
         drive.turn_pid().kp(), drive.turn_pid().ki(), drive.turn_pid().kd());

    if (clasi_devices::Controller.ButtonLeft.pressing()) {
      selection = (selection - 1 + 6) % 6;
      vex::wait(200, vex::msec);
    } else if (clasi_devices::Controller.ButtonRight.pressing()) {
      selection = (selection + 1) % 6;
      vex::wait(200, vex::msec);
    } else if (clasi_devices::Controller.ButtonA.pressing()) {
      double step = 0.05;
      if (selection == 0) drive.drive_pid().set_gains(drive.drive_pid().kp() + step, drive.drive_pid().ki(), drive.drive_pid().kd());
      if (selection == 1) drive.drive_pid().set_gains(drive.drive_pid().kp(), drive.drive_pid().ki() + step, drive.drive_pid().kd());
      if (selection == 2) drive.drive_pid().set_gains(drive.drive_pid().kp(), drive.drive_pid().ki(), drive.drive_pid().kd() + step);
      if (selection == 3) drive.turn_pid().set_gains(drive.turn_pid().kp() + step, drive.turn_pid().ki(), drive.turn_pid().kd());
      if (selection == 4) drive.turn_pid().set_gains(drive.turn_pid().kp(), drive.turn_pid().ki() + step, drive.turn_pid().kd());
      if (selection == 5) drive.turn_pid().set_gains(drive.turn_pid().kp(), drive.turn_pid().ki(), drive.turn_pid().kd() + step);
      vex::wait(200, vex::msec);
    } else if (clasi_devices::Controller.ButtonB.pressing()) {
      double step = 0.05;
      if (selection == 0) drive.drive_pid().set_gains(drive.drive_pid().kp() - step, drive.drive_pid().ki(), drive.drive_pid().kd());
      if (selection == 1) drive.drive_pid().set_gains(drive.drive_pid().kp(), drive.drive_pid().ki() - step, drive.drive_pid().kd());
      if (selection == 2) drive.drive_pid().set_gains(drive.drive_pid().kp(), drive.drive_pid().ki(), drive.drive_pid().kd() - step);
      if (selection == 3) drive.turn_pid().set_gains(drive.turn_pid().kp() - step, drive.turn_pid().ki(), drive.turn_pid().kd());
      if (selection == 4) drive.turn_pid().set_gains(drive.turn_pid().kp(), drive.turn_pid().ki() - step, drive.turn_pid().kd());
      if (selection == 5) drive.turn_pid().set_gains(drive.turn_pid().kp(), drive.turn_pid().ki(), drive.turn_pid().kd() - step);
      vex::wait(200, vex::msec);
    } else if (clasi_devices::Controller.ButtonY.pressing()) {
      break;
    }

    vex::wait(20, vex::msec);
  }
}

}  // namespace clasi
