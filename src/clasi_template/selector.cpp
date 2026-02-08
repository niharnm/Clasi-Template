#include "clasi_template/selector.hpp"
#include "clasi_template/robot_devices.hpp"

namespace clasi {

void AutonSelector::add(const std::string& name, const std::function<void()>& routine) {
  routines_.push_back({name, routine});
}

void AutonSelector::draw() {
  clasi_devices::Brain.Screen.clearScreen();
  clasi_devices::Brain.Screen.setCursor(1, 1);
  clasi_devices::Brain.Screen.print("Auton Select");

  for (int i = 0; i < static_cast<int>(routines_.size()); ++i) {
    clasi_devices::Brain.Screen.setCursor(3 + i, 1);
    if (i == selected_) {
      clasi_devices::Brain.Screen.print("> %s", routines_[i].name.c_str());
    } else {
      clasi_devices::Brain.Screen.print("  %s", routines_[i].name.c_str());
    }
  }
}

void AutonSelector::show() {
  if (routines_.empty()) return;
  draw();

  while (true) {
    if (clasi_devices::Controller.ButtonLeft.pressing()) {
      selected_ = (selected_ - 1 + routines_.size()) % routines_.size();
      draw();
      vex::wait(200, vex::msec);
    } else if (clasi_devices::Controller.ButtonRight.pressing()) {
      selected_ = (selected_ + 1) % routines_.size();
      draw();
      vex::wait(200, vex::msec);
    } else if (clasi_devices::Controller.ButtonA.pressing()) {
      break;
    }
    vex::wait(20, vex::msec);
  }
}

void AutonSelector::run_selected() {
  if (routines_.empty()) return;
  routines_[selected_].run();
}

}  // namespace clasi
