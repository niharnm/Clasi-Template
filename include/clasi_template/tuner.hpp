#pragma once

namespace clasi {

class Drive;

class Tuner {
 public:
  void run(Drive& drive);

 private:
  void draw(double drive_kp, double drive_ki, double drive_kd,
            double turn_kp, double turn_ki, double turn_kd);
};

}  // namespace clasi
