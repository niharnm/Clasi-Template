#include "clasi_template/pid.hpp"

namespace clasi {

PID::PID(double kp, double ki, double kd)
    : kp_(kp), ki_(ki), kd_(kd), output_min_(-100.0), output_max_(100.0), integral_(0.0), last_error_(0.0), first_step_(true) {}

void PID::set_gains(double kp, double ki, double kd) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
}

void PID::set_limits(double output_min, double output_max) {
  output_min_ = output_min;
  output_max_ = output_max;
}

void PID::reset() {
  integral_ = 0.0;
  last_error_ = 0.0;
  first_step_ = true;
}

double PID::step(double error, double dt_s) {
  if (first_step_) {
    last_error_ = error;
    first_step_ = false;
  }

  integral_ += error * dt_s;
  double derivative = (error - last_error_) / dt_s;
  last_error_ = error;

  double output = (kp_ * error) + (ki_ * integral_) + (kd_ * derivative);
  if (output > output_max_) output = output_max_;
  if (output < output_min_) output = output_min_;
  return output;
}

}  // namespace clasi
