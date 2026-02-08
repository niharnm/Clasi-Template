#pragma once

namespace clasi {

class PID {
 public:
  PID(double kp, double ki, double kd);

  void set_gains(double kp, double ki, double kd);
  void set_limits(double output_min, double output_max);
  void reset();

  double step(double error, double dt_s);

  double kp() const { return kp_; }
  double ki() const { return ki_; }
  double kd() const { return kd_; }

 private:
  double kp_;
  double ki_;
  double kd_;
  double output_min_;
  double output_max_;
  double integral_;
  double last_error_;
  bool first_step_;
};

}  // namespace clasi
