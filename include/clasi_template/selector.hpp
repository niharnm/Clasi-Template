#pragma once

#include <functional>
#include <string>
#include <vector>

namespace clasi {

struct AutonRoutine {
  std::string name;
  std::function<void()> run;
};

class AutonSelector {
 public:
  void add(const std::string& name, const std::function<void()>& routine);
  void show();
  int selected_index() const { return selected_; }
  void run_selected();

 private:
  void draw();

  std::vector<AutonRoutine> routines_;
  int selected_ = 0;
};

}  // namespace clasi
