#pragma once

#include <functional>
#include <vector>

namespace clasi {

class MotionChain {
 public:
  void add(const std::function<void()>& action);
  void clear();
  void run();
  void start_async();
  bool running() const { return running_; }

 private:
  static int run_task(void* instance);

  std::vector<std::function<void()>> actions_;
  bool running_ = false;
  void* thread_ = nullptr;
};

}  // namespace clasi
