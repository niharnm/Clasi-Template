#include "clasi_template/motion.hpp"
#include "vex.h"

namespace clasi {

void MotionChain::add(const std::function<void()>& action) {
  actions_.push_back(action);
}

void MotionChain::clear() {
  actions_.clear();
}

void MotionChain::run() {
  running_ = true;
  for (const auto& action : actions_) {
    action();
  }
  running_ = false;
}

void MotionChain::start_async() {
  if (running_) return;
  thread_ = new vex::thread(run_task, this);
}

int MotionChain::run_task(void* instance) {
  MotionChain* self = static_cast<MotionChain*>(instance);
  self->run();
  return 0;
}

}  // namespace clasi
