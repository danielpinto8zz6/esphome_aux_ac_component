#pragma once
#include "esphome/core/component.h"
namespace esphome::number {
class Number {
 public:
  virtual ~Number() = default;
  float state{NAN};
  bool has_state_{false};
  int publish_count{0};
  void publish_state(float s) { state = s; has_state_ = true; publish_count++; }
  bool has_state() const { return has_state_; }
  void trigger_control(float val) { control(val); }
 protected:
  virtual void control(float value) = 0;
};
#define LOG_NUMBER(prefix, type, obj) do { (void)(obj); } while (0)
}
