#pragma once
#include "esphome/core/component.h"
namespace esphome::sensor {
class Sensor {
 public:
  float state{NAN};
  int publish_count{0};
  bool has_state_{false};
  void publish_state(float s) { state = s; has_state_ = true; publish_count++; }
  bool has_state() const { return has_state_; }
};
#define LOG_SENSOR(prefix, type, obj) do { (void)(obj); } while (0)
}
