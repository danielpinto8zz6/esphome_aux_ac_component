#pragma once
#include "esphome/core/component.h"
namespace esphome::binary_sensor {
class BinarySensor {
 public:
  bool state{false};
  int publish_count{0};
  bool has_state_{false};
  void publish_state(bool s) { state = s; has_state_ = true; publish_count++; }
  bool has_state() const { return has_state_; }
};
#define LOG_BINARY_SENSOR(prefix, type, obj) do { (void)(obj); } while (0)
}
