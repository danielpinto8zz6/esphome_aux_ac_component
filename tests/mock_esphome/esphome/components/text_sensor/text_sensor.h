#pragma once
#include "esphome/core/component.h"
namespace esphome::text_sensor {
class TextSensor {
 public:
  std::string state;
  int publish_count{0};
  bool has_state_{false};
  void publish_state(const std::string &s) { state = s; has_state_ = true; publish_count++; }
  bool has_state() const { return has_state_; }
};
#define LOG_TEXT_SENSOR(prefix, type, obj) do { (void)(obj); } while (0)
}
