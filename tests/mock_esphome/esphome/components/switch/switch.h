#pragma once
#include "esphome/core/component.h"
namespace esphome::switch_ {
class Switch {
 public:
  virtual ~Switch() = default;
  bool state{false};
  int publish_count{0};
  void publish_state(bool s) { state = s; publish_count++; }
  void turn_on() { write_state(true); }
  void turn_off() { write_state(false); }
 protected:
  virtual void write_state(bool state) = 0;
};
#define LOG_SWITCH(prefix, type, obj) do { (void)(obj); } while (0)
}
