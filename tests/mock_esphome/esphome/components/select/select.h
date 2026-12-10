#pragma once
#include "esphome/core/component.h"
namespace esphome::select {
class SelectTraits {
 public:
  std::vector<const char *> options;
  void set_options(std::initializer_list<const char *> o) { options = o; }
};
class Select {
 public:
  virtual ~Select() = default;
  SelectTraits traits;
  optional<size_t> active_index_{};
  int publish_count{0};
  void publish_state(size_t index) { active_index_ = index; publish_count++; }
  void publish_state(const char *opt) {
    for (size_t i = 0; i < traits.options.size(); i++) {
      if (strcmp(traits.options[i], opt) == 0) { publish_state(i); return; }
    }
  }
  optional<size_t> active_index() const { return active_index_; }
  void trigger_control(size_t idx) { control(idx); }
 protected:
  virtual void control(size_t index) { (void)index; }
  virtual void control(const std::string &value) { (void)value; }
};
#define LOG_SELECT(prefix, type, obj) do { (void)(obj); } while (0)
}
