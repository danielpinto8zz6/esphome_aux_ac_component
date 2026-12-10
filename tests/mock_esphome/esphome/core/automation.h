#pragma once
#include "esphome/core/component.h"
namespace esphome {
template<typename T, typename... Ts> class TemplatableValue {
 public:
  TemplatableValue() = default;
  TemplatableValue(T val) : val_(val), has_val_(true) {}
  TemplatableValue(std::function<T(Ts...)> f) : f_(std::move(f)) {}
  T value(Ts... x) { return f_ ? f_(x...) : val_; }
 private:
  T val_{};
  bool has_val_{false};
  std::function<T(Ts...)> f_{};
};
#define TEMPLATABLE_VALUE(type, name) \
 protected: \
  TemplatableValue<type, Ts...> name##_; \
 public: \
  template<typename V> void set_##name(V val) { this->name##_ = val; }

template<typename... Ts> class Action {
 public:
  virtual ~Action() = default;
  virtual void play(const Ts &...x) = 0;
};
}  // namespace esphome
