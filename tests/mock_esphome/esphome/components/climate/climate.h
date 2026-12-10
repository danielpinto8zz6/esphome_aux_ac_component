#pragma once
#include "esphome/core/component.h"
#include <set>

namespace esphome::climate {

enum ClimateMode : uint8_t {
  CLIMATE_MODE_OFF = 0,
  CLIMATE_MODE_HEAT_COOL = 1,
  CLIMATE_MODE_COOL = 2,
  CLIMATE_MODE_HEAT = 3,
  CLIMATE_MODE_FAN_ONLY = 4,
  CLIMATE_MODE_DRY = 5,
  CLIMATE_MODE_AUTO = 6,
};
enum ClimateFanMode : uint8_t {
  CLIMATE_FAN_ON = 0,
  CLIMATE_FAN_OFF = 1,
  CLIMATE_FAN_AUTO = 2,
  CLIMATE_FAN_LOW = 3,
  CLIMATE_FAN_MEDIUM = 4,
  CLIMATE_FAN_HIGH = 5,
  CLIMATE_FAN_MIDDLE = 6,
  CLIMATE_FAN_FOCUS = 7,
  CLIMATE_FAN_DIFFUSE = 8,
  CLIMATE_FAN_QUIET = 9,
};
enum ClimateSwingMode : uint8_t {
  CLIMATE_SWING_OFF = 0,
  CLIMATE_SWING_BOTH = 1,
  CLIMATE_SWING_VERTICAL = 2,
  CLIMATE_SWING_HORIZONTAL = 3,
};
enum ClimatePreset : uint8_t {
  CLIMATE_PRESET_NONE = 0,
  CLIMATE_PRESET_HOME = 1,
  CLIMATE_PRESET_AWAY = 2,
  CLIMATE_PRESET_BOOST = 3,
  CLIMATE_PRESET_COMFORT = 4,
  CLIMATE_PRESET_ECO = 5,
  CLIMATE_PRESET_SLEEP = 6,
  CLIMATE_PRESET_ACTIVITY = 7,
};
enum ClimateAction : uint8_t {
  CLIMATE_ACTION_OFF = 0,
  CLIMATE_ACTION_COOLING = 2,
  CLIMATE_ACTION_HEATING = 3,
  CLIMATE_ACTION_IDLE = 4,
  CLIMATE_ACTION_DRYING = 5,
  CLIMATE_ACTION_FAN = 6,
};

static constexpr uint32_t CLIMATE_SUPPORTS_CURRENT_TEMPERATURE = 1 << 0;
static constexpr uint32_t CLIMATE_SUPPORTS_ACTION = 1 << 1;

using ClimateModeMask = std::set<ClimateMode>;
using ClimateSwingModeMask = std::set<ClimateSwingMode>;
using ClimatePresetMask = std::set<ClimatePreset>;

class ClimateTraits {
 public:
  void add_feature_flags(uint32_t f) { flags_ |= f; }
  void set_supported_modes(ClimateModeMask m) { modes_ = m; }
  void add_supported_mode(ClimateMode m) { modes_.insert(m); }
  void add_supported_fan_mode(ClimateFanMode m) { fan_modes_.insert(m); }
  void set_supported_swing_modes(ClimateSwingModeMask m) { swing_modes_ = m; }
  void add_supported_swing_mode(ClimateSwingMode m) { swing_modes_.insert(m); }
  void set_supported_presets(ClimatePresetMask p) { presets_ = p; }
  void add_supported_preset(ClimatePreset p) { presets_.insert(p); }
  void set_visual_min_temperature(float t) { min_t_ = t; }
  void set_visual_max_temperature(float t) { max_t_ = t; }
  void set_visual_temperature_step(float s) { step_t_ = s; }
  float get_visual_min_temperature() const { return min_t_; }
  float get_visual_max_temperature() const { return max_t_; }
  float get_visual_temperature_step() const { return step_t_; }
 private:
  uint32_t flags_{0};
  ClimateModeMask modes_;
  std::set<ClimateFanMode> fan_modes_;
  ClimateSwingModeMask swing_modes_;
  ClimatePresetMask presets_;
  float min_t_{16.0f};
  float max_t_{32.0f};
  float step_t_{0.5f};
};

class ClimateCall {
 public:
  optional<ClimateMode> mode_;
  optional<ClimateFanMode> fan_mode_;
  optional<ClimateSwingMode> swing_mode_;
  optional<ClimatePreset> preset_;
  optional<float> target_temperature_;
  std::string custom_fan_mode_;
  std::string custom_preset_;
  optional<ClimateMode> get_mode() const { return mode_; }
  optional<ClimateFanMode> get_fan_mode() const { return fan_mode_; }
  optional<ClimateSwingMode> get_swing_mode() const { return swing_mode_; }
  optional<ClimatePreset> get_preset() const { return preset_; }
  optional<float> get_target_temperature() const { return target_temperature_; }
  bool has_custom_fan_mode() const { return !custom_fan_mode_.empty(); }
  const std::string &get_custom_fan_mode() const { return custom_fan_mode_; }
  bool has_custom_preset() const { return !custom_preset_.empty(); }
  const std::string &get_custom_preset() const { return custom_preset_; }
};

class Climate {
 public:
  virtual ~Climate() = default;
  ClimateMode mode{CLIMATE_MODE_OFF};
  optional<ClimateFanMode> fan_mode{};
  ClimateSwingMode swing_mode{CLIMATE_SWING_OFF};
  optional<ClimatePreset> preset{};
  ClimateAction action{CLIMATE_ACTION_IDLE};
  float target_temperature{NAN};
  float current_temperature{NAN};
  int publish_count{0};

  virtual ClimateTraits traits() = 0;
  ClimateTraits get_traits() { return this->traits(); }
  virtual void control(const ClimateCall &call) = 0;
  void publish_state() { publish_count++; }
  void dump_traits_(const char *tag) { (void)tag; }

  void set_supported_custom_presets(const std::vector<const char *> &p) { supported_custom_presets_ = p; }
  void set_supported_custom_fan_modes(const std::vector<const char *> &m) { supported_custom_fan_modes_ = m; }

  bool has_custom_fan_mode() const { return custom_fan_mode_ != nullptr; }
  std::string get_custom_fan_mode() const { return custom_fan_mode_ ? custom_fan_mode_ : ""; }
  void set_custom_fan_mode_(const char *m) { custom_fan_mode_ = m; fan_mode.reset(); }
  void set_custom_fan_mode_(const std::string &m) {
    for (const char *s : supported_custom_fan_modes_) {
      if (m == s) { custom_fan_mode_ = s; fan_mode.reset(); return; }
    }
    custom_fan_mode_ = nullptr;
  }
  void clear_custom_fan_mode_() { custom_fan_mode_ = nullptr; }

  bool has_custom_preset() const { return custom_preset_ != nullptr; }
  std::string get_custom_preset() const { return custom_preset_ ? custom_preset_ : ""; }
  void set_custom_preset_(const char *p) { custom_preset_ = p; preset.reset(); }
  void clear_custom_preset_() { custom_preset_ = nullptr; }

 protected:
  const char *custom_fan_mode_{nullptr};
  const char *custom_preset_{nullptr};
  std::vector<const char *> supported_custom_presets_;
  std::vector<const char *> supported_custom_fan_modes_;
};

}  // namespace esphome::climate
