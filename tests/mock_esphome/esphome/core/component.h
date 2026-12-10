#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <deque>
#include <functional>
#include <optional>
#include <initializer_list>
#include <algorithm>
#include <type_traits>

inline uint32_t g_mock_millis = 1000;
inline uint32_t millis() { return g_mock_millis; }

#define ESPHOME_LOG_LEVEL_NONE 0
#define ESPHOME_LOG_LEVEL_ERROR 1
#define ESPHOME_LOG_LEVEL_WARN 2
#define ESPHOME_LOG_LEVEL_INFO 3
#define ESPHOME_LOG_LEVEL_CONFIG 4
#define ESPHOME_LOG_LEVEL_DEBUG 5
#define ESPHOME_LOG_LEVEL_VERBOSE 6
#define ESPHOME_LOG_LEVEL_VERY_VERBOSE 7

#ifndef ESPHOME_LOG_LEVEL
#define ESPHOME_LOG_LEVEL ESPHOME_LOG_LEVEL_VERY_VERBOSE
#endif

#define TRUEFALSE(x) ((x) ? "TRUE" : "FALSE")
#define YESNO(x) ((x) ? "YES" : "NO")
#define LOG_STR_LITERAL(s) (s)

inline void esp_log_vprintf_(int level, const char *tag, int line, const char *format, va_list args) {
  (void)level; (void)tag; (void)line; (void)format; (void)args;
}
inline void esp_log_printf_(int level, const char *tag, int line, const char *format, ...) __attribute__((format(printf, 4, 5)));
inline void esp_log_printf_(int level, const char *tag, int line, const char *format, ...) {
  (void)level; (void)tag; (void)line; (void)format;
}

#define ESP_LOGE(tag, ...) esp_log_printf_(ESPHOME_LOG_LEVEL_ERROR, tag, __LINE__, __VA_ARGS__)
#define ESP_LOGW(tag, ...) esp_log_printf_(ESPHOME_LOG_LEVEL_WARN, tag, __LINE__, __VA_ARGS__)
#define ESP_LOGI(tag, ...) esp_log_printf_(ESPHOME_LOG_LEVEL_INFO, tag, __LINE__, __VA_ARGS__)
#define ESP_LOGCONFIG(tag, ...) esp_log_printf_(ESPHOME_LOG_LEVEL_CONFIG, tag, __LINE__, __VA_ARGS__)
#define ESP_LOGD(tag, ...) esp_log_printf_(ESPHOME_LOG_LEVEL_DEBUG, tag, __LINE__, __VA_ARGS__)
#define ESP_LOGV(tag, ...) esp_log_printf_(ESPHOME_LOG_LEVEL_VERBOSE, tag, __LINE__, __VA_ARGS__)
#define ESP_LOGVV(tag, ...) esp_log_printf_(ESPHOME_LOG_LEVEL_VERY_VERBOSE, tag, __LINE__, __VA_ARGS__)

namespace esphome {
template<typename T> using optional = std::optional<T>;
namespace setup_priority {
static constexpr float DATA = 600.0f;
}
class Component {
 public:
  virtual ~Component() = default;
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return setup_priority::DATA; }
};
}  // namespace esphome
