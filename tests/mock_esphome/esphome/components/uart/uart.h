#pragma once
#include "esphome/core/component.h"
namespace esphome::uart {
enum UARTParityOptions {
  UART_CONFIG_PARITY_NONE = 0,
  UART_CONFIG_PARITY_EVEN = 1,
  UART_CONFIG_PARITY_ODD = 2,
};
class UARTComponent {
 public:
  std::deque<uint8_t> rx_buf;
  std::vector<uint8_t> tx_buf;
  int flush_count = 0;
  int available() { return static_cast<int>(rx_buf.size()); }
  bool peek_byte(uint8_t *data) {
    if (rx_buf.empty()) return false;
    *data = rx_buf.front();
    return true;
  }
  bool read_byte(uint8_t *data) {
    if (rx_buf.empty()) return false;
    *data = rx_buf.front();
    rx_buf.pop_front();
    return true;
  }
  void write_array(const uint8_t *data, size_t len) {
    tx_buf.insert(tx_buf.end(), data, data + len);
  }
  void flush() { flush_count++; }
};
class UARTDevice {
 public:
  UARTDevice() = default;
  explicit UARTDevice(UARTComponent *parent) : parent_(parent) {}
  void set_uart_parent(UARTComponent *parent) { this->parent_ = parent; }
  void write_array(const uint8_t *data, size_t len) { this->parent_->write_array(data, len); }
  bool read_byte(uint8_t *data) { return this->parent_->read_byte(data); }
  bool peek_byte(uint8_t *data) { return this->parent_->peek_byte(data); }
  int available() { return this->parent_->available(); }
  void flush() { this->parent_->flush(); }
  int read() { uint8_t d; return this->read_byte(&d) ? d : -1; }
  int peek() { uint8_t d; return this->peek_byte(&d) ? d : -1; }
  void check_uart_settings(uint32_t baud_rate, uint8_t stop_bits = 1,
                           UARTParityOptions parity = UART_CONFIG_PARITY_NONE, uint8_t data_bits = 8) {
    (void)baud_rate; (void)stop_bits; (void)parity; (void)data_bits;
  }
 protected:
  UARTComponent *parent_{nullptr};
};
}  // namespace esphome::uart
