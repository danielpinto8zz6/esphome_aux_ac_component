#include "components/aux_ac/aux_ac.h"
#include "components/aux_ac/automation.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

using namespace esphome;
using namespace esphome::aux_ac;

static uint16_t calc_crc16(const std::vector<uint8_t> &buf) {
  uint32_t crc = 0;
  size_t i = 0;
  for (; i + 1 < buf.size(); i += 2) {
    crc += (static_cast<uint32_t>(buf[i]) << 8) | buf[i + 1];
  }
  if (i < buf.size()) {
    crc += static_cast<uint32_t>(buf[i]) << 8;
  }
  while (crc >> 16) {
    crc = (crc >> 16) + (crc & 0xFFFF);
  }
  return static_cast<uint16_t>((~crc) & 0xFFFF);
}

static void push_frame(uart::UARTComponent &u, uint8_t ptype, const std::vector<uint8_t> &body) {
  std::vector<uint8_t> frame = {0xBB, 0x00, ptype, 0x00, 0x00, 0x00, static_cast<uint8_t>(body.size()), 0x00};
  frame.insert(frame.end(), body.begin(), body.end());
  uint16_t crc = calc_crc16(frame);
  frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  frame.push_back(static_cast<uint8_t>(crc & 0xFF));
  for (uint8_t b : frame) {
    u.rx_buf.push_back(b);
  }
}

static std::vector<uint8_t> make_small_body(uint8_t temp_int = 22, uint8_t temp_frac = 0,
                                            uint8_t mode = AC_MODE_COOL, uint8_t power = AC_POWER_ON,
                                            uint8_t display = AC_DISPLAY_ON) {
  std::vector<uint8_t> small(15, 0);
  small[0] = 0x01;
  small[1] = AC_CMD_STATUS_SMALL;
  small[2] = static_cast<uint8_t>(((temp_int - 8) << 3) | AC_LOUVERV_OFF);
  small[3] = AC_LOUVERH_OFF_ALTERNATIVE;
  small[4] = (temp_frac >= 5) ? AC_TEMP_TARGET_FRAC_PART_MASK : 0;
  small[5] = AC_FANSPEED_AUTO;
  small[7] = mode;
  small[10] = power;
  small[12] = display;
  small[14] = temp_frac;
  return small;
}

static std::vector<uint8_t> make_big_body(uint8_t cmd = AC_CMD_STATUS_BIG, int16_t indoor_c = 24,
                                          int16_t outdoor_c = 15, uint8_t inv_power = 40,
                                          bool is_inverter = true) {
  std::vector<uint8_t> big(24, 0);
  big[0] = 0x01;
  big[1] = cmd;
  big[2] = is_inverter ? 0x20 : 0x00;
  big[7] = static_cast<uint8_t>(indoor_c + 0x20);
  big[12] = static_cast<uint8_t>(outdoor_c + 0x20);
  big[16] = inv_power;
  return big;
}

static void test_packet_validation_and_bounds() {
  g_mock_millis = 1000;
  uart::UARTComponent u;
  sensor::Sensor outdoor;
  AirCon ac;
  ac.set_uart_parent(&u);
  ac.set_outdoor_temperature_sensor(&outdoor);
  ac.initAC();
  ac.setup();

  // Oversized body_length must be rejected immediately without OOB
  for (uint8_t b : std::vector<uint8_t>{0xBB, 0x00, 0x07, 0x00, 0x00, 0x00, 250, 0x00, 0x11, 0x22}) {
    u.rx_buf.push_back(b);
  }
  for (int i = 0; i < 6; i++) ac.loop();
  assert(!ac.get_has_connection());

  // Truncated small status body with valid CRC must not OOB read
  push_frame(u, AC_PTYPE_INFO, {0x01, AC_CMD_STATUS_SMALL});
  for (int i = 0; i < 6; i++) ac.loop();

  // Raw outdoor temperature 0xFF (223C) must not overflow int8_t
  auto big = make_big_body();
  big[12] = 0xFF;
  push_frame(u, AC_PTYPE_INFO, big);
  for (int i = 0; i < 6; i++) ac.loop();
  assert(outdoor.state == 223.0f);

  // Full 0x20..0x2F periodic frame (e.g., 0x25) is parsed as big status
  auto periodic = make_big_body(0x25, 21, 12, 55);
  push_frame(u, AC_PTYPE_INFO, periodic);
  for (int i = 0; i < 6; i++) ac.loop();
  assert(outdoor.state == 12.0f);

  // sendTestPacket rejects frames shorter than AC_HEADER_SIZE
  push_frame(u, AC_PTYPE_PING, {});
  for (int i = 0; i < 4; i++) ac.loop();
  assert(!ac.sendTestPacket({0xBB, 0x00, 0x01}));
}

static void test_ping_isolation_nonblocking_and_periodic_tolerance() {
  g_mock_millis = 1000;
  uart::UARTComponent u;
  AirCon ac;
  ac.set_uart_parent(&u);
  ac.initAC();
  ac.setup();

  push_frame(u, AC_PTYPE_PING, {});
  for (int i = 0; i < 6; i++) ac.loop();
  assert(u.flush_count == 0);
  assert(ac.get_has_connection());
  assert(ac.hasSequence());
  u.tx_buf.clear();

  // Unsolicited periodic packet while waiting on small status must not abort sequence
  push_frame(u, AC_PTYPE_INFO, make_big_body(AC_CMD_STATUS_PERIODIC));
  for (int i = 0; i < 4; i++) ac.loop();
  assert(ac.hasSequence());

  // Ping arriving mid-sequence replies with ping without clobbering sequence
  push_frame(u, AC_PTYPE_PING, {});
  for (int i = 0; i < 4; i++) ac.loop();
  assert(u.tx_buf.size() == 18 && u.tx_buf[2] == AC_PTYPE_PING);
  assert(ac.hasSequence());
}

static void test_transaction_isolation_and_command_coalescing() {
  g_mock_millis = 1000;
  uart::UARTComponent u;
  AirCon ac;
  ac.set_uart_parent(&u);
  ac.initAC();
  ac.setup();

  // Connect (queues startup group 1)
  push_frame(u, AC_PTYPE_PING, {});
  for (int i = 0; i < 6; i++) ac.loop();
  u.tx_buf.clear();

  // Queue rapid user commands behind startup group -> should coalesce into 1 SET_PARAMS
  climate::ClimateCall c1, c2;
  c1.mode_ = climate::CLIMATE_MODE_COOL;
  c1.target_temperature_ = 22.3f;
  c2.target_temperature_ = 25.5f;
  ac.control(c1);
  ac.control(c2);
  assert(ac.displayOffSequence());

  // Let startup group time out -> user command group must survive!
  g_mock_millis += 700;
  ac.loop();
  assert(ac.hasSequence());

  // Execute the surviving coalesced user command group
  int set_params_count = 0;
  uint8_t temp_int = 0, temp_frac = 0, disp = 0xFF;
  for (int iter = 0; iter < 150; iter++) {
    ac.loop();
    if (u.tx_buf.size() >= 10 && u.tx_buf[2] == AC_PTYPE_CMD) {
      uint8_t cmd = u.tx_buf[8];
      if (cmd == AC_CMD_STATUS_SMALL) {
        push_frame(u, AC_PTYPE_INFO, make_small_body());
      } else if (cmd == AC_CMD_SET_PARAMS) {
        set_params_count++;
        temp_int = ((u.tx_buf[10] & AC_TEMP_TARGET_INT_PART_MASK) >> 3) + 8;
        temp_frac = u.tx_buf[22];
        disp = u.tx_buf[20] & AC_DISPLAY_MASK;
        push_frame(u, AC_PTYPE_INFO, {0x01, AC_CMD_SET_PARAMS,
                                      u.tx_buf[u.tx_buf.size() - 2],
                                      u.tx_buf[u.tx_buf.size() - 1]});
      }
      u.tx_buf.clear();
    }
  }
  assert(set_params_count == 1);
  assert(temp_int == 25 && temp_frac == 5);
  assert(disp == AC_DISPLAY_OFF);
  assert(!ac.hasSequence());
}

static void test_disconnect_rollover_and_connectivity_sensor() {
  g_mock_millis = 0;  // Rollover boundary!
  uart::UARTComponent u;
  binary_sensor::BinarySensor conn;
  AirCon ac;
  ac.set_uart_parent(&u);
  ac.set_connection_state_sensor(&conn);
  ac.set_connection_timeout(15000);
  ac.initAC();
  ac.setup();
  assert(conn.has_state() && conn.state == false);

  push_frame(u, AC_PTYPE_PING, {});
  for (int i = 0; i < 6; i++) ac.loop();
  assert(ac.get_has_connection());
  assert(conn.state == true);

  // Step started at millis() == 0 times out properly
  g_mock_millis = 600;
  ac.loop();
  assert(!ac.hasSequence());

  // Connection drops after custom 15s timeout
  g_mock_millis = 16000;
  ac.loop();
  assert(!ac.get_has_connection());
  assert(conn.state == false);
}

static void test_control_optimistic_boot_spikes_and_dedup() {
  g_mock_millis = 1000;
  uart::UARTComponent u;
  sensor::Sensor indoor, inv_pwr;
  AirCon ac;
  ac.set_uart_parent(&u);
  ac.set_indoor_temperature_sensor(&indoor);
  ac.set_inverter_power_sensor(&inv_pwr);
  ac.set_custom_fan_modes({Constants::TURBO, Constants::MUTE});
  ac.initAC();
  ac.setup();

  // Timeout clamping
  ac.set_packet_timeout(999);
  assert(ac.get_packet_timeout() == 600);
  ac.set_packet_timeout(10);
  assert(ac.get_packet_timeout() == 150);

  // Small status before big status: no 0C boot spike, SLEEP not clobbered by MILDEW
  auto small = make_small_body(22, 0, AC_MODE_FAN | AC_SLEEP_ON, AC_POWER_ON, AC_DISPLAY_ON | AC_MILDEW_ON);
  small[6] = AC_FANTURBO_ON;
  push_frame(u, AC_PTYPE_INFO, small);
  for (int i = 0; i < 4; i++) ac.loop();
  assert(std::isnan(ac.current_temperature));
  assert(indoor.publish_count == 0);
  assert(ac.preset == climate::CLIMATE_PRESET_SLEEP);

  // Big status publishes once; changing only inverter_power does NOT republish Climate
  push_frame(u, AC_PTYPE_INFO, make_big_body(AC_CMD_STATUS_BIG, 24, 15, 30));
  for (int i = 0; i < 4; i++) ac.loop();
  int climate_pubs = ac.publish_count;
  assert(indoor.publish_count == 1);
  assert(inv_pwr.publish_count == 1);

  push_frame(u, AC_PTYPE_INFO, make_big_body(AC_CMD_STATUS_BIG, 24, 15, 35));
  for (int i = 0; i < 4; i++) ac.loop();
  assert(ac.publish_count == climate_pubs);
  assert(inv_pwr.publish_count == 2);

  // Connect and test simultaneous FAN -> COOL + temp + standard fan clearing custom TURBO
  push_frame(u, AC_PTYPE_PING, {});
  for (int i = 0; i < 4; i++) ac.loop();

  ac.set_optimistic(false);
  climate::ClimateCall c_pess;
  c_pess.mode_ = climate::CLIMATE_MODE_COOL;
  ac.control(c_pess);
  assert(ac.mode == climate::CLIMATE_MODE_FAN_ONLY);

  ac.set_optimistic(true);
  climate::ClimateCall c_opt;
  c_opt.mode_ = climate::CLIMATE_MODE_COOL;
  c_opt.target_temperature_ = 23.5f;
  c_opt.fan_mode_ = climate::CLIMATE_FAN_LOW;
  ac.control(c_opt);
  assert(ac.mode == climate::CLIMATE_MODE_COOL);
  assert(ac.target_temperature == 23.5f);
  assert(!ac.has_custom_fan_mode() && ac.fan_mode == climate::CLIMATE_FAN_LOW);
}

#if defined(USE_SWITCH) && defined(USE_SELECT) && defined(USE_NUMBER)
static void test_native_platforms() {
  g_mock_millis = 1000;
  uart::UARTComponent u;
  AirCon ac;
  ac.set_uart_parent(&u);
  ac.initAC();

  AirConDisplaySwitch sw_disp(&ac);
  AirConPowerLimitSwitch sw_pl(&ac);
  AirConHealthSwitch sw_health(&ac);
  AirConAntifungusSwitch sw_af(&ac);
  AirConCleanSwitch sw_clean(&ac);
  AirConVLouverSelect sel_vl(&ac);
  AirConPowerLimitNumber num_pl(&ac);

  ac.set_display_switch(&sw_disp);
  ac.set_power_limit_switch(&sw_pl);
  ac.set_health_switch(&sw_health);
  ac.set_antifungus_switch(&sw_af);
  ac.set_clean_switch(&sw_clean);
  ac.set_vlouver_select(&sel_vl);
  ac.set_power_limit_number(&num_pl);
  ac.setup();
  ac.dump_config();

  push_frame(u, AC_PTYPE_PING, {});
  for (int i = 0; i < 4; i++) ac.loop();
  push_frame(u, AC_PTYPE_INFO, make_big_body());
  for (int i = 0; i < 4; i++) ac.loop();

  auto small = make_small_body();
  small[2] = static_cast<uint8_t>(((22 - 8) << 3) | AC_LOUVERV_SWING_MIDDLE);
  small[10] = AC_POWER_ON | AC_HEALTH_ON;
  small[12] = AC_DISPLAY_ON | AC_MILDEW_ON;
  small[13] = AC_POWLIMSTAT_ON | 65;
  push_frame(u, AC_PTYPE_INFO, small);
  for (int i = 0; i < 4; i++) ac.loop();

  assert(sw_disp.state == true);
  assert(sw_pl.state == true);
  assert(sw_health.state == true);
  assert(sw_af.state == true);
  assert(sw_clean.state == false);
  assert(sel_vl.active_index().has_value() && *sel_vl.active_index() == AC_VLOUVER_FRONTEND_MIDDLE);
  assert(num_pl.has_state() && num_pl.state == 65.0f);

  sw_disp.turn_off();
  assert(sw_disp.state == false);
  sel_vl.trigger_control(AC_VLOUVER_FRONTEND_TOP);
  assert(*sel_vl.active_index() == AC_VLOUVER_FRONTEND_TOP);
  num_pl.trigger_control(50.0f);
  assert(num_pl.state == 50.0f);
}
#endif

static void test_set_params_retry_on_timeout() {
  g_mock_millis = 1000;
  uart::UARTComponent u;
  AirCon ac;
  ac.set_uart_parent(&u);
  ac.initAC();
  ac.setup();

  // Connect and drain startupSequence
  push_frame(u, AC_PTYPE_PING, {});
  for (int i = 0; i < 6; i++) ac.loop();
  g_mock_millis += 700;
  ac.loop();  // drop startupSequence cleanly
  assert(!ac.hasSequence());
  u.tx_buf.clear();

  // Case 1: First SET_PARAMS gets no ACK (timeout), 2nd attempt gets ACK -> succeeds on retry
  assert(ac.displayOffSequence());
  int set_params_attempts = 0;
  for (int iter = 0; iter < 200; iter++) {
    ac.loop();
    if (u.tx_buf.size() >= 10 && u.tx_buf[2] == AC_PTYPE_CMD) {
      uint8_t cmd = u.tx_buf[8];
      if (cmd == AC_CMD_STATUS_SMALL) {
        push_frame(u, AC_PTYPE_INFO, make_small_body());
      } else if (cmd == AC_CMD_SET_PARAMS) {
        set_params_attempts++;
        if (set_params_attempts == 1) {
          // Simulate dropped ACK on 1st attempt: let control step start, then exceed timeout
          ac.loop();
          g_mock_millis += 700;
        } else {
          // 2nd attempt succeeds with matching CRC ACK
          push_frame(u, AC_PTYPE_INFO, {0x01, AC_CMD_SET_PARAMS,
                                        u.tx_buf[u.tx_buf.size() - 2],
                                        u.tx_buf[u.tx_buf.size() - 1]});
        }
      }
      u.tx_buf.clear();
    }
  }
  assert(set_params_attempts == 2);
  assert(!ac.hasSequence());

  // Case 2: Both SET_PARAMS attempts time out -> stops after 2 total attempts (no infinite retry)
  assert(ac.displayOnSequence());
  int fail_attempts = 0;
  for (int iter = 0; iter < 200; iter++) {
    ac.loop();
    if (u.tx_buf.size() >= 10 && u.tx_buf[2] == AC_PTYPE_CMD) {
      uint8_t cmd = u.tx_buf[8];
      if (cmd == AC_CMD_STATUS_SMALL) {
        push_frame(u, AC_PTYPE_INFO, make_small_body());
      } else if (cmd == AC_CMD_SET_PARAMS) {
        fail_attempts++;
        ac.loop();
        g_mock_millis += 700;  // always time out
      }
      u.tx_buf.clear();
    }
  }
  assert(fail_attempts == 2);
  assert(!ac.hasSequence());

  // Case 3: SET_PARAMS ACK succeeds, only final post-status times out -> must NOT resend SET_PARAMS
  assert(ac.displayOffSequence());
  int post_status_attempts = 0;
  int small_replies = 0;
  for (int iter = 0; iter < 200; iter++) {
    ac.loop();
    if (u.tx_buf.size() >= 10 && u.tx_buf[2] == AC_PTYPE_CMD) {
      uint8_t cmd = u.tx_buf[8];
      if (cmd == AC_CMD_STATUS_SMALL) {
        small_replies++;
        if (small_replies == 1) {
          push_frame(u, AC_PTYPE_INFO, make_small_body());
        } else {
          // Final status after ACK times out
          ac.loop();
          g_mock_millis += 700;
        }
      } else if (cmd == AC_CMD_SET_PARAMS) {
        post_status_attempts++;
        push_frame(u, AC_PTYPE_INFO, {0x01, AC_CMD_SET_PARAMS,
                                      u.tx_buf[u.tx_buf.size() - 2],
                                      u.tx_buf[u.tx_buf.size() - 1]});
      }
      u.tx_buf.clear();
    }
  }
  assert(post_status_attempts == 1);
  assert(!ac.hasSequence());
}

int main() {
  test_packet_validation_and_bounds();
  test_ping_isolation_nonblocking_and_periodic_tolerance();
  test_transaction_isolation_and_command_coalescing();
  test_disconnect_rollover_and_connectivity_sensor();
  test_control_optimistic_boot_spikes_and_dedup();
  test_set_params_retry_on_timeout();
#if defined(USE_SWITCH) && defined(USE_SELECT) && defined(USE_NUMBER)
  test_native_platforms();
#endif
  std::cout << "All aux_ac unit tests passed!\n";
  return 0;
}
