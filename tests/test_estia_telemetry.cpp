#include "esphome/components/toshiba_ab/automation.h"
#include "esphome/components/toshiba_ab/toshiba_ab.h"
#include "esphome/core/application.h"
#include "esphome/components/host/preferences.h"
#include "esphome/components/template/number/template_number.h"
#include <cassert>
#include <array>
#include <cmath>
#include <iostream>

using namespace esphome;
using namespace esphome::toshiba_ab;

struct TestEstia : ToshibaAbClimate {
  using ToshibaAbClimate::publish_estia_telemetry_;
  // The host runner enables access to internal queues to verify exact wire commands.
  std::vector<uint8_t> pop_command() {
    assert(!raw_write_queue_.empty());
    auto command = raw_write_queue_.front();
    raw_write_queue_.pop();
    DataFrame decoded{};
    decoded.set_estia(true);
    decoded.set_estia_len(command[3]);
    std::copy(command.begin() + 2, command.end(), decoded.raw);
    assert(decoded.validate_estia_crc());
    return command;
  }
  bool commands_empty() const { return raw_write_queue_.empty(); }
};

struct RecordingUart : uart::UARTComponent {
  size_t transmitted{0};
  std::vector<std::vector<uint8_t>> writes;
  std::vector<uint8_t> rx;
  size_t rx_offset{0};
  void write_array(const uint8_t *data, size_t len) override {
    transmitted += len;
    writes.emplace_back(data, data + len);
  }
  bool peek_byte(uint8_t *data) override {
    if (!available()) return false;
    *data = rx[rx_offset];
    return true;
  }
  bool read_array(uint8_t *data, size_t len) override {
    if (len > available()) return false;
    std::copy_n(rx.begin() + rx_offset, len, data);
    rx_offset += len;
    return true;
  }
  size_t available() override { return rx.size() - rx_offset; }
  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS; }
  void check_logger_conflict() override {}
};

static DataFrame frame(uint8_t type, uint16_t dtype, size_t payload_end) {
  DataFrame f{};
  f.set_estia(true);
  f.set_estia_len(payload_end - 2);
  f.raw[0] = type;
  f.raw[1] = payload_end - 2;
  f.raw[7] = dtype >> 8;
  f.raw[8] = dtype;
  return f;
}
static void near(float actual, float expected) {
  if (!(std::fabs(actual - expected) < 0.001f)) {
    std::cerr << "Expected " << expected << ", got " << actual << "\n";
    std::abort();
  }
}

static void acknowledge(TestEstia &unit, uint16_t dtype) {
  auto ack = frame(0x18, 0x00A1, 11);
  ack.raw[3] = 0x08;
  ack.raw[5] = 0x00; ack.raw[6] = 0x40;
  ack.raw[9] = dtype >> 8; ack.raw[10] = dtype;
  const auto crc = ack.calculate_estia_crc();
  ack.raw[11] = crc >> 8; ack.raw[12] = crc;
  assert(unit.receive_data_frame(&ack));
}

static void control_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::A0);
  ToshibaAbEstiaZoneClimate zone(&unit, 2);
  unit.set_zone2_climate(&zone);  // Zone 2 must also work without a Zone 1 entity.
  zone.mode = climate::CLIMATE_MODE_HEAT;
  zone.set_visual_min_temperature_override(20);
  zone.set_visual_max_temperature_override(40);
  for (float target : {7.0f, 18.5f, 40.0f, 65.0f}) {
    zone.make_call().set_target_temperature(target).perform();
    auto command = unit.pop_command();
    assert(command[9] == 0x03 && command[10] == 0xC1);
    assert(command[11] == 0x04 && command[12] == static_cast<uint8_t>((target + 16) * 2));
  }
  for (float target : {6.5f, 65.5f, NAN, INFINITY, -INFINITY})
    unit.send_estia_setpoint(target, climate::CLIMATE_MODE_HEAT, 2);
  assert(unit.commands_empty());
  unit.set_read_only(true);
  zone.make_call().set_mode(climate::CLIMATE_MODE_COOL).set_target_temperature(18).perform();
  assert(unit.commands_empty());
  unit.set_read_only(false);
  zone.make_call().set_mode(climate::CLIMATE_MODE_AUTO).set_target_temperature(35).perform();
  auto automatic = unit.pop_command();
  assert(automatic[10] == 0xC4 && automatic[12] == 1);
  assert(unit.commands_empty());  // No fixed target in Auto.
  acknowledge(unit, 0x03C4);
  unit.pop_command();  // shared heating mode
  zone.mode = climate::CLIMATE_MODE_AUTO;
  zone.make_call().set_target_temperature(35).perform();
  assert(unit.commands_empty());
  zone.make_call().set_mode(climate::CLIMATE_MODE_OFF).perform();
  auto off = unit.pop_command();
  assert(off[9] == 0 && off[10] == 0x41 && off[11] == 0x22);
  acknowledge(unit, 0x03C4);  // A late ACK cannot undo the newer Off request.
  assert(unit.commands_empty());
  zone.mode = climate::CLIMATE_MODE_OFF;
  zone.make_call().set_mode(climate::CLIMATE_MODE_COOL).perform();
  auto fixed = unit.pop_command();
  assert(fixed[10] == 0xC4 && fixed[12] == 0);
  acknowledge(unit, 0x03C4);
  auto cool = unit.pop_command();
  assert(cool[10] == 0xC0 && cool[11] == 0x01);
  acknowledge(unit, 0x03C0);
  auto on = unit.pop_command();
  assert(on[10] == 0x41 && on[11] == 0x23);
  assert(unit.commands_empty());
}

static uint8_t dn_checksum(const uint8_t *bytes, size_t size) {
  unsigned sum = 0;
  for (size_t i = 0; i < size; ++i) sum += bytes[i];
  return static_cast<uint8_t>(sum);
}

static void first_gen_cooling_setpoint_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::ESTIA);
  unit.set_remote_address(0x60);
  unit.set_master_address(0x70);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  ToshibaAbEstiaZoneClimate zone(&unit);
  unit.set_zone1_climate(&zone);
  zone.mode = climate::CLIMATE_MODE_COOL;
  zone.make_call().set_target_temperature(20).perform();
  assert(unit.write_queue_.size() == 1);
  const auto command = unit.write_queue_.front();
  // Physical auxiliary controller's accepted 20 C cooling command, including CRC.
  const uint8_t captured[] = {0x0F, 0x60, 0x70, 0xE0, 0x01, 0x23,
                              0x01, 0x48, 0x48, 0xA2, 0x48, 0x5E};
  if (!std::equal(std::begin(captured), std::end(captured), command.raw)) {
    std::cerr << "Cooling20 packet does not match accepted wall-controller capture\n";
    for (size_t i = 0; i < sizeof(captured); i++)
      std::cerr << std::hex << static_cast<unsigned>(command.raw[i]) << ':';
    std::cerr << '\n';
    std::abort();
  }
  unit.write_queue_.pop();
  auto expect_target = [&](float target, bool cooling, uint8_t remote = 0x60) {
    assert(unit.write_queue_.size() == 1);
    const auto next = unit.write_queue_.front();
    unit.write_queue_.pop();
    const uint8_t encoded = static_cast<uint8_t>(std::round((target + 16) * 2));
    std::vector<uint8_t> expected{0x0F, remote, 0x70, 0xE0, 0x01, 0x23,
                                static_cast<uint8_t>(cooling ? 0x01 : 0x02), encoded,
                                static_cast<uint8_t>(cooling ? encoded : 0x66), 0xA2, encoded};
    expected.push_back(dn_checksum(expected.data(), expected.size()));
    assert(std::equal(expected.begin(), expected.end(), next.raw));
  };
  for (uint8_t remote : {0x60, 0x61}) {
    unit.set_remote_address(remote);
    zone.mode = climate::CLIMATE_MODE_COOL;
    for (float target : {7.0f, 15.0f, 20.0f, 24.5f, 25.0f}) {
      zone.make_call().set_target_temperature(target).perform();
      expect_target(target, true, remote);
    }
    for (float target : {6.5f, 25.5f, NAN, INFINITY, -INFINITY})
      unit.send_estia_first_gen_zone1_setpoint(target, climate::CLIMATE_MODE_COOL);
    assert(unit.write_queue_.empty());
    zone.mode = climate::CLIMATE_MODE_HEAT;
    for (float target : {20.0f, 30.0f, 49.5f, 65.0f}) {
      zone.make_call().set_target_temperature(target).perform();
      expect_target(target, false, remote);
    }
    for (float target : {19.5f, 65.5f, NAN, INFINITY, -INFINITY})
      unit.send_estia_first_gen_zone1_setpoint(target);
    assert(unit.write_queue_.empty());
  }
  unit.set_remote_address(0x60);
  // The physical status retains the selected mode even with Zone 1 switched Off.
  for (auto selected_mode : {climate::CLIMATE_MODE_HEAT, climate::CLIMATE_MODE_COOL, climate::CLIMATE_MODE_AUTO}) {
    const bool cooling = selected_mode == climate::CLIMATE_MODE_COOL;
    const bool automatic = selected_mode == climate::CLIMATE_MODE_AUTO;
    DataFrame status{};
    status.set_tu2c(true);
    const uint8_t report[] = {0x15, 0x70, 0xFF, 0xE0, 0xA0, 0x31, 0x40, 0x00, 0x10,
                              0xA2, 0x60, 0x66, 0x00, 0x48, 0x00, 0x00, 0x00, 0x35};
    std::copy(std::begin(report), std::end(report), status.raw);
    status.raw[6] = cooling ? 0x20 : 0x40;
    status.raw[7] = automatic ? 0x04 : 0x00;
    status.raw[17] = dn_checksum(status.raw, 17);
    assert(unit.receive_data_frame(&status));
    assert(zone.mode == climate::CLIMATE_MODE_OFF);
    zone.make_call().set_target_temperature(cooling ? 15 : 30).perform();
    if (automatic) {
      assert(unit.write_queue_.empty());  // Off must not hide retained Auto.
      status.raw[6] |= 1;
      status.raw[17] = dn_checksum(status.raw, 17);
      assert(unit.receive_data_frame(&status));
      assert(zone.mode == climate::CLIMATE_MODE_AUTO);
      zone.make_call().set_target_temperature(30).perform();
      assert(unit.write_queue_.empty());  // Running Auto is also curve-controlled.
      status.raw[6] &= ~1;
      status.raw[17] = dn_checksum(status.raw, 17);
      assert(unit.receive_data_frame(&status));
    } else {
      expect_target(cooling ? 15 : 30, cooling);
    }
  }
  // An explicit or deferred mode takes precedence over the previous report.
  zone.make_call().set_mode(climate::CLIMATE_MODE_HEAT).set_target_temperature(30).perform();
  unit.write_queue_.pop();  // On; mode is deferred until an active status arrives.
  expect_target(30, false);
  zone.make_call().set_mode(climate::CLIMATE_MODE_COOL).perform();
  unit.write_queue_.pop();  // A replacement pending Cool request.
  zone.make_call().set_target_temperature(15).perform();
  expect_target(15, true);
  zone.make_call().set_mode(climate::CLIMATE_MODE_AUTO).set_target_temperature(35).perform();
  unit.write_queue_.pop();
  assert(unit.write_queue_.empty());  // No fixed target in weather compensation.
  unit.set_read_only(true);
  zone.make_call().set_mode(climate::CLIMATE_MODE_COOL).set_target_temperature(15).perform();
  assert(unit.write_queue_.empty());
  unit.set_read_only(false);
  unit.boot_millis_ = millis();
  unit.send_estia_first_gen_zone1_setpoint(15, climate::CLIMATE_MODE_COOL);
  assert(unit.write_queue_.empty());
}

static void dn_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::ESTIA);
  unit.set_remote_address(0x61);
  unit.set_master_address(0x70);
  ToshibaAbEstiaCurveShiftSelect curve(&unit);
  curve.traits.set_options({"-5", "-4", "-3", "-2", "-1", "0", "1", "2", "3", "4", "5"});
  unit.set_curve_shift_select(&curve);
  unit.boot_millis_ = millis();
  assert(!unit.read_estia_first_gen_dn(0x27, {})); // Boot guard.
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  auto pop = [&]() {
    assert(!unit.write_queue_.empty());
    auto f = unit.write_queue_.front(); unit.write_queue_.pop();
    assert(f.raw[f.size() - 1] == dn_checksum(f.raw, f.size() - 1));
    return f;
  };
  curve.control("-2");
  auto write = pop();
  assert(write.raw[0] == 0x0C && write.raw[1] == 0x61 && write.raw[2] == 0x70);
  assert(write.raw[3] == 0xE0 && write.raw[4] == 1 && write.raw[5] == 0x1C);
  assert(write.raw[6] == 0x27 && write.raw[7] == 0xFE);
  assert(!curve.has_state());
  unit.update_estia_dn_();
  auto read = pop();
  assert(read.raw[0] == 0x0D && read.raw[4] == 0x41 && read.raw[5] == 0x1A);
  assert(read.raw[6] == 0xF5 && read.raw[7] == 0x27 && read.raw[8] == 0);
  assert(!unit.read_estia_first_gen_dn(0x21, {}));
  DataFrame reply{};
  reply.set_tu2c(true);
  const uint8_t bytes[] = {0x0C, 0x70, 0x61, 0xE0, 0x80, 0x1A, 0x27, 0xFE, 0};
  std::copy(std::begin(bytes), std::end(bytes), reply.raw);
  auto receive = [&]() {
    reply.raw[8] = dn_checksum(reply.raw, 8);
    unit.process_received_data_estia_first_gen_(&reply);
  };
  receive(); assert(!curve.has_state()); // Query still queued, not transmitted.
  // Simulate dispatch independently of host UART timing.
  unit.estia_dn_sent_ = true; unit.estia_dn_sent_ms_ = millis();
  reply.raw[2] = 0x62; receive(); assert(!curve.has_state());
  reply.raw[2] = 0x61; reply.raw[1] = 0x71; receive(); assert(!curve.has_state());
  reply.raw[1] = 0x70; reply.raw[6] = 0x29; receive(); assert(!curve.has_state());
  reply.raw[6] = 0x27; reply.raw[3] = 0xC0; receive(); assert(!curve.has_state());
  reply.raw[3] = 0xE0; reply.raw[0] = 0x0B; receive(); assert(!curve.has_state());
  reply.raw[0] = 0x0C; reply.raw[8] = 0;
  unit.process_received_data_estia_first_gen_(&reply); assert(!curve.has_state());
  receive(); assert(curve.current_option() == "-2" && !unit.estia_dn_pending_);
  reply.raw[7] = 3; receive(); assert(curve.current_option() == "-2"); // Unsolicited.
  curve.control("6"); curve.control("254"); curve.control("bad"); unit.set_curve_shift(-6);
  assert(unit.write_queue_.empty());
  bool completed = false;
  assert(unit.read_estia_first_gen_dn(0x21, [&](bool ok, uint8_t value) {
    assert(ok && value == 45); completed = true;
  })); pop();
  unit.estia_dn_sent_ = true; unit.estia_dn_sent_ms_ = millis();
  reply.raw[6] = 0x21; reply.raw[7] = 45; receive(); assert(completed);
  bool timed_out = false;
  assert(unit.read_estia_first_gen_dn(0x28, [&](bool ok, uint8_t) { timed_out = !ok; })); pop();
  unit.estia_dn_sent_ = true; unit.estia_dn_sent_ms_ = millis() - 10000;
  unit.update_estia_dn_(); assert(timed_out && !unit.estia_dn_pending_);
  assert(unit.read_estia_first_gen_dn(0x27, {})); pop();
  unit.estia_dn_pending_ = false;
  unit.curve_shift_refresh_ = true; unit.update_estia_dn_(); pop();
  unit.estia_dn_sent_ = true; unit.estia_dn_sent_ms_ = millis();
  reply.raw[6] = 0x27; reply.raw[7] = 0xF6; receive();
  assert(curve.current_option() == "-2"); // Out-of-range response.
  unit.set_read_only(true);
  assert(!unit.read_estia_first_gen_dn(0x27, {}));
  assert(!unit.write_estia_first_gen_dn(0x27, 0));
  unit.set_read_only(false); unit.set_frame_format(FrameFormat::A0);
  assert(!unit.read_estia_first_gen_dn(0x27, {}));
  assert(!unit.write_estia_first_gen_dn(0x27, 0));
}

static void mark_bus_quiet(TestEstia &unit) {
  const uint32_t past = millis() - 1000;
  unit.last_received_frame_millis_ = past;
  unit.last_sent_frame_millis_ = past;
  unit.last_tu2c_received_frame_millis_ = past;
  unit.last_tu2c_sent_frame_millis_ = past;
}

static void dn_tick(TestEstia &unit) {
  mark_bus_quiet(unit);
  unit.loop();
}

static DataFrame r32_dn_reply(uint16_t code, uint8_t current, uint8_t maximum, uint8_t minimum,
                              uint8_t source = 0x40) {
  DataFrame reply{};
  reply.set_estia(true);
  reply.set_estia_len(0x0E);
  const uint8_t bytes[] = {0x18, 0x0E, 0x00, 0x08, 0x00, 0x00, source, 0x00, 0x14,
                           static_cast<uint8_t>(code >> 8), static_cast<uint8_t>(code),
                           current, maximum, minimum, 0x00, 0x00, 0x00, 0x00};
  std::copy(std::begin(bytes), std::end(bytes), reply.raw);
  const uint16_t crc = reply.calculate_estia_crc();
  reply.raw[16] = static_cast<uint8_t>(crc >> 8);
  reply.raw[17] = static_cast<uint8_t>(crc & 0xFF);
  return reply;
}

static void dn_set_crc(DataFrame &reply) {
  const uint16_t crc = reply.calculate_estia_crc();
  reply.raw[16] = static_cast<uint8_t>(crc >> 8);
  reply.raw[17] = static_cast<uint8_t>(crc & 0xFF);
}

static void receive_dn(TestEstia &unit, DataFrame frame) {
  assert(unit.receive_data_frame(&frame));
}

static size_t dn_write_frames(const RecordingUart &uart) {
  size_t count = 0;
  for (const auto &write : uart.writes) {
    if (write.size() == 16 && write[0] == 0xA0 && write[10] == 0x15) count++;
  }
  return count;
}

static void r32_dn_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::A0);
  unit.set_remote_address(0x40);
  unit.set_master_address(0x00);
  unit.boot_millis_ = millis();
  assert(!unit.read_estia_r32_dn(0x1A, {}));  // Boot guard.
  assert(!unit.write_estia_r32_dn(0x1A, 45));
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  assert(!unit.read_estia_r32_dn(0x1000, {}));

  bool read_ok = false;
  uint8_t current = 0, maximum = 0, minimum = 0;
  assert(unit.read_estia_r32_dn(0x1A, [&](bool ok, uint8_t cur, uint8_t max, uint8_t min) {
    read_ok = ok;
    current = cur;
    maximum = max;
    minimum = min;
  }));
  assert(!unit.read_estia_r32_dn(0x1B, {}));  // One outstanding query.
  auto read = unit.pop_command();
  const uint8_t expected_read[] = {0xA0, 0x00, 0x15, 0x0B, 0x00, 0x00, 0x40, 0x08, 0x00,
                                   0x00, 0x14, 0xF5, 0x00, 0x1A, 0x00, 0x56, 0x07};
  assert(std::equal(std::begin(expected_read), std::end(expected_read), read.begin()));

  auto reply = r32_dn_reply(0x1A, 0x2D, 0x41, 0x25);
  // A reply is accepted only after the request was transmitted and only when
  // source, destination and code all match.
  unit.receive_data_frame(&reply);
  assert(!read_ok && unit.estia_r32_dn_pending_);  // Still queued, not sent.
  unit.estia_r32_dn_sent_ = true;
  reply.raw[6] = 0x41;  // Wrong destination.
  dn_set_crc(reply);
  assert(unit.receive_data_frame(&reply));
  assert(!read_ok && unit.estia_r32_dn_pending_);
  reply.raw[6] = 0x40;
  reply.raw[3] = 0x07;  // Wrong source.
  dn_set_crc(reply);
  assert(unit.receive_data_frame(&reply));
  assert(!read_ok && unit.estia_r32_dn_pending_);
  reply = r32_dn_reply(0x1B, 0x2D, 0x41, 0x25);  // Wrong code.
  assert(unit.receive_data_frame(&reply));
  assert(!read_ok && unit.estia_r32_dn_pending_);
  reply = r32_dn_reply(0x1A, 0x2D, 0x41, 0x25);
  assert(unit.receive_data_frame(&reply));
  assert(read_ok && current == 0x2D && maximum == 0x41 && minimum == 0x25);
  assert(!unit.estia_r32_dn_pending_);

  // The ESP's configured A0 source is used for both read and write frames.
  unit.set_remote_address(0x41);
  assert(unit.read_estia_r32_dn(0x1A, {}));
  auto read41 = unit.pop_command();
  const uint8_t expected_read41[] = {0xA0, 0x00, 0x15, 0x0B, 0x00, 0x00, 0x41, 0x08, 0x00,
                                     0x00, 0x14, 0xF5, 0x00, 0x1A, 0x00, 0x1B, 0xFA};
  assert(std::equal(std::begin(expected_read41), std::end(expected_read41), read41.begin()));
  unit.estia_r32_dn_pending_ = false;
  unit.estia_r32_dn_request_.clear();
  unit.estia_r32_dn_callback_ = {};

  unit.set_remote_address(0x40);
  // Writable codes and their numeric domains are checked before any bus frame.
  assert(!unit.write_estia_r32_dn(0x14, 47));
  assert(!unit.write_estia_r32_dn(0x1A, 36));
  assert(!unit.write_estia_r32_dn(0x1A, 66));
  assert(!unit.write_estia_r32_dn(0x09, 39));
  assert(!unit.write_estia_r32_dn(0x20, 46));
  assert(!unit.write_estia_r32_dn(0x21, 39));
  assert(!unit.write_estia_r32_dn(0x22, 21));
  assert(!unit.write_estia_r32_dn(0x22, -41));
  assert(!unit.write_estia_r32_dn(0x25, 16));
  assert(!unit.write_estia_r32_dn(0x27, 6));
  assert(!unit.write_estia_r32_dn(0x27, -6));
  assert(!unit.write_estia_r32_dn(0x1A, 45, 20, 65));  // Wider than the manual domain.
  assert(!unit.write_estia_r32_dn(0x1A, 45, 37, 70));
  assert(unit.write_estia_r32_dn(0x1A, 45));
  assert(unit.write_estia_r32_dn(0x22, -40));
  assert(unit.write_estia_r32_dn(0x27, -5));
  assert(unit.write_estia_r32_dn(0x09, 40));
  assert(!unit.write_estia_r32_dn(0x25, 0));  // Queue is full.
  unit.cancel_estia_r32_dn_transaction_("test cleanup");
  assert(unit.estia_r32_dn_write_queue_.empty());

  unit.set_read_only(true);
  assert(!unit.write_estia_r32_dn(0x1A, 45));
  assert(!unit.read_estia_r32_dn(0x1A, {}));
  unit.set_read_only(false);

  // A read that never reached the wire still times out and releases its state.
  bool unsent_timeout = false;
  assert(unit.read_estia_r32_dn(0x21, [&](bool ok, uint8_t, uint8_t, uint8_t) {
    unsent_timeout = !ok;
  }));
  assert(unit.raw_write_queue_.size() == 1 && !unit.estia_r32_dn_sent_);
  unit.estia_r32_dn_queued_ms_ = millis() - ESTIA_DN_READ_TIMEOUT_MILLIS;
  unit.update_estia_dn_();
  assert(unsent_timeout && !unit.estia_r32_dn_pending_);
  assert(unit.commands_empty());  // The expired request must never reach the wire.

  bool timed_out = false;
  assert(unit.read_estia_r32_dn(0x21, [&](bool ok, uint8_t, uint8_t, uint8_t) { timed_out = !ok; }));
  unit.pop_command();
  unit.estia_r32_dn_sent_ = true;
  unit.estia_r32_dn_queued_ms_ = millis() - ESTIA_DN_READ_TIMEOUT_MILLIS;
  unit.update_estia_dn_();
  assert(timed_out && !unit.estia_r32_dn_pending_);

  // A pending write refuses public reads until the transaction completes.
  assert(unit.write_estia_r32_dn(0x1A, 45));
  assert(!unit.read_estia_r32_dn(0x1B, {}));
  unit.cancel_estia_r32_dn_transaction_("test cleanup");
}

static void r32_dn_write_checks() {
  RecordingUart uart;
  TestEstia unit;
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::A0);
  unit.set_remote_address(0x40);
  unit.set_master_address(0x00);
  unit.set_autonomous(false);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;

  EstiaR32DnWriteOutcome outcome{EstiaR32DnWriteResult::CANCELLED};
  int completions = 0;
  assert(unit.write_estia_r32_dn(0x1A, 45, [&](const EstiaR32DnWriteOutcome &value) {
    outcome = value;
    completions++;
  }));
  assert(unit.estia_r32_dn_write_queue_.size() == 1);
  assert(uart.writes.empty());

  dn_tick(unit);
  assert(uart.writes.size() == 1);
  const std::vector<uint8_t> expected_read = {0xA0, 0x00, 0x15, 0x0B, 0x00, 0x00, 0x40, 0x08, 0x00,
                                              0x00, 0x14, 0xF5, 0x00, 0x1A, 0x00, 0x56, 0x07};
  assert(uart.writes.back() == expected_read);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::RANGE_READ);

  // An ACK before the write has left the UART must not advance the transaction.
  acknowledge(unit, 0x0015);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::RANGE_READ);
  assert(completions == 0);

  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x41, 0x25));
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::AWAIT_TX);
  acknowledge(unit, 0x0015);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::AWAIT_TX);
  assert(uart.writes.size() == 1 && completions == 0);

  dn_tick(unit);
  assert(uart.writes.size() == 2);
  const std::vector<uint8_t> expected_write = {0xA0, 0x00, 0x11, 0x0A, 0x00, 0x00, 0x40, 0x08,
                                               0x00, 0x00, 0x15, 0x00, 0x1A, 0x2D, 0x76, 0x1C};
  assert(uart.writes.back() == expected_write);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::AWAIT_ACK);

  acknowledge(unit, 0x0015);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::READBACK);
  assert(uart.writes.size() == 2);
  dn_tick(unit);
  assert(uart.writes.size() == 3);
  assert(uart.writes.back() == expected_read);
  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x41, 0x25));
  assert(completions == 1);
  assert(outcome.result == EstiaR32DnWriteResult::OK);
  assert(outcome.raw_value == 0x2D && outcome.has_raw_value);
  assert(outcome.has_device_range && outcome.device_min == 37 && outcome.device_max == 65);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::IDLE);
  dn_tick(unit);
  assert(uart.writes.size() == 3);  // No duplicate write after completion.

  // A model-dependent device maximum (55) narrows the configured 37..65 range.
  completions = 0;
  assert(unit.write_estia_r32_dn(0x1A, 60, 37, 65, [&](const EstiaR32DnWriteOutcome &value) {
    outcome = value;
    completions++;
  }));
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x37, 0x25));  // cur 45, max 55, min 37.
  assert(completions == 1);
  assert(outcome.result == EstiaR32DnWriteResult::RANGE);
  assert(outcome.raw_value == 0x2D && outcome.has_raw_value);
  assert(outcome.device_min == 37 && outcome.device_max == 55);
  assert(dn_write_frames(uart) == 1);  // The rejected value never reached the bus.
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::IDLE);

  // A stale readback reports the observed value and is never rewritten.
  completions = 0;
  assert(unit.write_estia_r32_dn(0x21, 60, [&](const EstiaR32DnWriteOutcome &value) {
    outcome = value;
    completions++;
  }));
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x21, 0x34, 0x41, 0x28));  // cur 52, max 65, min 40.
  dn_tick(unit);
  acknowledge(unit, 0x0015);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x21, 0x34, 0x41, 0x28));
  assert(completions == 0);
  dn_tick(unit);
  unit.estia_r32_dn_queued_ms_ = millis() - ESTIA_DN_READ_TIMEOUT_MILLIS;
  unit.update_estia_dn_();  // A retry timeout must not erase the observed mismatch.
  assert(completions == 1);
  assert(outcome.result == EstiaR32DnWriteResult::READBACK_MISMATCH);
  assert(outcome.raw_value == 0x34 && outcome.has_raw_value);
  assert(dn_write_frames(uart) == 2);  // Only the initial DN1A and this DN21 write.
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::IDLE);

  // ACK timeout retries the write once, then fails without a queued duplicate.
  completions = 0;
  assert(unit.write_estia_r32_dn(0x25, 0, [&](const EstiaR32DnWriteOutcome &value) {
    outcome = value;
    completions++;
  }));
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x25, 0x03, 0x0F, 0x00));
  dn_tick(unit);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::AWAIT_ACK);
  const size_t writes_before_timeout = dn_write_frames(uart);
  unit.estia_r32_dn_write_sent_ms_ = millis() - TestEstia::ESTIA_R32_DN_WRITE_ACK_TIMEOUT_MILLIS;
  unit.update_estia_dn_();
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::AWAIT_TX);
  dn_tick(unit);
  assert(dn_write_frames(uart) == writes_before_timeout + 1);
  unit.estia_r32_dn_write_sent_ms_ = millis() - TestEstia::ESTIA_R32_DN_WRITE_ACK_TIMEOUT_MILLIS;
  unit.update_estia_dn_();
  assert(completions == 1 && outcome.result == EstiaR32DnWriteResult::TIMEOUT);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::IDLE);

  // An ACK that arrives after the ACK timeout but before the retry is sent
  // still belongs to the first transmission; read back without rewriting.
  completions = 0;
  assert(unit.write_estia_r32_dn(0x25, 0, [&](const EstiaR32DnWriteOutcome &value) {
    outcome = value;
    completions++;
  }));
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x25, 0x03, 0x0F, 0x00));
  dn_tick(unit);
  const size_t writes_before_late_ack = dn_write_frames(uart);
  unit.estia_r32_dn_write_sent_ms_ = millis() - TestEstia::ESTIA_R32_DN_WRITE_ACK_TIMEOUT_MILLIS;
  unit.update_estia_dn_();
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::AWAIT_TX);
  acknowledge(unit, 0x0015);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x25, 0x00, 0x0F, 0x00));
  assert(completions == 1 && outcome.result == EstiaR32DnWriteResult::OK);
  assert(dn_write_frames(uart) == writes_before_late_ack);

  // Signed DN27 fixtures use the manual's -5..5 range and two's complement.
  completions = 0;
  assert(unit.write_estia_r32_dn(0x27, -5, [&](const EstiaR32DnWriteOutcome &value) {
    outcome = value;
    completions++;
  }));
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x27, 0x00, 0x05, 0xFB));
  dn_tick(unit);
  assert(uart.writes.back().size() == 16 && uart.writes.back()[13] == 0xFB);
  acknowledge(unit, 0x0015);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x27, 0xFB, 0x05, 0xFB));
  assert(completions == 1 && outcome.result == EstiaR32DnWriteResult::OK);
  assert(outcome.raw_value == 0xFB && outcome.device_min == -5 && outcome.device_max == 5);

  // A signed number entity publishes the signed readback, not an unsigned byte.
  ToshibaAbEstiaDnNumber signed_dn(&unit);
  signed_dn.set_dn_code(0x27);
  signed_dn.traits.set_min_value(-5);
  signed_dn.traits.set_max_value(5);
  signed_dn.traits.set_step(1);
  signed_dn.control(-5);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x27, 0x00, 0x05, 0xFB));
  dn_tick(unit);
  acknowledge(unit, 0x0015);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x27, 0xFB, 0x05, 0xFB));
  assert(signed_dn.state == -5.0f);

  // The number entity publishes only the verified readback.
  ToshibaAbEstiaDnNumber dn(&unit);
  dn.set_dn_code(0x1A);
  dn.traits.set_min_value(37);
  dn.traits.set_max_value(65);
  dn.traits.set_step(1);
  dn.control(45);
  assert(unit.estia_r32_dn_write_queue_.size() == 1);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x41, 0x25));
  dn_tick(unit);
  acknowledge(unit, 0x0015);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x41, 0x25));
  assert(dn.state == 45.0f);
  dn.control(60);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x37, 0x25));
  assert(dn.state == 45.0f);  // Device maximum 55 rejects 60 and republishes 45.
  dn.control(NAN);
  dn.control(45.5f);
  assert(unit.estia_r32_dn_write_queue_.empty());

  // An ordinary A0 command in flight defers the whole DN transaction.
  RecordingUart ordinary_uart;
  TestEstia ordinary;
  ordinary.set_uart_parent(&ordinary_uart);
  ordinary.set_frame_format(FrameFormat::A0);
  ordinary.set_remote_address(0x40);
  ordinary.set_master_address(0x00);
  ordinary.set_autonomous(false);
  ordinary.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  bool ordinary_done = false;
  assert(ordinary.write_estia_r32_dn(0x1A, 45, [&](const EstiaR32DnWriteOutcome &) {
    ordinary_done = true;
  }));
  ordinary.send_estia_setpoint(45, climate::CLIMATE_MODE_HEAT, 1);
  assert(!ordinary.estia_pending_cmd_.empty());
  dn_tick(ordinary);
  assert(ordinary_uart.writes.size() == 1);
  assert(ordinary.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::IDLE);
  assert(ordinary.estia_r32_dn_write_queue_.size() == 1);
  acknowledge(ordinary, 0x03C1);
  dn_tick(ordinary);
  assert(ordinary_uart.writes.size() == 2);
  assert(ordinary.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::RANGE_READ);
  assert(ordinary_uart.writes.back()[10] == 0x14 && !ordinary_done);
  ordinary.cancel_estia_r32_dn_transaction_("test cleanup");

  // A collision while a read is queued but unsent cancels it with a callback.
  RecordingUart read_uart;
  TestEstia read_unit;
  read_unit.set_uart_parent(&read_uart);
  read_unit.set_frame_format(FrameFormat::A0);
  read_unit.set_remote_address(0x40);
  read_unit.set_master_address(0x00);
  read_unit.set_autonomous(false);
  read_unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  bool read_called = false;
  bool read_ok = true;
  assert(read_unit.read_estia_r32_dn(0x1A, [&](bool ok, uint8_t, uint8_t, uint8_t) {
    read_called = true;
    read_ok = ok;
    assert(read_unit.read_estia_r32_dn(0x21, {}));  // Resume from the new address.
  }));
  assert(read_unit.estia_r32_dn_pending_ && !read_unit.estia_r32_dn_sent_);
  read_unit.remote_address_auto_ = true;
  read_unit.handle_remote_address_collision_(0x40, "test collision");
  assert(read_called && !read_ok && read_unit.estia_r32_dn_pending_);
  assert(read_unit.remote_address_ == 0x41);
  dn_tick(read_unit);
  assert(read_uart.writes.size() == 1 && read_uart.writes.back()[6] == 0x41);
  assert(read_uart.writes.back()[13] == 0x21);

  // A collision during the range read cancels the write without sending it.
  RecordingUart write_uart;
  TestEstia write_unit;
  write_unit.set_uart_parent(&write_uart);
  write_unit.set_frame_format(FrameFormat::A0);
  write_unit.set_remote_address(0x40);
  write_unit.set_master_address(0x00);
  write_unit.set_autonomous(false);
  write_unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  completions = 0;
  assert(write_unit.write_estia_r32_dn(0x1A, 45, [&](const EstiaR32DnWriteOutcome &value) {
    outcome = value;
    completions++;
  }));
  dn_tick(write_unit);
  assert(write_unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::RANGE_READ);
  int queued_completions = 0;
  EstiaR32DnWriteOutcome queued_outcome{EstiaR32DnWriteResult::OK};
  assert(write_unit.write_estia_r32_dn(0x21, 60, [&](const EstiaR32DnWriteOutcome &value) {
    queued_outcome = value;
    queued_completions++;
  }));
  write_unit.remote_address_auto_ = true;
  write_unit.handle_remote_address_collision_(0x40, "test collision");
  assert(completions == 1 && outcome.result == EstiaR32DnWriteResult::CANCELLED);
  assert(queued_completions == 1 && queued_outcome.result == EstiaR32DnWriteResult::CANCELLED);
  assert(write_unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::IDLE);
  assert(dn_write_frames(write_uart) == 0);
  dn_tick(write_unit);
  assert(dn_write_frames(write_uart) == 0);  // Cancelled writes do not restart.
}

static void r32_dn_write_bus_timeout_checks() {
  RecordingUart uart;
  TestEstia unit;
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::A0);
  unit.set_remote_address(0x40);
  unit.set_master_address(0x00);
  unit.set_autonomous(false);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  int timeouts = 0;
  const auto on_done = [&](const EstiaR32DnWriteOutcome &outcome) {
    assert(outcome.result == EstiaR32DnWriteResult::TIMEOUT);
    ++timeouts;
  };

  assert(unit.write_estia_r32_dn(0x1A, 45, on_done));
  unit.estia_r32_dn_write_queue_.front().queued_ms =
      millis() - TestEstia::ESTIA_R32_DN_WRITE_QUEUE_TIMEOUT_MILLIS;
  dn_tick(unit);
  assert(timeouts == 1 && uart.writes.empty());

  assert(unit.write_estia_r32_dn(0x1A, 45, on_done));
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x41, 0x25));
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::AWAIT_TX);
  unit.estia_r32_dn_write_ready_ms_ = millis() - ESTIA_DN_READ_TIMEOUT_MILLIS;
  dn_tick(unit);
  assert(timeouts == 2 && dn_write_frames(uart) == 0);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::IDLE);

  assert(unit.write_estia_r32_dn(0x1A, 45, [&](const EstiaR32DnWriteOutcome &outcome) {
    on_done(outcome);
    delay(2);  // A retry can be queued in a later millisecond than the expiry check.
    assert(unit.write_estia_r32_dn(0x1A, 45, on_done));
  }));
  unit.estia_r32_dn_write_queue_.front().queued_ms =
      millis() - TestEstia::ESTIA_R32_DN_WRITE_QUEUE_TIMEOUT_MILLIS;
  unit.update_estia_dn_();
  assert(timeouts == 3 && unit.estia_r32_dn_write_queue_.size() == 1);
  dn_tick(unit);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::RANGE_READ);
}

static void r32_dn_raw_request_isolation_checks() {
  RecordingUart uart;
  TestEstia unit;
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::A0);
  unit.set_remote_address(0x40);
  unit.set_master_address(0x00);
  unit.set_autonomous(false);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  const char *raw_write = "A0:00:11:0A:00:00:40:08:00:00:15:00:1A:2D:76:1C";

  assert(unit.send_raw_frame_from_text(raw_write));
  assert(!unit.read_estia_r32_dn(0x21, {}));
  assert(unit.write_estia_r32_dn(0x21, 60));
  dn_tick(unit);
  assert(dn_write_frames(uart) == 1);  // Only the raw write.
  acknowledge(unit, 0x0015);
  dn_tick(unit);
  assert(uart.writes.size() == 1);  // Managed operation waits out the raw reply.

  unit.estia_r32_last_raw_dn_tx_ms_ = millis() - ESTIA_DN_READ_TIMEOUT_MILLIS;
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x21, 0x34, 0x41, 0x28));
  dn_tick(unit);
  assert(dn_write_frames(uart) == 2);
  assert(unit.estia_r32_dn_write_stage_ == TestEstia::EstiaR32DnWriteStage::AWAIT_ACK);
  assert(!unit.send_raw_frame_from_text(raw_write));
  assert(unit.commands_empty());
}

static void r32_dn_action_checks() {
  RecordingUart uart;
  TestEstia unit;
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::A0);
  unit.set_remote_address(0x40);
  unit.set_master_address(0x00);
  unit.set_autonomous(false);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;

  static int action_code = 0x1A;
  static int action_value = 45;

  text_sensor::TextSensor result;
  ToshibaAbReadDnAction<> read_action(&unit);
  read_action.set_code([]() { return action_code; });
  read_action.set_result_text_sensor(&result);
  read_action.play();
  dn_tick(unit);
  assert(uart.writes.size() == 1);
  assert(uart.writes.back().size() == 17 && uart.writes.back()[10] == 0x14);
  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x41, 0x25));
  assert(result.state == "DN01A = 45 (raw 45, max 65, min 37)");

  ToshibaAbWriteDnAction<> write_action(&unit);
  write_action.set_code([]() { return action_code; });
  write_action.set_value([]() { return action_value; });
  write_action.set_result_text_sensor(&result);
  write_action.play();
  assert(result.state == "DN01A=45 write queued");
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x41, 0x25));
  dn_tick(unit);
  acknowledge(unit, 0x0015);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x1A, 0x2D, 0x41, 0x25));
  assert(result.state == "DN01A=45 write verified (readback 45)");

  action_code = 0x6BC;
  write_action.play();
  assert(result.state == "DN6BC=45 write rejected");
  action_code = 0x14;
  write_action.play();
  assert(result.state == "DN014=45 write rejected");

  // Decimal 20 is DN 0x14, never DN 0x20. This was observed on hardware.
  action_code = 20;
  read_action.play();
  dn_tick(unit);
  assert(uart.writes.back().size() == 17);
  assert(uart.writes.back()[12] == 0x00 && uart.writes.back()[13] == 0x14);
  receive_dn(unit, r32_dn_reply(0x14, 0x2F, 0x50, 0x28));
  assert(result.state == "DN014 = 47 (raw 47, max 80, min 40)");
  write_action.play();
  assert(result.state == "DN014=45 write rejected");

  // Non-writable diagnostic codes keep the signed manual interpretation.
  action_code = 0xA1;
  read_action.play();
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0xA1, 0xEC, 0xEC, 0xE2));
  assert(result.state == "DN0A1 = -20 (raw 236, max -20, min -30)");

  // Signed DN27 uses the manual's -5..5 range and two's complement.
  action_code = 0x27;
  action_value = -5;
  write_action.play();
  assert(result.state == "DN027=-5 write queued");
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x27, 0x00, 0x05, 0xFB));
  dn_tick(unit);
  assert(uart.writes.back().size() == 16 && uart.writes.back()[13] == 0xFB);
  acknowledge(unit, 0x0015);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x27, 0xFB, 0x05, 0xFB));
  assert(result.state == "DN027=-5 write verified (readback -5)");

  action_code = 0x22;
  action_value = 20;
  write_action.play();
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x22, 0x14, 0x14, 0xD8));
  dn_tick(unit);
  acknowledge(unit, 0x0015);
  dn_tick(unit);
  receive_dn(unit, r32_dn_reply(0x22, 0x14, 0x14, 0xD8));
  assert(result.state == "DN022=20 write verified (readback 20)");

  const size_t before_invalid = uart.writes.size();
  action_code = 0x1A;
  action_value = 256;
  write_action.play();
  assert(result.state == "DN01A value 256 out of range");
  action_code = 65556;
  action_value = 45;
  write_action.play();
  assert(result.state == "DN code 65556 out of range");
  action_code = -1;
  write_action.play();
  assert(result.state == "DN code -1 out of range");
  action_code = 0x1A;
  action_value = 36;
  write_action.play();
  assert(result.state == "DN01A=36 write rejected");
  assert(uart.writes.size() == before_invalid);
}

static DataFrame tu2c_remote_frame(uint8_t source) {
  DataFrame f{};
  f.set_tu2c(true);
  f.raw[0] = 0x0C;
  f.raw[1] = source;
  f.raw[2] = 0x90;
  f.raw[3] = 0xC0;
  f.raw[4] = 0x41;
  f.raw[5] = 0x5C;
  f.raw[6] = 0x90;
  f.raw[7] = 0xF3;
  for (size_t i = 0; i < 8; ++i) f.raw[8] += f.raw[i];
  return f;
}

static void tu2c_address_checks() {
  TestEstia unit;
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  unit.set_frame_format(FrameFormat::TU2C);
  assert(unit.remote_address_ == 0x50);
  text_sensor::TextSensor remotes;
  unit.set_remote_addresses_text_sensor(&remotes);
  auto f = tu2c_remote_frame(0x50);
  // Own echoes must neither cause collisions nor appear in the inventory.
  unit.remember_tx_frame_for_echo_(f.raw, f.size(), true);
  assert(unit.receive_data_frame(&f));
  assert(unit.remote_address_ == 0x50);
  assert(unit.discovered_remotes_.none());
  unit.last_tx_frame_for_echo_.reset();
  assert(unit.receive_data_frame(&f));
  assert(unit.remote_address_ == 0x51);
  assert(remotes.state == "0x50");
  assert(!unit.announce_ack_received_);
  unit.tu2c_send_ping();  // Uses the same address as registration/control.
  assert(unit.write_queue_.back().raw[1] == 0x51);
  f = tu2c_remote_frame(0x51);
  f.raw[8] ^= 1;
  assert(!unit.receive_data_frame(&f));
  assert(unit.remote_address_ == 0x51);
  f.raw[8] ^= 1;
  assert(unit.receive_data_frame(&f));
  assert(unit.remote_address_ == 0x53);  // 0x52 is reserved.
  assert(unit.write_queue_.size() == 1);  // No stale-address registrations.
  assert(unit.write_queue_.back().raw[1] == 0x53);
  assert(remotes.state == "0x50, 0x51");
  for (uint8_t address = 0x53; address < 0x59; ++address) {
    f = tu2c_remote_frame(address);
    assert(unit.receive_data_frame(&f));
    assert(unit.remote_address_ == address + 1);
  }
  f = tu2c_remote_frame(0x59);
  assert(unit.receive_data_frame(&f));
  assert(unit.remote_address_ == 0x59);
  assert(!unit.remote_address_available_);
  unit.tu2c_remote_announce();
  assert(unit.write_queue_.empty());

  // Discovery also recognizes non-keepalive remote traffic.
  TestEstia discovery;
  discovery.boot_millis_ = millis();
  discovery.set_frame_format(FrameFormat::TU2C);
  f = tu2c_remote_frame(0x57);
  f.raw[4] = 0x61;
  f.raw[8] += 0x20;
  assert(discovery.receive_data_frame(&f));
  assert(discovery.discovered_remotes_.test(0x57));
  f = tu2c_remote_frame(0x52);
  assert(discovery.receive_data_frame(&f));
  assert(!discovery.discovered_remotes_.test(0x52));

  // Explicit configuration uses the same address everywhere and disables auto movement.
  TestEstia fixed;
  fixed.set_remote_address(0x55);
  fixed.set_frame_format(FrameFormat::TU2C);
  f = tu2c_remote_frame(0x55);
  assert(fixed.receive_data_frame(&f));
  assert(fixed.remote_address_ == 0x55);
  fixed.tu2c_remote_announce();
  assert(fixed.write_queue_.back().raw[1] == 0x55);
  auto ack = tu2c_remote_frame(0x90);
  ack.raw[0] = 0x12;
  ack.raw[2] = 0x54;
  ack.raw[4] = 0x80;
  ack.raw[5] = 0x0D;
  assert(!fixed.is_tu2c_registration_ack_(&ack));
  ack.raw[2] = 0x55;
  assert(fixed.is_tu2c_registration_ack_(&ack));

  TestEstia normal;
  normal.set_frame_format(FrameFormat::NORMAL);
  assert(normal.remote_address_ == 0x40);
  normal.handle_remote_address_collision_(0x40, "test");
  assert(normal.remote_address_ == 0x41);
  normal.handle_remote_address_collision_(0x41, "test");
  assert(normal.remote_address_ == 0x43);
}

static void startup_address_checks() {
  static_assert(INITIAL_FRAME_SEND_BLOCK_MILLIS == 40000);
  for (auto format : {FrameFormat::TU2C, FrameFormat::NORMAL, FrameFormat::HM, FrameFormat::ESTIA}) {
    TestEstia unit;
    unit.set_frame_format(format);
    unit.boot_millis_ = millis();
    const bool estia = format == FrameFormat::ESTIA;
    const uint8_t base = estia ? 0x60 : format == FrameFormat::TU2C ? 0x50 : 0x40;
    // Higher addresses arrive first; remember them before our candidate collides.
    unit.handle_remote_address_collision_(base + 3, "test");
    unit.handle_remote_address_collision_(base + 1, "test");
    assert(unit.remote_address_ == base);
    unit.handle_remote_address_collision_(base, "test");
    assert(unit.remote_address_ == base + (estia ? 2 : 4));
    if (estia) {
      // Estia retains its existing range with no reserved address at +2.
      unit.handle_remote_address_collision_(base + 2, "test");
      assert(unit.remote_address_ == base + 4);
    }
    assert(unit.write_queue_.empty());
    if (format == FrameFormat::TU2C) unit.tu2c_remote_announce();
    else if (estia) unit.send_estia_first_gen_zone1(true);
    else unit.remote_announce();
    assert(unit.write_queue_.empty());  // No startup registrations queued.
    assert(unit.is_initial_frame_send_block_active_(unit.boot_millis_ + 39999));
    assert(!unit.is_initial_frame_send_block_active_(unit.boot_millis_ + 40000));
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    if (format == FrameFormat::TU2C) unit.tu2c_remote_announce();
    else if (estia) unit.send_estia_first_gen_zone1(true);
    else unit.remote_announce();
    assert(unit.write_queue_.size() == 1);
    const auto &registration = unit.write_queue_.front();
    assert((registration.is_tu2c() ? registration.raw[1] : registration.source) == base + 4);
    // Late collisions still skip addresses remembered during initial listening.
    unit.handle_remote_address_collision_(base + 6, "test");
    unit.handle_remote_address_collision_(base + 5, "test");
    unit.handle_remote_address_collision_(base + 4, "test");
    assert(unit.remote_address_ == base + 7);
  }
}

static void first_gen_temperature_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::ESTIA);
  unit.set_master_address(0x70);
  ToshibaAbEstiaZoneClimate zone(&unit);
  sensor::Sensor water, dhw;
  unit.set_zone1_climate(&zone);
  unit.set_zone1_water_temp_sensor(&water);
  unit.set_dhw_current_temp_sensor(&dhw);

  // Exact 18-byte status from #242: length 0x15 includes three framing bytes.
  DataFrame status{};
  status.set_tu2c(true);
  const uint8_t captured[] = {0x15, 0x70, 0xFF, 0xE0, 0xA0, 0x31, 0x41, 0x00, 0x10,
                              0xA2, 0x60, 0x66, 0x00, 0x48, 0x00, 0x00, 0x00, 0x36};
  std::copy(std::begin(captured), std::end(captured), status.raw);
  assert(dn_checksum(status.raw, 17) == status.raw[17]);
  auto receive = [&]() {
    const size_t checksum_offset = status.raw[0] - 4;
    status.raw[checksum_offset] = dn_checksum(status.raw, checksum_offset);
    unit.process_received_data_estia_first_gen_(&status);
  };
  receive();
  near(water.state, 20.0f); near(zone.current_temperature, 20.0f);
  assert(!dhw.has_state() && std::isnan(unit.current_temperature));
  status.raw[13] = 0x5F; receive();
  near(water.state, 31.5f); near(zone.current_temperature, 31.5f);

  // Same length, byte-14 layout: preserve its precedence even if both are populated.
  status.raw[14] = 0x64; status.raw[12] = 0x84; receive();
  near(water.state, 34.0f); near(zone.current_temperature, 34.0f);
  near(dhw.state, 50.0f); near(unit.current_temperature, 50.0f);
  status.raw[13] = 0; receive(); near(water.state, 34.0f);

  // Empty slots must not overwrite valid readings with -16 degrees.
  status.raw[12] = 0; status.raw[14] = 0; receive();
  near(water.state, 34.0f); near(zone.current_temperature, 34.0f);
  near(dhw.state, 50.0f); near(unit.current_temperature, 50.0f);

  // Short status and bad checksums cannot supply current temperatures.
  status.raw[13] = 0x50; status.raw[14] = 0x60; status.raw[12] = 0x80;
  status.raw[17] = dn_checksum(status.raw, 17) ^ 1;
  unit.process_received_data_estia_first_gen_(&status);
  near(water.state, 34.0f); near(dhw.state, 50.0f);
  status.raw[0] = 0x0F; receive();
  near(water.state, 34.0f); near(zone.current_temperature, 34.0f);
  near(dhw.state, 50.0f);
}

static void first_gen_signed_sensor_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::ESTIA);
  unit.set_master_address(0x70);
  unit.set_remote_address(0x61);
  sensor::Sensor outdoor;
  unit.set_outdoor_temp_sensor(&outdoor);
  unit.add_polled_sensor(0x61, 1.0f, 0, &outdoor);

  auto make_reply = [](uint16_t value, uint8_t dest = 0x61) {
    DataFrame f{};
    const uint8_t base[] = {0x0C, 0x70, dest, 0xE0, 0x80, 0x5C, 0x00, 0x00, 0x00};
    std::copy(std::begin(base), std::end(base), f.raw);
    f.raw[6] = value >> 8;
    f.raw[7] = value & 0xFF;
    f.raw[8] = dn_checksum(f.raw, 8);
    return f;
  };
  auto feed = [&](uint16_t value, uint8_t query_id, uint8_t dest = 0x61) {
    unit.last_sensor_query_id_ = query_id;
    unit.sensor_query_outstanding_ = query_id != 0xFF;
    auto reply = make_reply(value, dest);
    unit.process_received_data_estia_first_gen_(&reply);
  };

  feed(5, 0x61);
  near(outdoor.state, 5.0f);
  // Signed values: 0xFFFF/0xFFFE/0xFFFB are -1/-2/-5 C, not sentinels.
  feed(0xFFFF, 0x61);
  near(outdoor.state, -1.0f);
  feed(0xFFFE, 0x61);
  near(outdoor.state, -2.0f);
  feed(0xFFFB, 0x61);
  near(outdoor.state, -5.0f);
  feed(0x00A9, 0x61);
  near(outdoor.state, 169.0f);
  // Values are published as-is; any rate limiting belongs to the HA layer.
  feed(28, 0x61);
  near(outdoor.state, 28.0f);
  feed(8, 0x61);
  near(outdoor.state, 8.0f);
  // A reply addressed to another remote must not be consumed; our pending
  // query must survive so the next reply addressed to us is still accepted.
  unit.last_sensor_query_id_ = 0x61;
  unit.sensor_query_outstanding_ = true;
  auto other_5c = make_reply(0x00A9, 0x60);
  unit.process_received_data_estia_first_gen_(&other_5c);
  near(outdoor.state, 8.0f);
  assert(unit.sensor_query_outstanding_);
  assert(unit.last_sensor_query_id_ == 0x61);
  auto own_5c = make_reply(31, 0x61);
  unit.process_received_data_estia_first_gen_(&own_5c);
  near(outdoor.state, 31.0f);
  // The same destination rule applies to a "sensor not available" (0xA2)
  // reply; another remote's reply must not clear our pending query.
  auto make_unavailable = [](uint8_t dest = 0x61) {
    DataFrame f{};
    const uint8_t base[] = {0x0C, 0x70, dest, 0xE0, 0x80, 0xA2, 0x00, 0x00, 0x00};
    std::copy(std::begin(base), std::end(base), f.raw);
    f.raw[8] = dn_checksum(f.raw, 8);
    return f;
  };
  unit.last_sensor_query_id_ = 0x61;
  unit.sensor_query_outstanding_ = true;
  auto other_a2 = make_unavailable(0x60);
  unit.process_received_data_estia_first_gen_(&other_a2);
  assert(unit.sensor_query_outstanding_);
  assert(unit.last_sensor_query_id_ == 0x61);
  auto own_a2 = make_unavailable(0x61);
  unit.process_received_data_estia_first_gen_(&own_a2);
  assert(!unit.sensor_query_outstanding_);
  assert(unit.last_sensor_query_id_ == 0xFF);
  // Unmatched 0x5C replies must never be published as outdoor temperature.
  feed(0x00A9, 0xFF);
  near(outdoor.state, 31.0f);
  feed(0x00A9, 0x02);
  near(outdoor.state, 31.0f);

  // The R410A example defines the outdoor temperature as a polled sensor with
  // address 0x61, so outdoor_temp_sensor_ may be null. The ID check must still
  // associate signed values with the polled 0x61 sensor.
  TestEstia polled;
  polled.set_frame_format(FrameFormat::ESTIA);
  polled.set_master_address(0x70);
  polled.set_remote_address(0x61);
  sensor::Sensor polled_outdoor;
  polled.add_polled_sensor(0x61, 1.0f, 0, &polled_outdoor);
  auto make_polled_reply = [](uint16_t value) {
    DataFrame f{};
    const uint8_t base[] = {0x0C, 0x70, 0x61, 0xE0, 0x80, 0x5C, 0x00, 0x00, 0x00};
    std::copy(std::begin(base), std::end(base), f.raw);
    f.raw[6] = value >> 8;
    f.raw[7] = value & 0xFF;
    f.raw[8] = dn_checksum(f.raw, 8);
    return f;
  };
  auto feed_polled = [&](uint16_t value, uint8_t query_id) {
    polled.last_sensor_query_id_ = query_id;
    polled.sensor_query_outstanding_ = query_id != 0xFF;
    auto reply = make_polled_reply(value);
    polled.process_received_data_estia_first_gen_(&reply);
  };
  feed_polled(5, 0x61);
  near(polled_outdoor.state, 5.0f);
  feed_polled(0xFFFF, 0x61);
  near(polled_outdoor.state, -1.0f);
  feed_polled(0xFFFE, 0x61);
  near(polled_outdoor.state, -2.0f);
  feed_polled(0xFFFB, 0x61);
  near(polled_outdoor.state, -5.0f);
  feed_polled(0x00A9, 0x61);
  near(polled_outdoor.state, 169.0f);
  feed_polled(8, 0x61);
  near(polled_outdoor.state, 8.0f);

  // Non-outdoor 0x5C sensors are signed too (e.g. TS/TE at -2 C).
  sensor::Sensor signed_temp;
  polled.add_polled_sensor(0x02, 1.0f, 0, &signed_temp);
  feed_polled(0xFFFE, 0x02);
  near(signed_temp.state, -2.0f);
  feed_polled(5, 0x02);
  near(signed_temp.state, 5.0f);

  // A signed -1 before the first valid sample is a valid temperature and is
  // published, not treated as a sentinel.
  TestEstia startup;
  startup.set_frame_format(FrameFormat::ESTIA);
  startup.set_master_address(0x70);
  startup.set_remote_address(0x61);
  sensor::Sensor startup_outdoor;
  startup.add_polled_sensor(0x61, 1.0f, 0, &startup_outdoor);
  auto feed_startup = [&](uint16_t value, uint8_t query_id) {
    startup.last_sensor_query_id_ = query_id;
    startup.sensor_query_outstanding_ = query_id != 0xFF;
    auto reply = make_polled_reply(value);
    startup.process_received_data_estia_first_gen_(&reply);
  };
  feed_startup(0xFFFF, 0x61);
  near(startup_outdoor.state, -1.0f);
  feed_startup(5, 0x61);
  near(startup_outdoor.state, 5.0f);
}

static DataFrame first_gen_mode_status(uint8_t flags, bool long_status) {
  DataFrame status{};
  status.set_tu2c(true);
  // Captured Series 5 status layouts, with mode/availability varied below.
  const uint8_t captured[] = {0x15, 0x70, 0xFF, 0xE0, 0xA0, 0x31, 0xA0, 0x00, 0x00,
                              0xA2, 0x48, 0x48, 0x00, 0x7A, 0x52, 0x00, 0x00, 0xD3};
  std::copy(std::begin(captured), std::end(captured), status.raw);
  status.raw[6] = flags;
  if (!long_status) {
    status.raw[0] = 0x11;
    status.raw[4] = 0xC0;
  }
  const size_t end = status.raw[0] - 4;
  status.raw[end] = dn_checksum(status.raw, end);
  return status;
}

static void first_gen_mode_setup(TestEstia &unit) {
  unit.set_frame_format(FrameFormat::ESTIA);
  unit.set_remote_address(0x61);
  unit.set_master_address(0x70);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
}

static DataFrame pop_first_gen_mode_command(TestEstia &unit) {
  assert(!unit.write_queue_.empty());
  auto command = unit.write_queue_.front();
  unit.write_queue_.pop();
  assert(command.raw[1] == 0x61 && command.raw[2] == 0x70);
  assert(command.raw[command.size() - 1] == dn_checksum(command.raw, command.size() - 1));
  return command;
}

static void check_first_gen_mode_commands(TestEstia &unit, climate::ClimateMode mode, bool dhw_available) {
  auto automatic = pop_first_gen_mode_command(unit);
  assert(automatic.raw[5] == 0x24 && automatic.raw[6] == 0x01);
  assert(automatic.raw[7] == (mode == climate::CLIMATE_MODE_AUTO ? 1 : 0));
  auto command = pop_first_gen_mode_command(unit);
  const uint8_t expected = (mode == climate::CLIMATE_MODE_COOL ? 0x01 : 0x02) | (dhw_available ? 0x04 : 0);
  assert(command.raw[5] == 0x22 && command.raw[6] == expected && command.raw[7] == expected);
  assert(unit.write_queue_.empty());
}

static void first_gen_dhw_mode_checks() {
  // The physical DIP reversal changes status bit 7, independently of DHW On/Off.
  for (bool available : {false, true}) {
    for (bool long_status : {false, true}) {
      for (bool dhw_on : {false, true}) {
        for (auto mode : {climate::CLIMATE_MODE_HEAT, climate::CLIMATE_MODE_COOL, climate::CLIMATE_MODE_AUTO}) {
          TestEstia unit;
          first_gen_mode_setup(unit);
          ToshibaAbEstiaZoneClimate zone(&unit);
          unit.set_zone1_climate(&zone);
          auto status = first_gen_mode_status(0x21 | (available ? 0x80 : 0) | (dhw_on ? 2 : 0), long_status);
          assert(unit.receive_data_frame(&status));
          zone.make_call().set_mode(mode).perform();
          check_first_gen_mode_commands(unit, mode, available);
        }
      }
    }
  }

  // Before the first status, retain the request and enable only; learn availability
  // from the first active report before sending the deferred mode.
  for (bool available : {false, true}) {
    TestEstia unit;
    first_gen_mode_setup(unit);
    ToshibaAbEstiaZoneClimate zone(&unit);
    unit.set_zone1_climate(&zone);
    zone.make_call().set_mode(climate::CLIMATE_MODE_AUTO).perform();
    auto on = pop_first_gen_mode_command(unit);
    assert(on.raw[5] == 0x21 && on.raw[6] == 0x03 && unit.write_queue_.empty());
    auto inactive = first_gen_mode_status(available ? 0xC0 : 0x40, true);
    assert(unit.receive_data_frame(&inactive));
    assert(unit.write_queue_.empty());
    auto active = first_gen_mode_status(available ? 0xC1 : 0x41, false);
    assert(unit.receive_data_frame(&active));
    check_first_gen_mode_commands(unit, climate::CLIMATE_MODE_AUTO, available);
    assert(unit.receive_data_frame(&active));
    assert(unit.write_queue_.empty());  // No repeated request on later status.
  }

  TestEstia unit;
  first_gen_mode_setup(unit);
  ToshibaAbEstiaZoneClimate zone(&unit);
  unit.set_zone1_climate(&zone);
  unit.send_estia_first_gen_zone1_mode(climate::CLIMATE_MODE_HEAT);
  assert(unit.write_queue_.empty());  // Unknown must not mean "no DHW".
  auto valid = first_gen_mode_status(0xC1, false);
  for (int malformed = 0; malformed < 6; ++malformed) {
    auto invalid = valid;
    if (malformed == 0) invalid.raw[13] ^= 1;  // Bad checksum.
    if (malformed == 1) invalid.raw[1] = 0x71;  // Another master.
    if (malformed == 2) invalid.raw[3] = 0xC0;  // Other protocol signature.
    if (malformed >= 3) invalid.raw[0] = 0x0C + (malformed - 3);  // Missing target fields/checksum space.
    if (malformed != 0) {
      const size_t end = invalid.raw[0] - 4;
      invalid.raw[end] = dn_checksum(invalid.raw, end);
    }
    unit.receive_data_frame(&invalid);
    assert(unit.write_queue_.empty());
  }
  assert(unit.receive_data_frame(&valid));
  check_first_gen_mode_commands(unit, climate::CLIMATE_MODE_HEAT, true);

  // A later valid DIP report changes the next mode command, even with DHW OFF.
  auto no_dhw = first_gen_mode_status(0x41, true);
  assert(unit.receive_data_frame(&no_dhw));
  zone.make_call().set_mode(climate::CLIMATE_MODE_COOL).perform();
  check_first_gen_mode_commands(unit, climate::CLIMATE_MODE_COOL, false);
  assert(unit.receive_data_frame(&valid));
  zone.make_call().set_mode(climate::CLIMATE_MODE_HEAT).perform();
  check_first_gen_mode_commands(unit, climate::CLIMATE_MODE_HEAT, true);
  unit.set_read_only(true);
  zone.make_call().set_mode(climate::CLIMATE_MODE_COOL).perform();
  assert(unit.write_queue_.empty());
  unit.set_read_only(false);
  unit.boot_millis_ = millis();
  zone.make_call().set_mode(climate::CLIMATE_MODE_COOL).perform();
  assert(unit.write_queue_.empty());

  // Off cancels a pre-status request; later status cannot revive it.
  TestEstia cancelled;
  first_gen_mode_setup(cancelled);
  ToshibaAbEstiaZoneClimate cancelled_zone(&cancelled);
  cancelled.set_zone1_climate(&cancelled_zone);
  cancelled_zone.make_call().set_mode(climate::CLIMATE_MODE_HEAT).perform();
  pop_first_gen_mode_command(cancelled);
  cancelled_zone.make_call().set_mode(climate::CLIMATE_MODE_OFF).perform();
  auto off = pop_first_gen_mode_command(cancelled);
  assert(off.raw[5] == 0x21 && off.raw[6] == 0x02);
  assert(cancelled.receive_data_frame(&valid));
  assert(cancelled.write_queue_.empty());
}

static void intake_air_temperature_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::NORMAL);
  sensor::Sensor intake;
  unit.set_intake_air_temperature_sensor(&intake);
  sensor::Sensor yaml_ta;
  unit.add_polled_sensor(0x02, 2.0f, 0, &yaml_ta);
  // Short TCC-Link response carries no ID: associate it with query 02.
  DataFrame short_reply{};
  short_reply.source = 0x00;
  short_reply.data_length = 7;
  const uint8_t short_data[] = {0x80, 0xEF, 0x80, 0x00, 0x2C, 0x00, 27};
  std::copy(std::begin(short_data), std::end(short_data), short_reply.data);
  unit.last_sensor_query_id_ = 0x02;
  unit.sensor_query_outstanding_ = true;
  unit.process_sensor_value_(&short_reply);
  near(unit.intake_air_temperature_, 27.0f);
  near(intake.state, 27.0f);
  near(yaml_ta.state, 54.0f);
  assert(!unit.sensor_query_outstanding_);
  // Long response identifies TA itself; negative values are signed degrees.
  DataFrame long_reply{};
  long_reply.source = 0x00;
  long_reply.data_length = 9;
  const uint8_t long_data[] = {0x80, 0xEF, 0x00, 0x2C, 0x08, 0x00, 0x02, 0xFF, 0xFE};
  std::copy(std::begin(long_data), std::end(long_data), long_reply.data);
  unit.process_sensor_value_(&long_reply);
  near(intake.state, -2.0f);
  near(yaml_ta.state, -4.0f);

  TestEstia tu;
  tu.set_frame_format(FrameFormat::TU2C);
  tu.set_remote_address(0x51);
  tu.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  tu.announce_ack_received_ = true;
  tu.send_sensor_query(0x02);
  assert(tu.write_queue_.size() == 1);
  auto query = tu.write_queue_.front(); tu.write_queue_.pop();
  assert(query.raw[0] == 0x0C && query.raw[1] == 0x51 && query.raw[2] == 0x90);
  assert(query.raw[4] == 0x41 && query.raw[5] == 0x5C && query.raw[6] == 0x90 && query.raw[7] == 0x02);
  assert(query.raw[8] == dn_checksum(query.raw, 8));
  // Observe another remote's query, then replay a CRC-validated master reply.
  query.raw[1] = 0x50; query.raw[8] = dn_checksum(query.raw, 8);
  assert(tu.receive_data_frame(&query));
  DataFrame reply{};
  reply.set_tu2c(true);
  const uint8_t data[] = {0x0C, 0x90, 0x50, 0xC0, 0x80, 0x5C, 0x00, 27, 0x00};
  std::copy(std::begin(data), std::end(data), reply.raw);
  reply.raw[8] = dn_checksum(reply.raw, 8);
  assert(tu.receive_data_frame(&reply));
  near(tu.intake_air_temperature_, 27.0f);
  assert(tu.sensor_query_outstanding_);  // Reply to another remote is not our ACK.
  // A keepalive query replaces attribution; F3 must never overwrite TA.
  query.raw[7] = 0xF3; query.raw[8] = dn_checksum(query.raw, 8);
  assert(tu.receive_data_frame(&query));
  reply.raw[7] = 99; reply.raw[8] = dn_checksum(reply.raw, 8);
  assert(tu.receive_data_frame(&reply));
  near(tu.intake_air_temperature_, 27.0f);
  query.raw[7] = 0x02; query.raw[8] = dn_checksum(query.raw, 8);
  assert(tu.receive_data_frame(&query));
  reply.raw[7] = 28; reply.raw[8] = dn_checksum(reply.raw, 8) ^ 1;
  assert(!tu.receive_data_frame(&reply));
  near(tu.intake_air_temperature_, 27.0f);
  sensor::Sensor current;
  tu.add_polled_sensor(0x6A, 0.1f, 0, &current);
  // YAML service sensors use the same queued TU2C query and reply dispatcher.
  assert(tu.enqueue_sensor_query_(0x6A));
  assert(!tu.enqueue_sensor_query_(0x6A));  // Pending IDs are deduplicated.
  tu.sensor_query_outstanding_ = false;
  tu.drain_sensor_query_queue_();
  assert(tu.write_queue_.size() == 1);
  auto service_query = tu.write_queue_.front(); tu.write_queue_.pop();
  assert(service_query.raw[7] == 0x6A);
  // The transmitter records this attribution when the queued query reaches the wire.
  tu.tu2c_monitor_query_id_ = 0x6A;
  tu.tu2c_monitor_requester_ = 0x51;
  reply.raw[2] = 0x51; reply.raw[7] = 42;
  reply.raw[8] = dn_checksum(reply.raw, 8);
  assert(tu.receive_data_frame(&reply));
  near(current.state, 4.2f);
  near(tu.intake_air_temperature_, 27.0f);
  assert(!tu.sensor_query_outstanding_);
  // Unsupported monitor IDs complete the request without publishing bogus data.
  tu.last_sensor_query_id_ = 0x6A;
  tu.sensor_query_outstanding_ = true;
  tu.tu2c_monitor_query_id_ = 0x6A;
  DataFrame missing{}; missing.set_tu2c(true);
  const uint8_t no_data[] = {0x0A, 0x90, 0x51, 0xC0, 0x80, 0xA2, 0x00};
  std::copy(std::begin(no_data), std::end(no_data), missing.raw);
  missing.raw[6] = dn_checksum(missing.raw, 6);
  assert(tu.receive_data_frame(&missing));
  assert(!tu.sensor_query_outstanding_);
  near(current.state, 4.2f);
}

static void first_gen_keepalive_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::ESTIA);
  unit.set_master_address(0x70);
  auto keepalive = [&]() {
    unit.send_estia_first_gen_ping_();
    unit.send_estia_first_gen_header_status_();
  };
  auto expect_ping = [&](uint8_t source, uint8_t checksum) {
    assert(!unit.write_queue_.empty());
    const auto ping = unit.write_queue_.front();
    const std::vector<uint8_t> captured{0x0F, source, 0x70, 0xE0, 0x41, 0x0C,
                                      0x81, 0x00, 0x00, 0x48, 0x00, checksum};
    assert(ping.is_tu2c() && ping.get_data() == captured);
    assert(!unit.should_track_command_ack_(ping));
    unit.write_queue_.pop();
  };
  unit.boot_millis_ = millis();
  keepalive();
  assert(unit.write_queue_.empty());  // Preserve startup silence.
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  unit.master_address_confirmed_ = false;
  keepalive();
  assert(unit.write_queue_.empty());
  unit.master_address_confirmed_ = true;
  keepalive();
  assert(unit.write_queue_.size() == 2);
  expect_ping(0x60, 0xD5);
  const auto command = unit.write_queue_.front();
  const std::vector<uint8_t> captured{0x0B, 0x60, 0x70, 0xE0, 0x61, 0x31, 0x00, 0x4D};
  assert(command.is_tu2c() && command.get_data() == captured);
  assert(!unit.should_track_command_ack_(command));
  unit.write_queue_.pop();
  unit.set_read_only(true);
  keepalive();
  assert(unit.write_queue_.empty());
  unit.set_read_only(false);
  unit.set_ping_enabled(false);
  keepalive();
  assert(unit.write_queue_.empty());
  unit.set_ping_enabled(true);
  keepalive();
  assert(unit.write_queue_.size() == 2);
  unit.handle_remote_address_collision_(0x60, "test");
  assert(unit.remote_address_ == 0x61 && unit.write_queue_.empty());
  keepalive();
  assert(unit.write_queue_.size() == 1);  // A Second sends PING, without Header status.
  expect_ping(0x61, 0xD6);
  for (auto format : {FrameFormat::NORMAL, FrameFormat::HM, FrameFormat::TU2C, FrameFormat::A0}) {
    unit.set_frame_format(format);
    unit.set_remote_address(0x60);
    keepalive();
    assert(unit.write_queue_.empty());
  }
}

static void regular_temperature_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::TU2C);
  unit.boot_millis_ = millis();
  unit.announce_ack_received_ = true;
  unit.send_regular_remote_temperature_();
  assert(unit.write_queue_.empty());  // Startup silence.
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  unit.announce_ack_received_ = false;
  unit.send_regular_remote_temperature_();
  assert(unit.write_queue_.empty());  // Must register first in autonomous mode.
  unit.announce_ack_received_ = true;
  unit.current_temperature = 10.0f;
  unit.intake_air_temperature_ = 24.0f;
  auto report = [&](uint8_t flag, uint8_t temperature) {
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.size() == 1);
    auto f = unit.write_queue_.front(); unit.write_queue_.pop();
    assert(f.is_tu2c());
    assert(f.get_data() == std::vector<uint8_t>({0x0D, 0x50, 0x90, 0xC0, 0x61, 0x38,
                                               flag, temperature, 0x00, f.raw[9]}));
    assert(f.raw[9] == dn_checksum(f.raw, 9));
    assert(!unit.should_track_command_ack_(f));
    return f;
  };
  report(0x01, 117);  // TA 24 C minus 0.5 C, independent of control temperature.
  unit.intake_air_temperature_ = NAN;
  unit.target_temperature = 25.0f;
  report(0x01, 120);
  unit.target_temperature = NAN;
  report(0x01, 110);  // Default 20 C.
  sensor::Sensor room;
  unit.set_ext_temp_source(&room);
  room.publish_state(22.5f);
  auto f = report(0x01, 115);  // Configured sensors also use the regular report flag.
  // The decoder reads raw[7], while leaving control temperature to unit status.
  TestEstia receiver;
  receiver.set_frame_format(FrameFormat::TU2C);
  receiver.set_remote_address(0x51);
  receiver.tcc_state.room_temp = 19.0f;
  assert(receiver.receive_data_frame(&f));
  near(receiver.tcc_state.room_temp, 19.0f);
  unit.set_read_only(true);
  unit.send_regular_remote_temperature_();
  assert(unit.write_queue_.empty());
  unit.set_read_only(false);
  for (uint8_t address = 0x51; address <= 0x59; ++address) {
    unit.set_remote_address(address);
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.empty());
  }
  unit.set_always_report_temperature(true);
  for (uint8_t address = 0x51; address <= 0x59; ++address) {
    if (address == TOSHIBA_TU2C_TEMP_SENSOR) continue;
    unit.set_remote_address(address);
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.size() == 1);
    const auto &f = unit.write_queue_.front();
    assert(f.raw[1] == address && f.raw[6] == 0x01 && f.raw[7] == 115);
    assert(f.raw[9] == dn_checksum(f.raw, 9));
    unit.write_queue_.pop();
  }
  TestEstia collided;
  collided.set_frame_format(FrameFormat::TU2C);
  collided.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  collided.handle_remote_address_collision_(0x50, "test");
  collided.write_queue_ = {};
  collided.announce_ack_received_ = true;
  collided.send_regular_remote_temperature_();
  assert(collided.write_queue_.empty());
  for (auto format : {FrameFormat::NORMAL, FrameFormat::HM}) {
    TestEstia normal;
    normal.set_frame_format(format);
    normal.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    normal.announce_ack_received_ = true;
    normal.current_temperature = 10.0f;
    normal.intake_air_temperature_ = 24.0f;
    normal.send_regular_remote_temperature_();
    assert(normal.write_queue_.size() == 1);
    auto command = normal.write_queue_.front();
    assert(command.source == 0x40 && command.opcode1 == OPCODE_TEMPERATURE);
    assert(command.data[1] == 0x81 && command.data[3] == 117);
    assert(command.crc() == command.calculate_crc());
    normal.write_queue_.pop();
    normal.set_remote_address(0x41);
    normal.send_regular_remote_temperature_();
    assert(normal.write_queue_.empty());
    normal.set_always_report_temperature(true);
    normal.send_regular_remote_temperature_();
    assert(normal.write_queue_.size() == 1);
    assert(normal.write_queue_.front().source == 0x41);
  }
  for (auto format : {FrameFormat::A0, FrameFormat::ESTIA}) {
    TestEstia other;
    other.set_frame_format(format);
    other.send_regular_remote_temperature_();
    assert(other.write_queue_.empty());
  }
}

static DataFrame first_gen_status(uint8_t enables, bool automatic, uint8_t activity = 0) {
  DataFrame status{};
  status.set_tu2c(true);
  const uint8_t bytes[] = {0x15, 0x70, 0xFF, 0xE0, 0xA0, 0x31, enables,
                           static_cast<uint8_t>(automatic ? 0x04 : 0), activity,
                           0xA2, 0x7A, 0x66, 0x00, 0x48, 0x00, 0x00, 0x00, 0x00};
  std::copy(std::begin(bytes), std::end(bytes), status.raw);
  status.raw[17] = dn_checksum(status.raw, 17);
  return status;
}

static void first_gen_activity_checks() {
  struct Step {
    uint8_t enables;
    uint8_t activity;
    bool waterpump;
    bool heating_cooling_compressor;
    bool dhw_compressor;
    bool dhw_resistor;
  };
  // Heat/Cool starts, circulation run-on, DHW and the observed changeover.
  const Step steps[] = {
      {0x40, 0x00, false, false, false, false},
      {0x41, 0x00, false, false, false, false},
      {0x41, 0x10, true, false, false, false},
      {0x41, 0x12, true, true, false, false},
      {0x40, 0x10, true, false, false, false},
      {0x40, 0x00, false, false, false, false},
      {0x21, 0x12, true, true, false, false},
      {0x20, 0x10, true, false, false, false},
      {0xC2, 0x10, true, false, false, false},
      {0xC2, 0x18, true, false, true, false},
      {0xC1, 0x02, false, true, false, false},
      {0xC1, 0x00, false, false, false, false},
      {0xC1, 0x10, true, false, false, false},
      // Independent resistor and activity bits, including unrelated bits.
      {0xC0, 0x04, false, false, false, true},
      {0xC0, 0x1E, true, true, true, true},
      {0xC3, 0xE1, false, false, false, false},
  };
  for (bool full_status : {false, true}) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    unit.set_frame_format(FrameFormat::ESTIA);
    unit.set_master_address(0x70);
    unit.set_read_only(true);
    binary_sensor::BinarySensor waterpump, heating_cooling_compressor, dhw_compressor, dhw_resistor;
    unit.set_waterpump_active_binary_sensor(&waterpump);
    unit.set_heating_cooling_compressor_active_binary_sensor(&heating_cooling_compressor);
    unit.set_dhw_compressor_active_binary_sensor(&dhw_compressor);
    unit.set_dhw_resistor_active_binary_sensor(&dhw_resistor);
    assert(!waterpump.has_state() && !heating_cooling_compressor.has_state() && !dhw_compressor.has_state());
    for (const auto &step : steps) {
      auto status = first_gen_status(step.enables, false, step.activity);
      const size_t checksum_index = full_status ? 17 : 13;
      if (!full_status) {
        status.raw[0] = 0x11;
        status.raw[4] = 0xC0;
      }
      status.raw[checksum_index] = dn_checksum(status.raw, checksum_index);
      assert(unit.receive_data_frame(&status));
      assert(waterpump.has_state() && waterpump.state == step.waterpump);
      assert(heating_cooling_compressor.has_state() &&
             heating_cooling_compressor.state == step.heating_cooling_compressor);
      assert(dhw_compressor.has_state() && dhw_compressor.state == step.dhw_compressor);
      assert(dhw_resistor.has_state() && dhw_resistor.state == step.dhw_resistor);
      // Neither corrupted packets nor another source may change these states.
      status.raw[8] ^= 0x1E;
      unit.receive_data_frame(&status);
      assert(waterpump.state == step.waterpump &&
             heating_cooling_compressor.state == step.heating_cooling_compressor);
      assert(dhw_compressor.state == step.dhw_compressor && dhw_resistor.state == step.dhw_resistor);
      status.raw[1] = 0x71;
      status.raw[checksum_index] = dn_checksum(status.raw, checksum_index);
      unit.receive_data_frame(&status);
      assert(waterpump.state == step.waterpump &&
             heating_cooling_compressor.state == step.heating_cooling_compressor);
      assert(dhw_compressor.state == step.dhw_compressor && dhw_resistor.state == step.dhw_resistor);
    }
    assert(uart.transmitted == 0 && unit.commands_empty());
  }
}

static void first_gen_feature_control_checks() {
  for (bool dhw_available : {false, true}) {
    for (uint8_t remote : {0x60, 0x61}) {
      TestEstia unit;
      unit.set_frame_format(FrameFormat::ESTIA);
      unit.set_remote_address(remote);
      unit.set_master_address(0x70);
      unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
      ToshibaAbEstiaZoneClimate zone(&unit);
      ToshibaAbEstiaFrostProtectionSwitch frost(&unit);
      ToshibaAbEstiaNightSetbackSwitch night(&unit);
      ToshibaAbEstiaSilentModeSwitch silent(&unit);
      const std::array<switch_::Switch *, 3> switches{&frost, &night, &silent};
      std::array<optional<bool>, 3> reported_switch_states{};
      for (size_t index = 0; index < switches.size(); index++) {
        switches[index]->add_on_state_callback(
            [&, index](bool state) { reported_switch_states[index] = state; });
      }
      unit.set_zone1_climate(&zone);
      unit.set_frost_protection_switch(&frost);
      unit.set_night_setback_switch(&night);
      unit.set_silent_mode_switch(&silent);
      auto status = first_gen_status(dhw_available ? 0xC0 : 0x40, false, 0);
      auto receive = [&]() {
        status.raw[17] = dn_checksum(status.raw, 17);
        assert(unit.receive_data_frame(&status));
        assert(zone.mode == climate::CLIMATE_MODE_OFF && unit.mode == climate::CLIMATE_MODE_OFF);
        near(zone.target_temperature, 45);
        assert(unit.write_queue_.empty() && unit.commands_empty());
      };
      receive();
      for (const auto &state : reported_switch_states) {
        assert(state.has_value() && !state.value());
      }
      struct Feature {
        switch_::Switch *sw;
        std::array<uint8_t, 9> on;
        std::array<uint8_t, 9> off;
        uint8_t mask;
      };
      // Literal wall-controller captures. Frost was confirmed on main and aux;
      // Night Setback and Silent Mode were captured on aux.
      Feature features[] = {
          {&frost, {0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x02, 0x02, 0xE5},
                   {0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x02, 0x00, 0xE3}, 0x08},
          {&night, {0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x88, 0x08, 0x71},
                   {0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x88, 0x00, 0x69}, 0x20},
          {&silent, {0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x04, 0x04, 0xE9},
                    {0x0C, 0x60, 0x70, 0xE0, 0x01, 0x24, 0x04, 0x00, 0xE5}, 0x10},
      };
      for (auto &feature : features) {
        assert(!feature.sw->state);
        auto expect_command = [&](bool on) {
          auto expected = on ? feature.on : feature.off;
          expected[1] = remote;
          expected.back() = dn_checksum(expected.data(), expected.size() - 1);
          assert(unit.write_queue_.size() == 1 && unit.commands_empty());
          const auto command = unit.write_queue_.front();
          unit.write_queue_.pop();
          assert(std::equal(expected.begin(), expected.end(), command.raw));
        };
        feature.sw->turn_on();
        expect_command(true);  // No accompanying heating-On or setpoint command.
        assert(!feature.sw->state && zone.mode == climate::CLIMATE_MODE_OFF);
        status.raw[7] = feature.mask;
        receive();
        assert(feature.sw->state);
        feature.sw->turn_off();
        expect_command(false);
        assert(feature.sw->state);  // Wait for master feedback, not optimistic state.
        status.raw[7] = 0;
        receive();
        assert(!feature.sw->state);
      }
      unit.set_read_only(true);
      for (auto &feature : features) {
        feature.sw->turn_on();
        feature.sw->turn_off();
        assert(!feature.sw->state);
      }
      assert(unit.write_queue_.empty() && unit.commands_empty());
    }
  }
  // Preserve both existing A0 routes. Silent Mode has no A0 implementation.
  TestEstia a0;
  a0.set_frame_format(FrameFormat::A0);
  ToshibaAbEstiaFrostProtectionSwitch frost(&a0);
  ToshibaAbEstiaNightSetbackSwitch night(&a0);
  ToshibaAbEstiaSilentModeSwitch silent(&a0);
  switch_::Switch *switches[] = {&frost, &night};
  for (size_t index = 0; index < 2; index++) {
    for (bool on : {true, false}) {
      if (on) switches[index]->turn_on(); else switches[index]->turn_off();
      const auto command = a0.pop_command();
      assert(command[9] == 0x03 && command[10] == 0xC4);
      assert(command[11] == (index == 0 ? 0x02 : 0x88));
      assert(command[12] == (on ? (index == 0 ? 0x02 : 0x08) : 0x00));
      assert(a0.commands_empty() && a0.write_queue_.empty());
    }
  }
  silent.turn_on();
  silent.turn_off();
  assert(a0.commands_empty() && a0.write_queue_.empty());
  a0.set_read_only(true);
  frost.turn_on();
  frost.turn_off();
  night.turn_on();
  night.turn_off();
  assert(a0.commands_empty() && a0.write_queue_.empty());
}

static void first_gen_indicator_checks() {
  struct Case {
    uint8_t operation;
    uint8_t features;
    uint8_t activity;
    uint16_t expected;
  };
  // Controller-icon replay cases; expected bits follow the sensor order below.
  const Case cases[] = {
      {0x20, 0x00, 0x00, 0x000},
      {0x20, 0x00, 0x10, 0x001},  // water pump, including run-on with operation Off
      {0x20, 0x00, 0x02, 0x002},  // heating/cooling compressor
      {0x20, 0x00, 0x01, 0x004},  // hydro-unit resistor
      {0x20, 0x00, 0x08, 0x008},  // DHW compressor
      {0x20, 0x00, 0x04, 0x010},  // DHW cylinder resistor
      {0x41, 0x00, 0x80, 0x020},  // external boiler/booster
      {0x41, 0x08, 0x00, 0x000},  // frost protection is reported by its existing switch
      {0x40, 0x08, 0x00, 0x000},  // frost status does not imply heating operation On
      {0x41, 0x10, 0x00, 0x000},  // silent mode is reported by its switch
      {0x41, 0x20, 0x00, 0x000},  // night setback is reported by its switch
      {0xA2, 0x40, 0x00, 0x000},  // DHW boost is reported by its existing switch
      {0xA2, 0x80, 0x00, 0x000},  // antibacterial programme is reported by its existing switch
      {0x45, 0x00, 0x00, 0x040},  // test-mode wrench and flashing Zone 1
      {0x40, 0x20, 0x00, 0x000},  // enabled setting survives operation Off
      {0xC0, 0x80, 0x00, 0x000},  // enabled setting is not an active DHW cycle
      {0x45, 0xF8, 0x9F, 0x07F},  // all known flags remain independent
      {0x59, 0x07, 0x60, 0x000},  // unknown flags and Auto are not new indicators
  };
  for (bool full_status : {false, true}) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    unit.set_frame_format(FrameFormat::ESTIA);
    unit.set_master_address(0x70);
    unit.set_read_only(true);
    std::array<binary_sensor::BinarySensor, 7> sensors;
    ToshibaAbEstiaDhwBoostSwitch dhw_boost(&unit);
    ToshibaAbEstiaAntibacteriaSwitch antibacteria(&unit);
    ToshibaAbEstiaFrostProtectionSwitch frost_protection(&unit);
    ToshibaAbEstiaNightSetbackSwitch night_setback(&unit);
    ToshibaAbEstiaSilentModeSwitch silent_mode(&unit);
    const std::array<switch_::Switch *, 5> switches{
        &dhw_boost, &antibacteria, &frost_protection, &night_setback, &silent_mode};
    const std::array<uint8_t, 5> switch_masks{0x40, 0x80, 0x08, 0x20, 0x10};
    std::array<optional<bool>, 5> reported_switch_states{};
    for (size_t index = 0; index < switches.size(); index++) {
      switches[index]->add_on_state_callback(
          [&, index](bool state) { reported_switch_states[index] = state; });
    }
    unit.set_dhw_boost_switch(&dhw_boost);
    unit.set_antibacteria_switch(&antibacteria);
    unit.set_frost_protection_switch(&frost_protection);
    unit.set_night_setback_switch(&night_setback);
    unit.set_silent_mode_switch(&silent_mode);
    unit.set_waterpump_active_binary_sensor(&sensors[0]);
    unit.set_heating_cooling_compressor_active_binary_sensor(&sensors[1]);
    unit.set_heating_resistor_active_binary_sensor(&sensors[2]);
    unit.set_dhw_compressor_active_binary_sensor(&sensors[3]);
    unit.set_dhw_resistor_active_binary_sensor(&sensors[4]);
    unit.set_heating_external_booster_active_binary_sensor(&sensors[5]);
    unit.set_test_mode_active_binary_sensor(&sensors[6]);
    for (const auto &sensor : sensors) assert(!sensor.has_state());
    for (const auto &state : reported_switch_states) assert(!state.has_value());
    for (const auto &test : cases) {
      auto status = first_gen_status(test.operation, false, test.activity);
      status.raw[7] = test.features;
      const size_t checksum_index = full_status ? 17 : 13;
      if (!full_status) {
        status.raw[0] = 0x11;
        status.raw[4] = 0xC0;
      }
      status.raw[checksum_index] = dn_checksum(status.raw, checksum_index);
      assert(unit.receive_data_frame(&status));
      uint16_t actual = 0;
      for (size_t index = 0; index < sensors.size(); index++) {
        assert(sensors[index].has_state());
        if (sensors[index].state) actual |= 1U << index;
      }
      assert(actual == test.expected);
      // ESPHome 2026.9.1 publishes callbacks without setting Switch::has_state().
      for (size_t index = 0; index < switches.size(); index++) {
        assert(reported_switch_states[index].has_value());
        assert(reported_switch_states[index].value() == bool(test.features & switch_masks[index]));
        assert(switches[index]->state == bool(test.features & switch_masks[index]));
      }
      status.raw[6] ^= 0x04;
      status.raw[7] ^= 0xF8;
      status.raw[8] ^= 0x9F;
      unit.receive_data_frame(&status);  // corrupted checksum
      status.raw[1] = 0x71;
      status.raw[checksum_index] = dn_checksum(status.raw, checksum_index);
      unit.receive_data_frame(&status);  // valid checksum, different source
      for (size_t index = 0; index < sensors.size(); index++)
        assert(sensors[index].state == bool(test.expected & (1U << index)));
      for (size_t index = 0; index < switches.size(); index++) {
        assert(reported_switch_states[index].value() == bool(test.features & switch_masks[index]));
        assert(switches[index]->state == bool(test.features & switch_masks[index]));
      }
    }
    assert(uart.transmitted == 0 && unit.commands_empty());
  }
}

static void first_gen_dhw_demand_checks() {
  RecordingUart uart;
  TestEstia unit;
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::ESTIA);
  unit.set_master_address(0x70);
  unit.set_read_only(true);
  ToshibaAbEstiaZoneClimate zone(&unit);
  ToshibaAbEstiaZone1Switch enabled(&unit);
  binary_sensor::BinarySensor dhw_resistor, dhw_compressor;
  unit.set_zone1_climate(&zone);
  unit.set_zone1_switch(&enabled);
  // Exercise the retained C++ setter aliases against the canonical DHW indicators.
  unit.set_hotwater_resistor_heating_binary_sensor(&dhw_resistor);
  unit.set_hotwater_pump_heating_binary_sensor(&dhw_compressor);
  for (bool automatic : {false, true}) {
    for (bool dhw : {false, true}) {
      for (bool zone_on : {false, true}) {
        for (uint8_t activity : {0x00, 0x04, 0x08, 0x0C}) {
          auto status = first_gen_status((zone_on ? 1 : 0) | (dhw ? 2 : 0), automatic, activity);
          assert(unit.receive_data_frame(&status));
          assert(unit.mode == (dhw ? climate::CLIMATE_MODE_HEAT : climate::CLIMATE_MODE_OFF));
          assert(enabled.state == zone_on);
          assert(zone.mode == (!zone_on ? climate::CLIMATE_MODE_OFF
                              : automatic ? climate::CLIMATE_MODE_AUTO : climate::CLIMATE_MODE_HEAT));
          assert(dhw_resistor.has_state() && dhw_resistor.state == bool(activity & 0x04));
          assert(dhw_compressor.has_state() && dhw_compressor.state == bool(activity & 0x08));
          near(unit.target_temperature, 65); near(zone.target_temperature, 45);
        }
      }
    }
  }
  assert(uart.transmitted == 0 && unit.write_queue_.empty() && unit.commands_empty());
}

// Captured HM keep-alive from indoor unit 0x00, CRC-16/MCRF4XX trailer included.
static const std::vector<uint8_t> HM_MASTER_PING{0xA0, 0x00, 0x10, 0x07, 0x00, 0x08, 0x00,
                                                 0x00, 0xFE, 0x00, 0x8A, 0x75, 0x05};

// Decode an HM wire frame with the production reader.
static DataFrame hm_wire_frame(const std::vector<uint8_t> &wire) {
  DataFrameReader reader;
  reader.set_frame_format(FrameFormat::HM);
  for (size_t i = 0; i < wire.size(); ++i) assert(reader.put(wire[i]) == (i + 1 == wire.size()));
  return reader.frame;
}

static DataFrame master_keepalive(FrameFormat format) {
  DataFrame f{};
  if (format == FrameFormat::A0) {
    f = frame(0x10, 0x008A, 9);
    f.raw[3] = 0x08;
    f.raw[6] = 0xFE;
    const auto crc = f.calculate_estia_crc();
    f.raw[9] = crc >> 8; f.raw[10] = crc;
  } else if (format == FrameFormat::TU2C || format == FrameFormat::ESTIA) {
    f.set_tu2c(true);
    const uint8_t bytes[] = {0x0A, uint8_t(format == FrameFormat::TU2C ? 0x90 : 0x70),
                             0xFF, 0xFF, 0x00, 0x3A, 0x00};
    std::copy(std::begin(bytes), std::end(bytes), f.raw);
    f.raw[6] = dn_checksum(f.raw, 6);
  } else if (format == FrameFormat::HM) {
    // The HM wire reader validates the CRC-16 trailer and canonicalises.
    f = hm_wire_frame(HM_MASTER_PING);
    assert(f.validate_hm_crc16());
  } else {
    f.source = 0x00; f.dest = 0xFE; f.opcode1 = OPCODE_PING; f.data_length = 2;
    f.data[0] = 0x80; f.data[1] = 0x8A;
    f.data[2] = f.calculate_crc();
  }
  return f;
}

static void master_keepalive_silence_checks() {
  TestEstia timing;
  assert(!timing.is_master_keepalive_silence_active_(5000));  // Nothing observed yet.
  for (uint32_t last : {0U, 10000U, UINT32_MAX - 2000U}) {
    timing.last_master_keepalive_ms_ = last;
    assert(!timing.is_master_keepalive_silence_active_(last + 4499));
    assert(timing.is_master_keepalive_silence_active_(last + 4500));
    assert(timing.is_master_keepalive_silence_active_(last + 5000));
    assert(timing.is_master_keepalive_silence_active_(last + 5300));  // Late keepalive.
    assert(timing.is_master_keepalive_silence_active_(last + 5999));
    assert(!timing.is_master_keepalive_silence_active_(last + 6000));
    assert(!timing.is_master_keepalive_silence_active_(last + 10000));
  }
  for (auto format : {FrameFormat::NORMAL, FrameFormat::HM, FrameFormat::TU2C, FrameFormat::ESTIA, FrameFormat::A0}) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    unit.set_frame_format(format);
    // This test isolates existing queued traffic from the separate startup refresh.
    unit.estia_first_gen_fault_refresh_pending_ = false;
    const uint8_t master = format == FrameFormat::TU2C ? 0x90 : format == FrameFormat::ESTIA ? 0x70 : 0x00;
    unit.set_master_address(master);
    unit.set_autonomous(false);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    unit.announce_ack_received_ = true;
    const auto ping = master_keepalive(format);
    assert(unit.receive_data_frame(&ping));
    assert(unit.last_master_keepalive_ms_.has_value());
    // Ordinary master traffic refreshes connectivity, not the periodic phase.
    unit.last_master_keepalive_ms_ = 123456;
    auto other = ping;
    if (format == FrameFormat::A0) {
      other.raw[0] = 0x58;
      const auto crc = other.calculate_estia_crc();
      other.raw[9] = crc >> 8; other.raw[10] = crc;
    } else if (other.is_tu2c()) {
      other.raw[5] = 0x39;
      other.raw[6] = dn_checksum(other.raw, 6);
    } else {
      other.opcode1 = 0x7F;
      other.data[2] = other.calculate_crc();
    }
    assert(unit.receive_data_frame(&other));
    assert(*unit.last_master_keepalive_ms_ == 123456);
    other = ping;
    if (format == FrameFormat::A0) {
      other.raw[4] ^= 1;
      const auto crc = other.calculate_estia_crc();
      other.raw[9] = crc >> 8; other.raw[10] = crc;
    } else if (other.is_tu2c()) {
      other.raw[1] ^= 1;
      other.raw[6] = dn_checksum(other.raw, 6);
    } else {
      other.source ^= 1;
      other.data[2] = other.calculate_crc();
    }
    assert(unit.receive_data_frame(&other));
    assert(*unit.last_master_keepalive_ms_ == 123456);  // Another source cannot rephase us.
    other = ping;
    if (format == FrameFormat::HM) {
      // HM checksums are on the wire: corrupt a payload bit before decoding.
      auto wire = HM_MASTER_PING;
      wire[10] ^= 1;
      other = hm_wire_frame(wire);
    } else {
      const size_t size = other.is_estia() ? other.estia_size() : other.size();
      other.raw[size - 1] ^= 1;
    }
    const uint32_t crc_failures = unit.crc_failure_count_;
    assert(!unit.receive_data_frame(&other));
    assert(unit.crc_failure_count_ == crc_failures + 1);
    assert(*unit.last_master_keepalive_ms_ == 123456);
    auto quiet_bus = [&]() {
      unit.last_received_frame_millis_ = millis() - 1000;
      unit.last_sent_frame_millis_ = millis() - 1000;
      unit.last_tu2c_received_frame_millis_ = millis() - 1000;
      unit.last_tu2c_sent_frame_millis_ = millis() - 1000;
    };
    DataFrame command{};
    command.data_length = 2;
    assert(unit.enqueue_command_(command));
    assert(unit.enqueue_raw_frame_({0xA0, 0x00}));
    quiet_bus();
    unit.last_master_keepalive_ms_ = millis() - 4500;
    unit.loop();
    assert(uart.transmitted == 0 && unit.write_queue_.size() == 1 && unit.raw_write_queue_.size() == 1);
    unit.last_master_keepalive_ms_ = millis() - 6000;
    unit.loop();
    assert(uart.transmitted == 2 && unit.raw_write_queue_.empty() && unit.write_queue_.size() == 1);
    assert(unit.enqueue_raw_frame_({0xA0, 0x00}));
    uart.transmitted = 0;
    assert(unit.receive_data_frame(&ping));
    assert(!unit.is_master_keepalive_silence_active_(millis()));
    unit.last_received_frame_millis_ = millis();
    unit.loop();
    assert(uart.transmitted == 0);  // Existing post-RX silence still applies.
    quiet_bus();
    unit.loop();
    assert(uart.transmitted == 2 && unit.raw_write_queue_.empty() && unit.write_queue_.size() == 1);
    quiet_bus();
    unit.loop();
    assert(uart.transmitted > 2 && unit.write_queue_.empty());  // One frame per TX slot.
    uart.transmitted = 0;
    assert(unit.enqueue_sensor_query_(0x02));
    quiet_bus();
    unit.last_master_keepalive_ms_ = millis() - 4500;
    unit.loop();
    assert(unit.pending_count_ == 1 && !unit.sensor_query_outstanding_ && uart.transmitted == 0);
    assert(unit.receive_data_frame(&ping));
    quiet_bus();
    unit.loop();
    assert(unit.pending_count_ == 0 && unit.sensor_query_outstanding_ && uart.transmitted > 0);
    unit.set_read_only(true); unit.set_read_only(false);  // Clear queues before retry checks.
    uart.transmitted = 0;
    quiet_bus();
    unit.last_master_keepalive_ms_ = millis() - 4500;
    if (format == FrameFormat::A0) {
      unit.estia_pending_cmd_ = {0xA0, 0x00};
      unit.estia_cmd_attempts_ = 1;
      unit.estia_cmd_sent_ms_ = millis() - 4000;
      unit.loop();
      assert(unit.estia_cmd_attempts_ == 1 && unit.raw_write_queue_.empty() && uart.transmitted == 0);
      assert(unit.receive_data_frame(&ping));
      quiet_bus(); unit.loop();
      assert(unit.estia_cmd_attempts_ == 2 && unit.raw_write_queue_.size() == 1);
      unit.loop();
      assert(uart.transmitted == 2);
    } else {
      unit.last_unconfirmed_command_ = command;
      unit.last_unconfirmed_command_attempts_ = 1;
      unit.last_unconfirmed_command_sent_ms_ = millis() - 1000;
      unit.loop();
      assert(unit.last_unconfirmed_command_attempts_ == 1 && uart.transmitted == 0);
      assert(unit.receive_data_frame(&ping));
      quiet_bus(); unit.loop();
      assert(unit.last_unconfirmed_command_attempts_ == 2 && uart.transmitted > 0);
    }
    unit.set_master_address(master);
    assert(!unit.last_master_keepalive_ms_.has_value());
    assert(unit.receive_data_frame(&ping));
    unit.set_frame_format(format);
    assert(!unit.last_master_keepalive_ms_.has_value());
  }
}

// Some units ACK with four bytes and echo the command's opcode2 in the last one.
static void four_byte_command_ack_checks() {
  const std::vector<uint8_t> command{0x40, 0x03, 0x11, 0x0B, 0x08, 0x4C, 0x09, 0x2A,
                                     0x6A, 0x00, 0x55, 0x55, 0x00, 0x00, 0x00, 0x54};
  const std::vector<std::pair<std::vector<uint8_t>, bool>> replies{
      {{0x03, 0x40, 0x18, 0x04, 0x80, 0xA1, 0x00, 0x4C, 0x32}, true},
      {{0x03, 0x40, 0x18, 0x02, 0x80, 0xA1, 0x78}, true},
      {{0x03, 0x40, 0x18, 0x04, 0x80, 0xA1, 0x00, 0x41, 0x3F}, false},  // Different opcode2.
      {{0x03, 0x40, 0x18, 0x04, 0x80, 0xA2, 0x00, 0x4C, 0x31}, false},  // Not an ACK.
      {{0x03, 0x41, 0x18, 0x04, 0x80, 0xA1, 0x00, 0x4C, 0x33}, false}};  // Another remote.
  for (const auto &reply : replies) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    unit.set_frame_format(FrameFormat::HM);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    unit.set_autonomous(false);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    auto quiet = [&]() {
      unit.last_received_frame_millis_ = millis() - 1000;
      unit.last_sent_frame_millis_ = millis() - 1000;
    };
    quiet();
    assert(unit.enqueue_command_(hm_wire_frame(command)));
    unit.loop();
    assert(unit.last_unconfirmed_command_.has_value() && unit.last_unconfirmed_command_attempts_ == 1);
    assert(uart.writes.size() == 1 && uart.writes.back() == command);

    const auto ack = hm_wire_frame(reply.first);
    assert(unit.receive_data_frame(&ack));
    assert(unit.last_unconfirmed_command_.has_value() == !reply.second);
    if (reply.second) {
      // No resend once the ACK timeout would have passed.
      quiet();
      unit.last_unconfirmed_command_sent_ms_ = millis() - 1000;
      unit.loop();
      assert(uart.writes.size() == 1);
    }
  }
}

static void a0_restored_slider_checks() {
  uint32_t preference_key = 0x29100001;
  for (float saved : {6.0f, 0.0f, NAN, 16.0f}) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    unit.set_frame_format(FrameFormat::A0);
    unit.set_demand_enabled(true);
    unit.set_autonomous(false);
    template_::TemplateNumber slider;
    slider.object_id_hash_ = preference_key++;
    slider.traits.set_min_value(0);
    slider.traits.set_max_value(15);
    slider.traits.set_step(1);
    slider.set_restore_value(true);
    slider.set_optimistic(true);
    slider.add_on_state_callback([&](float value) {
      if (std::isfinite(value) && value >= 0 && value <= 15)
        unit.send_estia_demand(static_cast<uint8_t>(value));
    });
    auto preference = slider.make_entity_preference<float>();
    assert(preference.save(&saved));
    slider.setup();  // Actual ESPHome restoration publishes state; no bus report is needed.
    if (!std::isfinite(saved) || saved > 15) {
      assert(!unit.estia_demand_value_.has_value() && unit.commands_empty());
      continue;
    }
    assert(unit.estia_demand_value_ == static_cast<uint8_t>(saved));
    unit.setup();  // Number setup precedes the climate component's setup.
    assert(unit.estia_demand_value_ == static_cast<uint8_t>(saved));
    assert(unit.pop_command()[11] == static_cast<uint8_t>(saved));
    unit.send_estia_demand_heartbeat();
    assert(unit.commands_empty());  // Startup silence still applies.
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    unit.send_estia_demand_heartbeat();
    assert(unit.pop_command()[12] == static_cast<uint8_t>(saved));
    slider.make_call().set_value(5).perform();  // Same on_value hook handles ordinary changes.
    assert(unit.pop_command()[11] == 5);
    float persisted;
    assert(preference.load(&persisted) && persisted == 5);
    assert(uart.transmitted == 0);  // Only queued; the regular TX gate remains responsible.
  }
}

static DataFrame a0_demand_report(uint8_t type, uint8_t ai1, uint8_t ai2 = 0, uint8_t ai3 = 0,
                                 uint16_t source = 0x0800, uint16_t destination = 0x00FE) {
  const size_t end = type == 0x58 ? 15 : type == 0x55 ? 14 : 12;
  auto f = frame(type, type == 0x11 ? 0x005F : 0x009F, end);
  f.raw[3] = source >> 8; f.raw[4] = source;
  f.raw[5] = destination >> 8; f.raw[6] = destination;
  if (type == 0x58) {
    // Master echo layout reported in #197: AI1 at payload[0], AI2/3 at [4]/[5].
    f.raw[9] = ai1; f.raw[10] = 0; f.raw[11] = 137;
    f.raw[13] = ai2; f.raw[14] = ai3;
  } else if (type == 0x55) {
    f.raw[9] = 0; f.raw[10] = ai1; f.raw[11] = 0x14;
    f.raw[12] = ai2; f.raw[13] = ai3;
  } else {
    f.raw[9] = ai1; f.raw[10] = ai2; f.raw[11] = ai3;
  }
  const auto crc = f.calculate_estia_crc();
  f.raw[end] = crc >> 8; f.raw[end + 1] = crc;
  return f;
}

static void a0_demand_startup_checks() {
  RecordingUart uart;
  TestEstia unit;
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::A0);
  unit.set_autonomous(false);
  unit.set_demand_enabled(true);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  unit.estia_last_demand_heartbeat_ms_ = millis() - 5000;
  sensor::Sensor reported;
  unit.set_demand_sensor(&reported);
  unit.loop();
  unit.send_estia_demand_heartbeat();
  assert(!unit.estia_demand_value_.has_value() && !reported.has_state());
  assert(unit.commands_empty() && uart.transmitted == 0);  // Never bootstrap by sending zero.
  auto invalid = a0_demand_report(0x58, 6);
  invalid.raw[16] ^= 1;
  assert(!unit.receive_data_frame(&invalid));
  for (auto wrong : {a0_demand_report(0x58, 6, 0, 0, 0x0801),
                     a0_demand_report(0x58, 6, 0, 0, 0x0800, 0x0099),
                     a0_demand_report(0x55, 6, 0, 0, 0x0042, 0x0800),
                     a0_demand_report(0x11, 6, 0, 0, 0x0041, 0x0801),
                     a0_demand_report(0x58, 16), a0_demand_report(0x58, 6, 16),
                     a0_demand_report(0x58, 6, 0, 16)}) {
    assert(unit.receive_data_frame(&wrong));
    assert(!unit.estia_demand_value_.has_value());
  }
  for (uint8_t type : {0x58, 0x55, 0x11}) {
    auto short_reply = frame(type, type == 0x11 ? 0x005F : 0x009F, 10);
    short_reply.raw[3] = type == 0x58 ? 0x08 : 0x00;
    short_reply.raw[4] = type == 0x58 ? 0x00 : 0x41;
    short_reply.raw[5] = type == 0x58 ? 0x00 : 0x08;
    short_reply.raw[6] = type == 0x58 ? 0xFE : 0x00;
    short_reply.raw[9] = 6;
    const auto crc = short_reply.calculate_estia_crc();
    short_reply.raw[10] = crc >> 8; short_reply.raw[11] = crc;
    assert(unit.receive_data_frame(&short_reply));
    assert(!unit.estia_demand_value_.has_value());
  }
  acknowledge(unit, 0x005F);
  assert(!unit.estia_demand_value_.has_value());  // An ACK contains no demand value.
  auto echo = a0_demand_report(0x58, 6, 3, 4);
  assert(unit.receive_data_frame(&echo));
  assert(unit.estia_demand_value_ == 6);
  near(reported.state, 6);
  unit.loop();
  auto heartbeat = unit.pop_command();
  assert(heartbeat[2] == 0x55 && heartbeat[12] == 6 && heartbeat[14] == 3 && heartbeat[15] == 4);
  assert(unit.commands_empty());
  unit.send_estia_demand(0);  // Explicit zero is a real request, not unknown.
  auto command = unit.pop_command();
  assert(command[2] == 0x11 && command[11] == 0 && command[12] == 3 && command[13] == 4);
  assert(unit.receive_data_frame(&echo));
  assert(unit.estia_demand_value_ == 0);  // Older echo must not overwrite a pending request.
  unit.send_estia_demand_heartbeat();
  heartbeat = unit.pop_command();
  assert(heartbeat[12] == 0);
  acknowledge(unit, 0x005F);
  echo = a0_demand_report(0x58, 0, 3, 4);
  assert(unit.receive_data_frame(&echo));
  near(reported.state, 0);
  unit.set_read_only(true);
  echo = a0_demand_report(0x58, 7, 3, 4);
  assert(unit.receive_data_frame(&echo));
  unit.send_estia_demand(5);
  unit.send_estia_demand_heartbeat();
  assert(unit.estia_demand_value_ == 7 && unit.commands_empty());
  unit.set_read_only(false);
  unit.send_estia_demand_heartbeat();
  heartbeat = unit.pop_command();
  assert(heartbeat[12] == 7);
  unit.set_demand_enabled(false);
  unit.send_estia_demand_heartbeat();
  assert(unit.commands_empty());
  // Preserve the two interface-originated layouts and configured master address.
  for (uint8_t type : {0x55, 0x11, 0x58}) {
    TestEstia observer;
    observer.set_frame_format(FrameFormat::A0);
    observer.set_master_address(0x01);
    auto f = a0_demand_report(type, 9, 2, 1, type == 0x58 ? 0x0801 : 0x0041,
                             type == 0x58 ? 0x00FE : 0x0801);
    assert(observer.receive_data_frame(&f));
    assert(observer.estia_demand_value_ == 9 && observer.estia_demand_ai2_ == 2 && observer.estia_demand_ai3_ == 1);
  }
  TestEstia explicit_request;
  explicit_request.set_frame_format(FrameFormat::A0);
  explicit_request.send_estia_demand(6);
  assert(explicit_request.estia_demand_value_ == 6 && !explicit_request.commands_empty());
  TestEstia booting;
  booting.set_frame_format(FrameFormat::A0);
  booting.set_demand_enabled(true);
  booting.boot_millis_ = millis();
  auto initial = a0_demand_report(0x58, 6);
  assert(booting.receive_data_frame(&initial));
  booting.send_estia_demand_heartbeat();
  assert(booting.commands_empty());  // Do not queue stale heartbeats during startup silence.
  initial = a0_demand_report(0x58, 7);
  assert(booting.receive_data_frame(&initial));
  booting.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  booting.send_estia_demand_heartbeat();
  assert(booting.pop_command()[12] == 7);
  for (auto format : {FrameFormat::NORMAL, FrameFormat::HM, FrameFormat::TU2C, FrameFormat::ESTIA}) {
    TestEstia other;
    other.set_frame_format(format);
    other.set_demand_enabled(true);
    other.send_estia_demand(6);
    other.send_estia_demand_heartbeat();
    assert(!other.estia_demand_value_.has_value() && other.commands_empty() && other.write_queue_.empty());
  }
}

static void first_gen_fault_refresh_checks() {
  RecordingUart uart;
  TestEstia unit;
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::ESTIA);
  unit.set_autonomous(false);
  unit.set_ping_enabled(false);  // Refresh is independent of regular keepalives.
  text_sensor::TextSensor code;
  binary_sensor::BinarySensor active;
  unit.set_fault_code_text_sensor(&code);
  unit.set_fault_active_binary_sensor(&active);
  unit.setup();
  assert(code.has_state() && code.state == "None" && active.has_state() && !active.state);
  auto quiet = [&]() {
    unit.last_received_frame_millis_ = millis() - 1000;
    unit.last_sent_frame_millis_ = millis() - 1000;
    unit.last_tu2c_received_frame_millis_ = millis() - 1000;
    unit.last_tu2c_sent_frame_millis_ = millis() - 1000;
  };
  auto tick = [&]() { quiet(); unit.loop(); };
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  tick();
  assert(uart.writes.empty());  // No master traffic or confirmation yet.
  auto status = first_gen_status(0x40, false, 0);
  assert(unit.receive_data_frame(&status));
  tick();
  assert(uart.writes.empty());  // Status alone does not confirm a master address.
  auto alive = master_keepalive(FrameFormat::ESTIA);
  assert(unit.receive_data_frame(&alive));
  unit.boot_millis_ = millis();
  tick();
  assert(uart.writes.empty());  // Existing startup listening period.
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  unit.set_read_only(true);
  tick();
  assert(uart.writes.empty() && unit.estia_first_gen_fault_refresh_pending_);
  unit.set_read_only(false);
  unit.remote_address_available_ = false;
  tick();
  assert(uart.writes.empty());
  unit.remote_address_available_ = true;
  unit.handle_remote_address_collision_(0x60, "test");
  assert(unit.remote_address_ == 0x61);
  unit.last_master_keepalive_ms_ = millis() - 4500;
  tick();
  assert(uart.writes.empty());  // Same pre-keepalive hold-off as other traffic.
  unit.last_master_keepalive_ms_ = millis() - 6000;
  tick();
  const std::vector<uint8_t> expected{0xF0, 0xF0, 0x0A, 0x61, 0x70, 0xE0, 0x61, 0x29, 0x45, 0xA0};
  assert(uart.writes.size() == 1 && uart.writes.back() == expected);
  assert(!unit.estia_first_gen_fault_refresh_pending_ && !unit.last_unconfirmed_command_.has_value());
  assert(code.state == "None" && !active.state);  // Sending is not a report.
  for (int i = 0; i < 4; i++) {
    assert(unit.receive_data_frame(&alive));
    tick();
  }
  assert(uart.writes.size() == 1);  // No periodic polling or ACK-driven retries.
  DataFrame report{};
  report.set_tu2c(true);
  const uint8_t fault[] = {0x0C, 0x70, 0xFF, 0xE0, 0xA0, 0x29, 0x70, 0x77, 0x0B};
  std::copy(std::begin(fault), std::end(fault), report.raw);
  assert(unit.receive_data_frame(&report));
  assert(code.state == "F23" && active.state);
  unit.last_master_alive_millis_ = millis() - LAST_ALIVE_TIMEOUT_MILLIS - 1;
  tick(); tick();
  assert(uart.writes.size() == 1 && !code.has_state() && !active.has_state());
  assert(unit.estia_first_gen_fault_refresh_pending_);
  assert(unit.receive_data_frame(&status));
  tick();
  assert(uart.writes.size() == 2 && uart.writes.back() == expected);
  assert(!code.has_state() && !active.has_state());  // Recovery/query is not an all-clear.
  report.raw[7] = 0;
  report.raw[8] = dn_checksum(report.raw, 8);
  assert(unit.receive_data_frame(&report));
  assert(code.has_state() && code.state == "None" && active.has_state() && !active.state);
  tick();
  assert(uart.writes.size() == 2);
  // Recovery can arrive before loop() gets a chance to observe the timeout.
  unit.last_master_alive_millis_ = millis() - LAST_ALIVE_TIMEOUT_MILLIS - 1;
  assert(unit.receive_data_frame(&status));
  assert(!code.has_state() && !active.has_state());
  tick();
  assert(uart.writes.size() == 3);
  // A returning fault report must be decoded after invalidating the stale state.
  unit.last_master_alive_millis_ = millis() - LAST_ALIVE_TIMEOUT_MILLIS - 1;
  report.raw[7] = 0x77; report.raw[8] = dn_checksum(report.raw, 8);
  assert(unit.receive_data_frame(&report));
  assert(code.has_state() && code.state == "F23" && active.has_state() && active.state);
  unit.set_read_only(true);
  tick();
  assert(uart.writes.size() == 3 && unit.estia_first_gen_fault_refresh_pending_);
  unit.set_read_only(false);
  tick();
  assert(uart.writes.size() == 4);
  // A configured master and fixed controller address are used on the wire.
  TestEstia configured;
  RecordingUart configured_uart;
  configured.set_uart_parent(&configured_uart);
  configured.set_frame_format(FrameFormat::ESTIA);
  configured.set_master_address(0x71);
  configured.set_remote_address(0x63);
  configured.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  alive.raw[1] = 0x71; alive.raw[6] = dn_checksum(alive.raw, 6);
  assert(configured.receive_data_frame(&alive));
  configured.last_received_frame_millis_ = millis() - 1000;
  configured.last_sent_frame_millis_ = millis() - 1000;
  configured.last_tu2c_received_frame_millis_ = millis() - 1000;
  configured.last_tu2c_sent_frame_millis_ = millis() - 1000;
  configured.loop();
  const std::vector<uint8_t> custom{0xF0, 0xF0, 0x0A, 0x63, 0x71, 0xE0, 0x61, 0x29, 0x48, 0xA0};
  assert(configured_uart.writes.size() == 1 && configured_uart.writes.back() == custom);
  // Other frame formats cannot send this query, even with all flags set.
  for (auto format : {FrameFormat::NORMAL, FrameFormat::HM, FrameFormat::TU2C, FrameFormat::A0}) {
    TestEstia other;
    RecordingUart other_uart;
    other.set_uart_parent(&other_uart);
    other.set_frame_format(format);
    other.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    other.master_address_confirmed_ = true;
    other.estia_first_gen_master_online_ = true;
    other.last_master_alive_millis_ = millis();
    other.loop();
    assert(other_uart.writes.empty());
  }
}

static void first_gen_fault_checks() {
  for (bool read_only : {false, true}) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    unit.set_frame_format(FrameFormat::ESTIA);
    unit.set_remote_address(0x61);
    unit.set_read_only(read_only);
    text_sensor::TextSensor code;
    binary_sensor::BinarySensor active, remote_error;
    unit.set_fault_code_text_sensor(&code);
    unit.set_fault_active_binary_sensor(&active);
    unit.set_remote_error_binary_sensor(&remote_error);
    unit.setup();
    assert(unit.last_master_alive_millis_ == 0);  // Boot default is not a received report.
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    unit.loop();
    assert(code.has_state() && code.state == "None");
    assert(active.has_state() && !active.state);  // No report is needed at boot.
    unsigned publications = 0;
    code.add_on_state_callback([&](const std::string &) { ++publications; });
    auto expect = [&](const char *value, bool fault) {
      assert(code.has_state() && code.state == value);
      assert(active.has_state() && active.state == fault);
    };
    // Actual Series 5 captures: announcements, responses to a wall controller,
    // and unsolicited all-clear announcements. All use the real CRC receive path.
    const uint8_t captures[][9] = {
        {0x0C, 0x70, 0xFF, 0xE0, 0xC0, 0x29, 0x70, 0x01, 0xB5},
        {0x0C, 0x70, 0xFF, 0xE0, 0xA0, 0x29, 0x70, 0x01, 0x95},
        {0x0C, 0x70, 0xFF, 0xE0, 0xC0, 0x29, 0x70, 0x00, 0xB4},
        {0x0C, 0x70, 0xFF, 0xE0, 0xC0, 0x29, 0x70, 0x77, 0x2B},
        {0x0C, 0x70, 0xFF, 0xE0, 0xA0, 0x29, 0x70, 0x77, 0x0B},
        {0x0C, 0x70, 0xFF, 0xE0, 0xA0, 0x29, 0x70, 0x00, 0x94},
        {0x0C, 0x70, 0xFF, 0xE0, 0xA0, 0x29, 0x70, 0x49, 0xDD},
    };
    const char *expected[] = {"A01", "A01", "None", "F23", "F23", "None", "E09"};
    for (size_t i = 0; i < 7; ++i) {
      DataFrame f{};
      f.set_tu2c(true);
      std::copy(std::begin(captures[i]), std::end(captures[i]), f.raw);
      assert(unit.receive_data_frame(&f));
      expect(expected[i], captures[i][7] != 0);
      unit.loop();
      assert(uart.transmitted == 0 && unit.write_queue_.empty() && unit.commands_empty());
    }
    const auto previous_publications = publications;
    DataFrame report{};
    report.set_tu2c(true);
    std::copy(std::begin(captures[6]), std::end(captures[6]), report.raw);
    assert(unit.receive_data_frame(&report));
    assert(publications == previous_publications);  // Suppress duplicate updates.
    auto bad = report;
    bad.raw[7] = 0;
    assert(!unit.receive_data_frame(&bad));
    expect("E09", true);
    for (unsigned changed_byte : {1, 2, 3, 4, 5}) {
      bad = report;
      bad.raw[7] = 0;
      bad.raw[changed_byte] ^= 1;
      bad.raw[8] = dn_checksum(bad.raw, 8);
      assert(unit.receive_data_frame(&bad));
      expect("E09", true);
    }
    bad = report;
    bad.raw[0] = 0x0B;
    bad.raw[7] = dn_checksum(bad.raw, 7);
    assert(unit.receive_data_frame(&bad));  // Missing code is not an all-clear.
    expect("E09", true);
    auto status = first_gen_status(0x40, false, 0);
    assert(unit.receive_data_frame(&status));
    expect("E09", true);  // Ordinary status cannot clear the separate fault state.
    DataFrame remote{};
    remote.set_tu2c(true);
    const uint8_t remote_bytes[] = {0x0B, 0x60, 0x70, 0xE0, 0x61, 0x31, 0x00, 0x4D};
    std::copy(std::begin(remote_bytes), std::end(remote_bytes), remote.raw);
    remote.raw[6] = 0x49;
    remote.raw[7] = dn_checksum(remote.raw, 7);
    assert(unit.receive_data_frame(&remote));
    assert(remote_error.has_state() && remote_error.state);
    remote.raw[6] = 0;
    remote.raw[7] = dn_checksum(remote.raw, 7);
    assert(unit.receive_data_frame(&remote));
    assert(remote_error.has_state() && !remote_error.state);
    expect("E09", true);  // Remote-controller status is independent.
    report.raw[7] = 0x34;
    report.raw[8] = dn_checksum(report.raw, 8);
    assert(unit.receive_data_frame(&report));
    expect("0x34", true);
    unit.last_master_alive_millis_ = millis() - LAST_ALIVE_TIMEOUT_MILLIS - 1;
    unit.loop(); unit.loop();
    assert(!code.has_state() && !active.has_state());
    assert(unit.receive_data_frame(&status));
    assert(!code.has_state() && !active.has_state());  // Reconnection is not a clear.
    assert(unit.receive_data_frame(&report));
    expect("0x34", true);  // Identical fault must republish after a timeout.
    report.raw[7] = 0;
    report.raw[8] = dn_checksum(report.raw, 8);
    assert(unit.receive_data_frame(&report));
    expect("None", false);
    assert(uart.transmitted == 0 && unit.write_queue_.empty() && unit.commands_empty());
  }
  // Honor an explicitly configured master instead of assuming address 0x70.
  TestEstia configured;
  configured.set_frame_format(FrameFormat::ESTIA);
  configured.set_master_address(0x71);
  text_sensor::TextSensor code;
  configured.set_fault_code_text_sensor(&code);
  DataFrame report{};
  report.set_tu2c(true);
  const uint8_t bytes[] = {0x0C, 0x71, 0xFF, 0xE0, 0xC0, 0x29, 0x70, 0x77, 0x00};
  std::copy(std::begin(bytes), std::end(bytes), report.raw);
  report.raw[8] = dn_checksum(report.raw, 8);
  assert(configured.receive_data_frame(&report));
  assert(code.has_state() && code.state == "F23");
}

static void read_only_transmission_checks() {
  for (auto format : {FrameFormat::A0, FrameFormat::NORMAL, FrameFormat::HM,
                      FrameFormat::TU2C, FrameFormat::ESTIA}) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    unit.set_frame_format(format);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    unit.last_received_frame_millis_ = millis() - 1000;
    unit.last_sent_frame_millis_ = millis() - 1000;
    unit.set_autonomous(true);
    unit.demand_enabled_ = true;
    unit.estia_last_e8c0_ms_ = millis() - 30000;
    unit.estia_last_e8c1_ms_ = millis() - 60000;
    unit.estia_last_demand_heartbeat_ms_ = millis() - 5000;
    DataFrame command{};
    command.data_length = 2;
    assert(unit.enqueue_command_(command));
    assert(unit.enqueue_raw_frame_({0xA0, 0x00}));
    assert(unit.enqueue_sensor_query_(0x02));
    unit.last_unconfirmed_command_ = command;
    unit.estia_pending_cmd_ = {0xA0, 0x00};
    unit.estia_cmd_attempts_ = 1;
    unit.set_read_only(true);
    assert(unit.write_queue_.empty() && unit.commands_empty());
    assert(unit.pending_count_ == 0);
    assert(!unit.last_unconfirmed_command_.has_value());
    assert(unit.estia_pending_cmd_.empty());
    assert(!unit.enqueue_command_(command));
    assert(!unit.enqueue_sensor_query_(0x02));
    assert(!unit.send_raw_frame_from_text("A0:00"));
    unit.send_estia_data_request(0xC0);
    unit.send_estia_data_request(0xC1);
    unit.send_estia_demand_heartbeat();
    const uint8_t tracked[] = {0xA0, 0x00};
    unit.send_estia_tracked_(tracked, sizeof(tracked), 0x0041);
    assert(unit.commands_empty() && unit.estia_pending_cmd_.empty());
    unit.loop();
    assert(uart.transmitted == 0);
    assert(unit.commands_empty());
    // Even an already-populated queue cannot bypass the final TX guard.
    unit.raw_write_queue_.push({0xA0, 0x00});
    unit.write_queue_.push(command);
    unit.loop();
    assert(uart.transmitted == 0);
    unit.set_read_only(true);
    unit.set_read_only(false);
    unit.set_autonomous(false);
    unit.demand_enabled_ = false;
    unit.loop();
    assert(uart.transmitted == 0);
    assert(unit.send_raw_frame_from_text("A0:00"));
    unit.loop();
    assert(uart.transmitted == 2);
  }
}

static void command_retry_checks() {
  for (auto format : {FrameFormat::NORMAL, FrameFormat::HM, FrameFormat::TU2C, FrameFormat::ESTIA}) {
    for (uint8_t power : {0, 1}) {
      RecordingUart uart;
      TestEstia unit;
      unit.set_uart_parent(&uart);
      unit.set_frame_format(format);
      unit.set_autonomous(false);
      unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
      unit.tcc_state.power = !power;
      unit.tcc_state.mode = MODE_HEAT;
      unit.tcc_state.target_temp = 20;
      auto requested = unit.tcc_state;
      requested.power = power;
      auto commands = unit.create_commands(&requested);
      if (format == FrameFormat::ESTIA) {
        if (power) unit.send_estia_first_gen_dhw_on();
        else unit.send_estia_first_gen_dhw_off();
        assert(unit.write_queue_.size() == 1);
        commands = {unit.write_queue_.front()};
        unit.write_queue_.pop();
      }
      assert(commands.size() == 1 && unit.should_track_command_ack_(commands[0]));
      const auto command = commands[0];
      auto quiet = [&]() {
        unit.last_received_frame_millis_ = millis() - 1000;
        unit.last_sent_frame_millis_ = millis() - 1000;
        unit.last_tu2c_received_frame_millis_ = millis() - 1000;
        unit.last_tu2c_sent_frame_millis_ = millis() - 1000;
      };
      auto start = [&]() {
        quiet();
        assert(unit.enqueue_command_(command));
        unit.loop();
        assert(unit.last_unconfirmed_command_.has_value());
        assert(unit.last_unconfirmed_command_attempts_ == 1);
      };
      start();
      const auto wire_command = uart.writes.back();
      const size_t first_write = uart.writes.size();
      // Timeout starts at zero too, and subtraction remains valid across rollover.
      unit.last_unconfirmed_command_sent_ms_ = 0;
      assert(!unit.command_ack_timeout_elapsed_(199));
      assert(unit.command_ack_timeout_elapsed_(200));
      unit.last_unconfirmed_command_sent_ms_ = UINT32_MAX - 99;
      assert(!unit.command_ack_timeout_elapsed_(99));
      assert(unit.command_ack_timeout_elapsed_(100));

      auto seal = [](DataFrame &frame) {
        const size_t n = frame.size();
        if (frame.is_tu2c()) {
          uint8_t sum = 0;
          for (size_t i = 0; i + 1 < n; ++i) sum += frame.raw[i];
          frame.raw[n - 1] = sum;
        } else {
          frame.raw[n - 1] = frame.calculate_crc();
        }
      };
      DataFrame ack{};
      if (command.is_tu2c()) {
        ack.set_tu2c(true);
        const uint8_t bytes[] = {0x0A, command.raw[2], command.raw[1], command.raw[3], 0x80, 0xA1, 0};
        std::copy(std::begin(bytes), std::end(bytes), ack.raw);
      } else {
        ack.source = command.dest;
        ack.dest = command.source;
        ack.opcode1 = OPCODE_ACK;
        ack.data_length = 2;
        ack.data[0] = 0x80;
        ack.data[1] = OPCODE2_PARAM_ACK;
      }
      seal(ack);
      auto ignored = [&](DataFrame other, bool valid = true) {
        unit.last_unconfirmed_command_sent_ms_ = millis();
        const auto sent_ms = unit.last_unconfirmed_command_sent_ms_;
        assert(unit.receive_data_frame(&other) == valid);
        assert(unit.last_unconfirmed_command_.has_value());
        assert(unit.last_unconfirmed_command_sent_ms_ == sent_ms);
        quiet();
        unit.loop();
        assert(uart.writes.size() == first_write);
      };
      // Valid unrelated ACKs, wrong addresses, status/echo traffic and corrupt ACKs
      // neither complete a command nor trigger an immediate resend.
      auto other = ack;
      other.raw[5] = 0x0C;
      seal(other); ignored(other);
      other = ack; other.raw[command.is_tu2c() ? 1 : 0] ^= 1;
      seal(other); ignored(other);
      other = ack; other.raw[command.is_tu2c() ? 2 : 1] ^= 1;
      seal(other); ignored(other);
      other = ack;
      if (command.is_tu2c()) other.raw[3] ^= 0x20;
      else other.opcode1 = OPCODE_PING;
      seal(other); ignored(other);
      unit.handle_pending_command_ack_(&command);
      assert(unit.last_unconfirmed_command_.has_value());
      other = ack; other.raw[other.size() - 1] ^= 1;
      ignored(other, false);

      // Silent bus: five identical sends total, each with a fresh timeout.
      for (unsigned attempt = 2; attempt <= 5; ++attempt) {
        quiet();
        unit.last_unconfirmed_command_sent_ms_ = millis() - 201;
        unit.loop();
        assert(unit.last_unconfirmed_command_attempts_ == attempt);
        assert(uart.writes.size() == first_write + attempt - 1);
        assert(uart.writes.back() == wire_command);
        assert(!unit.command_ack_timeout_elapsed_(unit.last_unconfirmed_command_sent_ms_ + 199));
      }
      quiet();
      unit.last_unconfirmed_command_sent_ms_ = millis() - 201;
      unit.loop();
      assert(!unit.last_unconfirmed_command_.has_value());
      assert(uart.writes.size() == first_write + 4);

      // A buffered valid ACK wins over an expired timer; subsequent queued
      // commands/raw requests must wait for that ACK, not a telemetry response.
      start();
      const size_t before_ack = uart.writes.size();
      assert(unit.enqueue_command_(command));
      assert(unit.enqueue_raw_frame_({0xA0, 0x00}));
      quiet();
      unit.last_unconfirmed_command_sent_ms_ = millis();
      unit.loop();
      assert(uart.writes.size() == before_ack && !unit.raw_write_queue_.empty());
      assert(unit.write_queue_.size() == 1);
      uart.rx.assign(ack.raw, ack.raw + ack.size());
      if (command.is_tu2c()) {
        uart.rx.insert(uart.rx.begin(), {0xF0, 0xF0});
        uart.rx.push_back(0xA0);
      }
      unit.can_read_packet = true;
      unit.last_unconfirmed_command_sent_ms_ = millis() - 201;
      quiet();
      unit.loop();
      assert(!unit.last_unconfirmed_command_.has_value());
      assert(uart.writes.size() == before_ack);
      assert(unit.write_queue_.size() == 1);
      unit.raw_write_queue_.pop();
      quiet();
      unit.loop();
      assert(uart.writes.size() == before_ack + 1);
      assert(unit.last_unconfirmed_command_attempts_ == 1);
      assert(unit.write_queue_.empty());
      assert(unit.receive_data_frame(&ack));
      quiet();
      unit.last_unconfirmed_command_sent_ms_ = millis() - 201;
      unit.loop();
      assert(uart.writes.size() == before_ack + 1);
    }
  }
}

static void hm_classic_layout_checks() {
  auto hm_unit = [](TestEstia &unit, uint8_t master) {
    unit.set_frame_format(FrameFormat::HM);
    unit.set_master_address(master);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  };
  auto receive = [](TestEstia &unit, const std::vector<uint8_t> &wire) {
    const auto f = hm_wire_frame(wire);
    assert(unit.receive_data_frame(&f));
  };

  // Keep-alive: both framings of the ping, from either indoor unit.
  const std::vector<std::pair<uint8_t, std::vector<uint8_t>>> pings{
      {0x00, HM_MASTER_PING},
      {0x03, {0xA0, 0x00, 0x10, 0x07, 0x00, 0x08, 0x03, 0x00, 0xFE, 0x00, 0x8A, 0x68, 0xC9}},
      {0x00, {0x00, 0xFE, 0x10, 0x02, 0x80, 0x8A, 0xE6}},
      {0x03, {0x03, 0xFE, 0x10, 0x02, 0x80, 0x8A, 0xE5}}};
  for (const auto &ping : pings) {
    TestEstia unit;
    hm_unit(unit, ping.first);
    receive(unit, ping.second);
    assert(unit.last_master_keepalive_ms_.has_value());
  }

  // A wall head's classic extended status on an HM bus, then the HM form.
  {
    TestEstia unit;
    hm_unit(unit, 0x03);
    receive(unit, {0x03, 0xFE, 0x58, 0x1C, 0x80, 0x81, 0x35, 0x84, 0x00, 0x00, 0x68, 0x71, 0xE9, 0x00, 0x50, 0x00,
                   0x00, 0x00, 0x00, 0x00, 0x76, 0x6E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB1});
    assert(unit.mode == climate::CLIMATE_MODE_HEAT);
    near(unit.target_temperature, 17.0f);
    near(unit.current_temperature, 21.5f);
  }
  {
    TestEstia unit;
    hm_unit(unit, 0x00);
    receive(unit, {0xA0, 0x00, 0x58, 0x21, 0x00, 0x08, 0x00, 0x00, 0xFE, 0x00, 0x81, 0x35, 0x44, 0x00,
                   0x00, 0x6A, 0x71, 0xE9, 0x00, 0x55, 0x55, 0x40, 0x00, 0x00, 0x00, 0x76, 0x6E, 0x55,
                   0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x05});
    assert(unit.mode == climate::CLIMATE_MODE_HEAT);
    near(unit.target_temperature, 18.0f);
    near(unit.current_temperature, 21.5f);
  }

  // Announce reply captured on a wall head (0D 08 03, then FE filler) versus the
  // captured busy refusal A3 00 0D.
  {
    TestEstia unit;
    hm_unit(unit, 0x00);
    receive(unit, {0xA0, 0x00, 0x18, 0x09, 0x00, 0x08, 0x00, 0x00, 0x40, 0x00, 0xA3, 0x00, 0x0D, 0x1C, 0x3F});
    assert(!unit.announce_ack_received_);
  }
  {
    TestEstia unit;
    hm_unit(unit, 0x03);
    std::vector<uint8_t> reply{0xA0, 0x00, 0x18, 0x27, 0x00, 0x08, 0x03, 0x00, 0x40, 0x00, 0x0D, 0x08, 0x03};
    reply.insert(reply.end(), 30, 0xFE);
    reply.push_back(0x87);
    reply.push_back(0x21);
    receive(unit, reply);
    assert(unit.announce_ack_received_);
  }

  // A remote's status query is a remote ping: listed, and followed by an
  // automatic master address.
  {
    TestEstia unit;
    hm_unit(unit, 0x03);
    unit.master_address_auto_ = true;
    unit.set_remote_address(0x41);
    unit.boot_millis_ = millis();  // Within the discovery period.
    receive(unit, {0xA0, 0x00, 0x15, 0x0C, 0x00, 0x00, 0x40, 0x08, 0x00,
                   0x00, 0x0C, 0x81, 0x00, 0x00, 0x48, 0x00, 0x49, 0xE8});
    assert(unit.discovered_remotes_.test(0x40));
    assert(unit.master_address_ == 0x00);
  }

  // A remote's 55 .. 49 is a remote error report; it resets only on request.
  for (bool autoreset : {false, true}) {
    TestEstia unit;
    hm_unit(unit, 0x00);
    unit.set_remote_address(0x41);
    unit.set_autoreset_errors(autoreset);
    unit.announce_ack_received_ = true;  // Otherwise commands are held back.
    receive(unit, {0xA0, 0x00, 0x55, 0x07, 0x00, 0x00, 0x40, 0x08, 0x00, 0x00, 0x49, 0x8C, 0x64});
    assert(unit.remote_error_active_);
    assert(unit.write_queue_.empty() == !autoreset);
    // The same remote's temperature report clears the error again.
    receive(unit, {0xA0, 0x00, 0x55, 0x0B, 0x00, 0x00, 0x40, 0x08, 0x00,
                   0x00, 0x81, 0x01, 0x70, 0x00, 0x00, 0xC0, 0xE9});
    assert(!unit.remote_error_active_);
  }

  // HM sensor replies keep an extra 00: they match no reply layout, so nothing
  // is published and the query guard is released by the unknown-layout path.
  {
    TestEstia unit;
    hm_unit(unit, 0x00);
    sensor::Sensor intake;
    unit.intake_air_temperature_sensor_ = &intake;
    unit.sensor_query_outstanding_ = true;
    unit.last_sensor_query_id_ = 0x02;
    receive(unit, {0xA0, 0x00, 0x1A, 0x0D, 0x00, 0x08, 0x00, 0x00, 0x41, 0x00,
                   0xEF, 0x00, 0x80, 0x00, 0x2C, 0x00, 0x3F, 0x1F, 0x7C});
    assert(!intake.has_state());
    assert(!unit.sensor_query_outstanding_);
  }

  // A classic frame with a bad XOR is dropped and counted.
  {
    TestEstia unit;
    hm_unit(unit, 0x00);
    const auto bad = hm_wire_frame({0x00, 0xFE, 0x10, 0x02, 0x80, 0x8A, 0xE7});
    const uint32_t crc_failures = unit.crc_failure_count_;
    assert(!unit.receive_data_frame(&bad));
    assert(unit.crc_failure_count_ == crc_failures + 1);
    assert(!unit.last_master_keepalive_ms_.has_value());
  }

  // on_data_received listeners see the classic layout.
  {
    TestEstia unit;
    hm_unit(unit, 0x00);
    std::vector<uint8_t> seen;
    unit.add_on_data_received_callback([&](const DataFrame *f) { seen = f->get_data(); });
    receive(unit, HM_MASTER_PING);
    assert((seen == std::vector<uint8_t>{0x00, 0xFE, 0x10, 0x02, 0x80, 0x8A, 0xE6}));
  }

  // Auto-detection converts the frame it detects HM from.
  {
    TestEstia unit;
    RecordingUart uart;
    unit.set_uart_parent(&uart);
    uart.rx = HM_MASTER_PING;
    unit.can_read_packet = true;
    for (int i = 0; i < 20; i++) unit.loop();
    assert(unit.data_reader.frame_format() == FrameFormat::HM);
    assert(unit.last_master_keepalive_ms_.has_value());
  }
}

static void tu2c_fan_level_checks() {
  const uint8_t status_fans[] = {0x40, 0xA0, 0xB0, 0x80, 0x90, 0x60};
  const uint8_t command_fans[] = {0x24, 0x2A, 0x2B, 0x28, 0x29, 0x26};
  const climate::ClimateFanMode standard[] = {
      climate::CLIMATE_FAN_AUTO, climate::CLIMATE_FAN_LOW, climate::CLIMATE_FAN_LOW,
      climate::CLIMATE_FAN_MEDIUM, climate::CLIMATE_FAN_MEDIUM, climate::CLIMATE_FAN_HIGH};
  for (uint8_t levels : {3, 5}) {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::TU2C);
    if (levels == 3) unit.set_fan_levels(3);  // Five is the TU2C default.
    unit.announce_ack_received_ = true;
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    assert(unit.get_traits().get_supported_custom_fan_modes().size() == (levels == 5 ? 2 : 0));
    auto pop_fan = [&](uint8_t expected) {
      assert(unit.write_queue_.size() == 1);
      auto command = unit.write_queue_.front(); unit.write_queue_.pop();
      assert(command.is_tu2c() && command.raw[7] == expected);
      assert(command.raw[command.size() - 1] == dn_checksum(command.raw, command.size() - 1));
    };
    for (uint8_t group : {0xC0, 0xA0}) {
      for (size_t level = 0; level < 6; ++level) {
        DataFrame status{};
        status.set_tu2c(true);
        const uint8_t bytes[] = {0x12, 0x90, 0xFF, 0xC0, group, 0x38, 0x41, status_fans[level],
                                 0x00, 0x00, 120, 110, 0, 0, 0};
        std::copy(std::begin(bytes), std::end(bytes), status.raw);
        status.raw[14] = dn_checksum(status.raw, 14);
        assert(unit.receive_data_frame(&status));
        const bool half = level == 2 || level == 4;
        assert(unit.tcc_state.fan_half == half);
        if (levels == 5 && half) {
          assert(unit.has_custom_fan_mode());
          assert(unit.get_custom_fan_mode() == (level == 2 ? TU2C_FAN_LOW_MEDIUM : TU2C_FAN_MEDIUM_HIGH));
        } else {
          assert(!unit.has_custom_fan_mode() && unit.fan_mode == standard[level]);
        }
        if (!half || levels == 5) {
          // Exercise all selectable levels through the public climate call path.
          unit.tcc_state.fan = level == 5 ? FAN_PEED_LOW : FAN_PEED_HIGH;
          unit.tcc_state.fan_half = false;
          if (half) unit.make_call().set_fan_mode(level == 2 ? TU2C_FAN_LOW_MEDIUM : TU2C_FAN_MEDIUM_HIGH).perform();
          else unit.make_call().set_fan_mode(standard[level]).perform();
          pop_fan(command_fans[level]);
          assert(unit.receive_data_frame(&status));
        }
        // Temperature changes must preserve the full fan byte from the remote,
        // including hidden half steps when only three levels are exposed.
        unit.make_call().set_target_temperature(26).perform();
        pop_fan(command_fans[level]);
        unit.make_call().set_mode(climate::CLIMATE_MODE_HEAT).perform();
        assert(unit.write_queue_.size() == 1);
        auto mode_command = unit.write_queue_.front(); unit.write_queue_.pop();
        assert(mode_command.raw[5] == 0x22);  // Mode-only commands carry no fan byte.
        assert(unit.tcc_state.fan_half == half);
        // A standard selection clears the half-step bit even if its base speed matches.
        if (half) {
          unit.make_call().set_fan_mode(standard[level]).perform();
          pop_fan(command_fans[level] & ~1);
        }
      }
    }
    if (levels == 5) {
      for (const char *mode : {TU2C_FAN_LOW_MEDIUM, TU2C_FAN_MEDIUM_HIGH}) {
        unit.make_call().set_fan_mode(mode).perform();
        pop_fan(mode == TU2C_FAN_LOW_MEDIUM ? 0x2B : 0x29);
      }
      unit.set_read_only(true);
      unit.make_call().set_fan_mode(TU2C_FAN_LOW_MEDIUM).perform();
      assert(unit.write_queue_.empty());
      unit.set_read_only(false);
      unit.boot_millis_ = millis();
      unit.make_call().set_fan_mode(TU2C_FAN_LOW_MEDIUM).perform();
      assert(unit.write_queue_.empty());
    }
  }
  for (auto format : {FrameFormat::NORMAL, FrameFormat::HM, FrameFormat::A0, FrameFormat::ESTIA}) {
    TestEstia unit;
    unit.set_frame_format(format);
    assert(unit.get_traits().get_supported_custom_fan_modes().empty());
    unit.tcc_state.power = 1;
    unit.tcc_state.mode = MODE_COOL;
    unit.tcc_state.fan = FAN_PEED_LOW;
    unit.tcc_state.fan_half = true;
    unit.tcc_state.target_temp = 25;
    unit.sync_from_received_state();
    assert(!unit.has_custom_fan_mode());
    unit.make_call().set_fan_mode(TU2C_FAN_LOW_MEDIUM).perform();
    assert(unit.write_queue_.empty() && unit.commands_empty());
  }
}

static void zone_mode_capability_checks() {
  for (auto format : {FrameFormat::ESTIA, FrameFormat::A0}) {
    for (uint8_t zone_number : {1, 2}) {
      for (uint8_t modes = 0; modes < 8; modes++) {
        TestEstia unit;
        unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
        unit.set_frame_format(format);
        ToshibaAbEstiaZoneClimate zone(&unit, zone_number);
        if (zone_number == 1) unit.set_zone1_climate(&zone);
        else unit.set_zone2_climate(&zone);
        assert(zone.traits().supports_mode(climate::CLIMATE_MODE_HEAT));
        assert(zone.traits().supports_mode(climate::CLIMATE_MODE_COOL));
        assert(zone.traits().supports_mode(climate::CLIMATE_MODE_AUTO));
        zone.set_supports_heat(modes & 1);
        zone.set_supports_cool(modes & 2);
        zone.set_supports_auto(modes & 4);
        const auto traits = zone.traits();
        assert(traits.supports_mode(climate::CLIMATE_MODE_OFF));
        assert(traits.supports_mode(climate::CLIMATE_MODE_HEAT) == bool(modes & 1));
        assert(traits.supports_mode(climate::CLIMATE_MODE_COOL) == bool(modes & 2));
        assert(traits.supports_mode(climate::CLIMATE_MODE_AUTO) == bool(modes & 4));
        for (auto mode : {climate::CLIMATE_MODE_HEAT, climate::CLIMATE_MODE_COOL, climate::CLIMATE_MODE_AUTO}) {
          if (!traits.supports_mode(mode)) zone.make_call().set_mode(mode).perform();
        }
        assert(unit.write_queue_.empty() && unit.raw_write_queue_.empty());
      }
    }
  }
}

static void test_a0_address_selection_and_ping() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::A0);
  unit.set_autonomous(false);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  unit.send_estia_a0_ping_();
  assert(unit.raw_write_queue_.size() == 1);
  auto ping = unit.raw_write_queue_.front();
  assert(ping.size() == 18 && ping[5] == 0 && ping[6] == 0x40);
  assert(ping[7] == 0x08 && ping[8] == 0 && ping[10] == 0x0C && ping[11] == 0x81);
  DataFrame echo{};
  echo.set_estia(true); echo.set_estia_len(ping[3]);
  std::memcpy(echo.raw, ping.data() + 2, ping.size() - 2);
  assert(echo.validate_estia_crc());
  unit.remember_tx_frame_for_echo_(ping.data(), ping.size(), false);
  assert(unit.receive_data_frame(&echo));
  assert(unit.remote_address_ == 0x40);
  auto remote = [&](uint16_t source) {
    auto f = frame(0x15, 0x00E8, 12);
    f.raw[3] = source >> 8; f.raw[4] = source;
    f.raw[5] = 0x08; f.raw[6] = 0;
    auto crc = f.calculate_estia_crc();
    f.raw[12] = crc >> 8; f.raw[13] = crc;
    assert(unit.receive_data_frame(&f));
  };
  remote(0x0140);
  assert(unit.remote_address_ == 0x40);
  auto demand_frame = ping;
  demand_frame[6] = 0x41; demand_frame[9] = 0x00; demand_frame[10] = 0x5F;
  assert(unit.enqueue_raw_frame_(demand_frame));
  unit.estia_pending_cmd_ = ping;
  unit.sensor_query_outstanding_ = true;
  auto invalid = echo;
  invalid.raw[invalid.estia_size() - 1] ^= 1;
  assert(!unit.receive_data_frame(&invalid));
  assert(unit.remote_address_ == 0x40);
  remote(0x40);
  assert(unit.estia_pending_cmd_.empty() && !unit.sensor_query_outstanding_);
  assert(unit.raw_write_queue_.size() == 1 && unit.raw_write_queue_.front() == demand_frame);
  unit.raw_write_queue_.pop();
  unit.send_estia_a0_ping_();
  assert(unit.raw_write_queue_.front()[6] == 0x41);
  unit.raw_write_queue_.pop();
  assert(unit.remote_address_ == 0x41 && unit.estia_source_address_ == 0x41);
  assert(unit.raw_write_queue_.empty() && unit.write_queue_.empty());
  remote(0x43); // Remember occupied addresses before we reach them.
  remote(0x41);
  assert(unit.remote_address_ == 0x42);
  remote(0x42);
  assert(unit.remote_address_ == 0x44);
  for (uint8_t address = 0x44; address <= 0x49; address++) remote(address);
  assert(!unit.remote_address_available_);
  unit.send_estia_a0_ping_();
  assert(unit.raw_write_queue_.empty());
  TestEstia demand;
  demand.set_frame_format(FrameFormat::A0);
  demand.set_demand_enabled(true);
  demand.handle_remote_address_collision_(0x40, "test");
  assert(demand.remote_address_ == 0x42 && demand.estia_source_address_ == 0x42);
  TestEstia fixed;
  fixed.set_frame_format(FrameFormat::A0);
  fixed.set_remote_address(0x40);
  fixed.handle_remote_address_collision_(0x40, "test");
  assert(fixed.remote_address_ == 0x40 && fixed.remote_address_available_);
  fixed.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  fixed.read_only_ = true;
  fixed.send_estia_a0_ping_();
  assert(fixed.raw_write_queue_.empty());
  fixed.read_only_ = false;
  fixed.ping_enabled_ = false;
  fixed.send_estia_a0_ping_();
  assert(fixed.raw_write_queue_.empty());
}

int main() {
  zone_mode_capability_checks();
  new (&App) Application();
  host::setup_preferences();
  test_a0_address_selection_and_ping();
  a0_restored_slider_checks();
  a0_demand_startup_checks();
  master_keepalive_silence_checks();
  four_byte_command_ack_checks();
  first_gen_fault_refresh_checks();
  first_gen_fault_checks();
  first_gen_cooling_setpoint_checks();
  first_gen_dhw_mode_checks();
  first_gen_temperature_checks();
  first_gen_signed_sensor_checks();
  dn_checks();
  r32_dn_checks();
  r32_dn_write_checks();
  r32_dn_write_bus_timeout_checks();
  r32_dn_raw_request_isolation_checks();
  r32_dn_action_checks();
  new (&App) Application();
  first_gen_dhw_demand_checks();
  first_gen_activity_checks();
  first_gen_indicator_checks();
  first_gen_feature_control_checks();
  control_checks();
  tu2c_address_checks();
  startup_address_checks();
  intake_air_temperature_checks();
  regular_temperature_checks();
  first_gen_keepalive_checks();
  tu2c_fan_level_checks();
  read_only_transmission_checks();
  command_retry_checks();
  hm_classic_layout_checks();
  TestEstia unit;
  unit.set_frame_format(FrameFormat::A0);
  ToshibaAbEstiaZoneClimate z1(&unit), z2(&unit, 2);
  unit.set_zone1_climate(&z1);
  unit.set_zone2_climate(&z2);
  const auto traits1 = z1.traits();
  const auto traits2 = z2.traits();
  assert(traits1.get_visual_min_temperature() == 7);
  assert(traits1.get_visual_max_temperature() == 65);
  assert(traits2.get_visual_max_temperature() == 65);
  sensor::Sensor td, to, te, ts, tl, twi, tfi, ttw, flow, pressure, freq, fan, mix, duty, dhw_hours, heat_hours;
  unit.set_compressor_discharge_temp_sensor(&td);
  unit.set_outdoor_temp_sensor(&to);
  unit.set_outdoor_coil_temperature_sensor(&te);
  unit.set_suction_temperature_sensor(&ts);
  unit.set_outdoor_pipe_temperature_sensor(&tl);
  unit.set_water_inlet_temp_sensor(&twi);
  unit.set_zone2_water_temp_sensor(&tfi);
  unit.set_dhw_current_temp_sensor(&ttw);
  unit.set_water_flow_sensor(&flow);
  unit.set_low_pressure_sensor(&pressure);
  unit.set_compressor_frequency_sensor(&freq);
  unit.set_fan_speed_sensor(&fan);
  unit.set_mixing_valve_position_sensor(&mix);
  unit.set_waterpump_duty_sensor(&duty);
  unit.set_dhw_compressor_hours_sensor(&dhw_hours);
  unit.set_compressor_hours_sensor(&heat_hours);
  auto c0 = frame(0x18, 0x00E8, 28);
  c0.raw[9] = 0xC0;
  c0.raw[12] = 180;
  c0.raw[14] = 100; c0.raw[15] = 80; c0.raw[16] = 90; c0.raw[17] = 110;
  c0.raw[19] = 90; c0.raw[20] = 100; c0.raw[21] = 110; c0.raw[23] = 120; c0.raw[24] = 130;
  c0.raw[26] = 1; c0.raw[27] = 44;
  unit.publish_estia_telemetry_(&c0);
  near(td.state, 76); near(to.state, 31); near(te.state, 16);
  near(ts.state, 26); near(tl.state, 21); near(twi.state, 26.5);
  near(tfi.state, 36.5); near(ttw.state, 41.5); near(flow.state, 30); near(pressure.state, 1.21);
  near(z1.current_temperature, 31.5); near(z2.current_temperature, 36.5);
  for (auto sample : {160, 161}) {
    c0.raw[12] = sample;
    unit.publish_estia_telemetry_(&c0);
    near(td.state, sample == 160 ? 56 : 57);
  }
  // Missing sensors must not overwrite the last valid temperature.
  c0.raw[12] = 0xFF; c0.raw[23] = 0;
  unit.publish_estia_telemetry_(&c0);
  near(td.state, 57); near(z2.current_temperature, 36.5);
  auto status = frame(0x58, 0x03C6, 27);
  status.raw[24] = 130; status.raw[25] = 100; status.raw[26] = 120;
  status.raw[19] = 0x10;
  unit.preset = climate::CLIMATE_PRESET_BOOST;
  unit.publish_estia_telemetry_(&status);
  near(ttw.state, 49.5); near(twi.state, 34.5); near(tfi.state, 44.5);
  near(unit.current_temperature, 49.5); near(z2.current_temperature, 44.5);
  assert(z1.get_custom_preset() == "Night setback");
  assert(z2.get_custom_preset() == "Night setback");
  assert(unit.preset == climate::CLIMATE_PRESET_BOOST);
  auto event = frame(0x1C, 0x03C6, 16);
  event.raw[15] = 0;
  unit.publish_estia_telemetry_(&event);
  assert(z1.preset == climate::CLIMATE_PRESET_NONE);
  assert(z2.preset == climate::CLIMATE_PRESET_NONE);
  assert(!z1.has_custom_preset());
  // The applied flag is independent of the feature-enable flag in raw[10].
  status.raw[10] = 0x20; status.raw[19] = 0;
  unit.publish_estia_telemetry_(&status);
  assert(!z1.has_custom_preset());
  event.raw[15] = 0x10;
  unit.publish_estia_telemetry_(&event);
  assert(z1.has_custom_preset());
  auto c1 = frame(0x18, 0x00E8, 38);
  c1.raw[9] = 0xC1;
  c1.raw[14] = 1; c1.raw[15] = 2;
  c1.raw[18] = 2; c1.raw[19] = 3;
  c1.raw[29] = 63; c1.raw[31] = 50;
  c1.raw[32] = 3; c1.raw[33] = 232; c1.raw[37] = 75;
  unit.publish_estia_telemetry_(&c1);
  near(dhw_hours.state, 258); near(heat_hours.state, 515);
  near(mix.state, 63); near(freq.state, 50); near(fan.state, 1000); near(duty.state, 75);
  // A truncated frame cannot publish the second byte or CRC as telemetry.
  auto short_c0 = frame(0x18, 0x00E8, 27);
  short_c0.raw[9] = 0xC0; short_c0.raw[26] = 0xFF; short_c0.raw[27] = 0xFF;
  unit.publish_estia_telemetry_(&short_c0);
  near(flow.state, 30);
  TestEstia no_zones;
  no_zones.publish_estia_telemetry_(&status);
  // STATUS and event frames use identical shared mode handling and independent targets.
  for (uint8_t type : {0x58, 0x1C}) {
    auto state = frame(type, 0x03C6, 18);
    state.raw[9] = 0x21;  // heating/cooling operation on, cooling selected
    state.raw[12] = 132; state.raw[13] = 68; state.raw[14] = 82;
    auto receive = [&]() {
      const auto crc = state.calculate_estia_crc();
      state.raw[18] = crc >> 8; state.raw[19] = crc;
      assert(unit.receive_data_frame(&state));
    };
    receive();
    assert(z1.mode == climate::CLIMATE_MODE_COOL && z2.mode == z1.mode);
    near(z1.target_temperature, 18); near(z2.target_temperature, 25);
    state.raw[10] = 4;
    receive();
    assert(z1.mode == climate::CLIMATE_MODE_AUTO && z2.mode == z1.mode);
    assert(std::isnan(z1.target_temperature) && std::isnan(z2.target_temperature));
    state.raw[9] = 0; state.raw[10] = 0;
    receive();
    assert(z1.mode == climate::CLIMATE_MODE_OFF && z2.mode == z1.mode);
  }
  // Full receive path validates CRC before publishing the decoded values.
  const size_t crc_offset = c0.estia_size() - 2;
  const uint16_t crc = c0.calculate_estia_crc();
  c0.raw[crc_offset] = crc >> 8;
  c0.raw[crc_offset + 1] = crc;
  assert(unit.receive_data_frame(&c0));
  near(to.state, 31);

  std::cout << "Estia telemetry checks passed\n";
}
