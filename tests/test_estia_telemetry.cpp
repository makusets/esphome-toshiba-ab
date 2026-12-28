#include "esphome/components/toshiba_ab/toshiba_ab.h"
#include "esphome/core/application.h"
#include "esphome/components/host/preferences.h"
#include "esphome/components/template/number/template_number.h"
#include <cassert>
#include <csignal>
#include <unistd.h>
#include <functional>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>

using namespace esphome;
using namespace esphome::toshiba_ab;

// Set to run a group of HM checks again with hm_transmit_framing: hm.
static bool test_hm_transmit_framing = false;

struct TestEstia : ToshibaAbClimate {
  // setup() never runs here, so start every unit well past the boot grace period, whatever the host's
  // uptime (millis() counts from host boot). Unsigned wrap keeps the differences right.
  TestEstia() {
    this->boot_millis_ = millis() - 3600000u;
    this->set_hm_transmit_framing(test_hm_transmit_framing);
    // TccState leaves these unset. A device builds the climate in static, zeroed
    // memory; a test object on the stack would read whatever was there.
    TccState &state = this->tcc_state;
    state.mode = state.fan = state.vent = state.power = 0;
    state.cooling = state.heating = state.preheating = 0;
  }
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
  // Stands in for the UART's error flag: each call takes the next value.
  std::deque<bool> rx_errors;
  bool take_rx_error_() override {
    if (rx_errors.empty()) return false;
    const bool error = rx_errors.front();
    rx_errors.pop_front();
    return error;
  }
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
    assert(unit.write_queue_.empty() && unit.raw_write_queue_.empty());  // No startup registrations queued.
    assert(unit.is_initial_frame_send_block_active_(unit.boot_millis_ + 39999));
    assert(!unit.is_initial_frame_send_block_active_(unit.boot_millis_ + 40000));
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    if (format == FrameFormat::TU2C) unit.tu2c_remote_announce();
    else if (estia) unit.send_estia_first_gen_zone1(true);
    else unit.remote_announce();
    if (format == FrameFormat::HM) {
      assert(unit.write_queue_.empty() && unit.raw_write_queue_.size() == 1);
      assert(unit.raw_write_queue_.front()[6] == base + 4);
    } else {
      assert(unit.write_queue_.size() == 1 && unit.raw_write_queue_.empty());
      const auto &registration = unit.write_queue_.front();
      assert((registration.is_tu2c() ? registration.raw[1] : registration.source) == base + 4);
    }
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
  // Out of range and a jump: published, but not kept for the temperature report.
  near(unit.intake_air_temperature_, 27.0f);
  for (uint8_t ta : {50, 72}) {
    short_reply.data[6] = ta;
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    unit.process_sensor_value_(&short_reply);
    near(intake.state, ta);
    near(yaml_ta.state, 2.0f * ta);
    near(unit.intake_air_temperature_, 27.0f);
  }

  // The A2 back-off counts misses in a row on a classic bus too.
  DataFrame no_reading{};
  no_reading.source = 0x00;
  no_reading.data_length = 5;
  const uint8_t a2[] = {0x80, 0xEF, 0x80, 0x00, 0xA2};
  std::copy(std::begin(a2), std::end(a2), no_reading.data);
  sensor::Sensor rpm;
  unit.add_polled_sensor(0x6A, 1.0f, 0, &rpm);
  const auto answer = [&unit](uint8_t id, const DataFrame &f) {
    unit.last_sensor_query_id_ = id;
    unit.sensor_query_outstanding_ = true;
    unit.process_sensor_value_(&f);
  };
  for (const uint8_t id : {uint8_t(0x02), uint8_t(0x6A)}) {
    for (int i = 0; i < 6; ++i) {  // Each miss is followed by a reading.
      answer(id, no_reading);
      assert(unit.monitor_backoff_(id)->misses == 1);
      answer(id, short_reply);
      assert(unit.monitor_backoff_(id)->misses == 0);
    }
    for (int i = 0; i < 3; ++i) answer(id, no_reading);
    assert(!unit.enqueue_sensor_query_(id));  // Three in a row: every 30 minutes.
    answer(id, short_reply);
    assert(unit.enqueue_sensor_query_(id));
  }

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
    normal.intake_air_good_ms_ = millis();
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
      unit.last_read_millis_ = millis() - 1000;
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
    unit.last_read_millis_ = millis();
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
    unit.announce_ack_received_ = true;  // Registered: no announce in the way.
    auto quiet = [&]() {
      unit.last_read_millis_ = millis() - 1000;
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
  // A preference of its own for each case. ESPHome 2026.9 keys it by the hash, 2026.12 by the name.
  uint32_t preference_key = 0x29100001;
  static const char *const NAMES[] = {"slider 6", "slider 0", "slider unset", "slider 16"};
  size_t index = 0;
  for (float saved : {6.0f, 0.0f, NAN, 16.0f}) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    unit.set_frame_format(FrameFormat::A0);
    unit.set_demand_enabled(true);
    unit.set_autonomous(false);
    template_::TemplateNumber slider;
    slider.configure_entity_(NAMES[index++], preference_key++, 0);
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
    unit.last_read_millis_ = millis() - 1000;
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
  configured.last_read_millis_ = millis() - 1000;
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
    other.announce_ack_received_ = true;  // Registered: an HM bus would announce otherwise.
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
    unit.announce_ack_received_ = true;  // Registered: only the queued frames are in play.
    unit.last_read_millis_ = millis() - 1000;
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
      unit.announce_ack_received_ = true;  // Registered, as it must be to send commands.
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
        unit.last_read_millis_ = millis() - 1000;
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
    assert(unit.remote_error_active_.has_value() && *unit.remote_error_active_);
    assert(unit.write_queue_.empty() == !autoreset);
    // The same remote's temperature report clears the error again.
    receive(unit, {0xA0, 0x00, 0x55, 0x0B, 0x00, 0x00, 0x40, 0x08, 0x00,
                   0x00, 0x81, 0x01, 0x70, 0x00, 0x00, 0xC0, 0xE9});
    assert(unit.remote_error_active_.has_value() && !*unit.remote_error_active_);
  }

  // HM sensor replies keep an extra 00 and have their own decoder: the reply
  // to this board's outstanding query is published.
  {
    TestEstia unit;
    hm_unit(unit, 0x00);
    unit.set_remote_address(0x41);
    unit.set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
    sensor::Sensor intake;
    unit.intake_air_temperature_sensor_ = &intake;
    unit.sensor_query_outstanding_ = true;
    unit.last_sensor_query_id_ = 0x02;
    receive(unit, {0xA0, 0x00, 0x1A, 0x0D, 0x00, 0x08, 0x00, 0x00, 0x41, 0x00,
                   0xEF, 0x00, 0x80, 0x00, 0x2C, 0x00, 0x3F, 0x1F, 0x7C});
    near(intake.state, (63 - 32) / 1.8f);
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

static std::vector<uint8_t> hex_bytes(const char *text) {
  std::vector<uint8_t> bytes;
  for (const char *p = text; *p != '\0';) {
    while (*p == ':' || *p == ' ')
      ++p;
    if (*p == '\0')
      break;
    bytes.push_back(static_cast<uint8_t>(std::strtoul(p, nullptr, 16)));
    p += 2;
  }
  return bytes;
}

// An HM bus mixes framings: the wall head's 0x58 extended status is classic
// TCC-Link (no A0:00, XOR checksum) while its other frames are HM-wrapped.
static void hm_mixed_framing_status_checks() {
  struct Expected {
    const char *wire;
    uint8_t mode, fan;
    float target, room;
    uint8_t preheating;
  };
  // Wall head (indoor unit 0x03) captures; each ends in a valid XOR.
  const Expected head[] = {
      {"03:FE:58:1C:80:81:4D:44:04:00:68:71:E9:00:30:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:6D", MODE_COOL,
       2, 17.0f, 21.5f, 0},
      {"03:FE:58:1C:80:81:35:84:00:00:68:71:E9:00:50:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:B1", MODE_HEAT,
       4, 17.0f, 21.5f, 0},
      {"03:FE:58:1C:80:81:25:64:02:00:7C:6F:E9:00:10:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:09", MODE_HEAT,
       3, 27.0f, 20.5f, 1},
  };
  for (const auto &expected : head) {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    // The production reader in HM mode passes classic frames through.
    const auto f = hm_wire_frame(hex_bytes(expected.wire));
    assert(!f.is_hm_wrapped() && !f.hm_crc16_checked() && f.validate_crc());
    assert(f.raw[4] == 0x80 && f.raw[5] == 0x81);
    assert(unit.receive_data_frame(&f));
    assert(unit.tcc_state.mode == expected.mode);
    assert(unit.tcc_state.fan == expected.fan);
    near(unit.tcc_state.target_temp, expected.target);
    near(unit.tcc_state.room_temp, expected.room);
    assert(unit.tcc_state.preheating == expected.preheating);
    assert(!unit.tcc_state.filter_alert);
    assert(unit.crc_failure_count_ == 0);
  }

  // The air handler's HM-wrapped 0x58 decodes the same way once converted.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_master_address(0x00);
    unit.set_remote_address(0x41);
    const auto f = hm_wire_frame(hex_bytes("A0 00 58 21 00 08 00 00 FE 00 81 35 44 00 00 6A 72 E9 00 55 55 40 00 00 "
                                           "00 76 6E 55 00 00 00 00 00 01 00 00 00 53 B1"));
    assert(f.is_hm_wrapped() && f.validate_hm_crc16());
    assert(f.raw[4] == 0x80 && f.raw[5] == 0x81);
    assert(unit.receive_data_frame(&f));
    assert(unit.tcc_state.mode == MODE_HEAT && unit.tcc_state.fan == 2);
    near(unit.tcc_state.target_temp, 18.0f);
    near(unit.tcc_state.room_temp, 22.0f);
    assert(unit.crc_failure_count_ == 0);
  }

  // A classic frame with a bad XOR is rejected and counted, also in HM mode.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_master_address(0x03);
    auto wire = hex_bytes(head[0].wire);
    wire.back() ^= 0x01;
    DataFrameReader reader;
    reader.set_frame_format(FrameFormat::HM);
    for (size_t i = 0; i < wire.size(); ++i)
      assert(reader.put(wire[i]) == (i + 1 == wire.size()));
    assert(!reader.crc_valid);
    assert(!unit.receive_data_frame(&reader.frame));
    assert(unit.crc_failure_count_ == 1);
    assert(std::isnan(unit.tcc_state.room_temp));
  }

  // The marker is the opcode2 byte only: a frame whose raw[4] holds 0x81
  // (and raw[5] does not) is ignored.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_master_address(0x03);
    auto wire = hex_bytes(head[0].wire);
    wire[4] = 0x81;
    wire[5] = 0x80;
    uint8_t x = 0;
    for (size_t i = 0; i + 1 < wire.size(); ++i)
      x ^= wire[i];
    wire.back() = x;
    const auto f = hm_wire_frame(wire);
    assert(unit.receive_data_frame(&f));
    assert(std::isnan(unit.tcc_state.room_temp));
  }
}

// Build an HM-wrapped wire frame (A0 00 ... CRC-16 high byte first).
static std::vector<uint8_t> hm_wrap(std::vector<uint8_t> wire) {
  const uint16_t crc = crc16_mcrf4xx(wire.data(), wire.size());
  wire.push_back(crc >> 8);
  wire.push_back(crc & 0xFF);
  return wire;
}

// HM 0x1A sensor replies (u-series wall head 0x03 and air handler 0x00).
static void hm_sensor_reply_checks() {
  struct Reply {
    uint8_t master, remote, id;
    const char *wire;
    float expected;  // NAN: nothing published
  };
  const Reply replies[] = {
      // Captured wire frames, CRC-16 trailer included.
      {0x03, 0x40, 0x02, "A0 00 1A 0D 00 08 03 00 40 00 EF 00 80 00 2C 00 4A 88 18", (74 - 32) / 1.8f},
      {0x03, 0x40, 0x03, "A0 00 1A 0D 00 08 03 00 40 00 EF 00 80 00 2C 00 71 07 48", (113 - 32) / 1.8f},
      {0x03, 0x40, 0x61, "A0 00 1A 0D 00 08 03 00 40 00 EF 00 80 00 A2 00 2C 92 DF", NAN},
      {0x00, 0x41, 0x02, "A0 00 1A 0D 00 08 00 00 41 00 EF 00 80 00 2C 00 3F 1F 7C", (63 - 32) / 1.8f},
  };
  for (const auto &r : replies) {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
    unit.set_monitor_code_table_vrf(true);
    unit.set_master_address(r.master);
    unit.set_remote_address(r.remote);
    unit.read_only_ = false;
    sensor::Sensor intake, polled;
    unit.set_intake_air_temperature_sensor(&intake);
    unit.add_polled_sensor(r.id, 1.0f, 0, &polled);
    // The board's own classic query, then the HM reply.
    unit.send_sensor_query(r.id);
    assert(unit.write_queue_.size() == 1);
    const auto query = unit.write_queue_.front();
    assert(query.raw[0] == r.remote && query.raw[1] == r.master && query.raw[2] == OPCODE_SENSOR_QUERY);
    assert(query.raw[11] == r.id && query.validate_crc());
    assert(unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == r.id);
    const auto f = hm_wire_frame(hex_bytes(r.wire));
    assert(f.is_hm_wrapped() && f.validate_hm_crc16());
    assert(unit.receive_data_frame(&f));
    assert(!unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == 0xFF);
    assert(unit.crc_failure_count_ == 0);
    if (std::isnan(r.expected)) {
      assert(!polled.has_state() && !intake.has_state());
      // Counted towards the A2 back-off, not as an error.
      assert(unit.monitor_backoff_(r.id)->misses == 1);
    } else {
      near(polled.state, r.expected);
      if (r.id == 0x02) {
        near(intake.state, r.expected);
        near(unit.intake_air_temperature_, r.expected);
      } else {
        assert(!intake.has_state());
      }
    }
  }

  // TCJ during a defrost: 0x12 = 18 °F -> -7.8 °C.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
    unit.set_monitor_code_table_vrf(true);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    sensor::Sensor coil;
    unit.add_polled_sensor(0x03, 1.0f, 0, &coil);
    unit.last_sensor_query_id_ = 0x03;
    unit.sensor_query_outstanding_ = true;
    const auto f = hm_wire_frame(hm_wrap(
        {0xA0, 0x00, 0x1A, 0x0D, 0x00, 0x08, 0x03, 0x00, 0x40, 0x00, 0xEF, 0x00, 0x80, 0x00, 0x2C, 0x00, 0x12}));
    assert(unit.receive_data_frame(&f));
    near(coil.state, (18 - 32) / 1.8f);
    // Whole °F, signed (a negative reading is unverified): -10 °F -> -23.3 °C.
    near(hm_sensor_value(0x02, 0xFFF6, MonitorUnit::FAHRENHEIT), -23.333f);
    near(hm_sensor_value(0x03, 0x0020, MonitorUnit::FAHRENHEIT), 0.0f);
    near(hm_sensor_value(0x02, 0x0048, MonitorUnit::FAHRENHEIT), 22.222f);
    // monitor_temperature_unit: celsius reads whole °C.
    near(hm_sensor_value(0x02, 0x0016, MonitorUnit::CELSIUS), 22.0f);
    near(hm_sensor_value(0x02, 0xFFF6, MonitorUnit::CELSIUS), -10.0f);
    // Other IDs stay unscaled.
    near(hm_sensor_value(0x07, 0x01F9, MonitorUnit::FAHRENHEIT), 505.0f);
  }

  // monitor_temperature_unit: celsius through the receive path, and a
  // classic-framed TA reply on an HM bus decoded as the same monitor value;
  // classic TCC-Link keeps signed whole degrees.
  for (auto format : {FrameFormat::HM, FrameFormat::NORMAL}) {
    for (bool celsius : {false, true}) {
      TestEstia unit;
      unit.set_frame_format(format);
      unit.set_master_address(0x00);
      unit.set_remote_address(0x41);
      unit.set_monitor_temperature_celsius(celsius);
      unit.set_intake_air_valid_range(-40.0f, 60.0f);  // 22 °F is -5.6 °C, below the default 0-45
      sensor::Sensor intake;
      unit.set_intake_air_temperature_sensor(&intake);
      unit.last_sensor_query_id_ = 0x02;
      unit.sensor_query_outstanding_ = true;
      const auto classic = hm_wire_frame(hex_bytes("00 41 1A 07 80 EF 80 00 2C 00 16 89"));
      assert(!classic.is_hm_wrapped() && unit.receive_data_frame(&classic));
      const bool fahrenheit = format == FrameFormat::HM && !celsius;
      near(intake.state, fahrenheit ? (22 - 32) / 1.8f : 22.0f);
      if (format == FrameFormat::HM) {
        unit.last_sensor_query_id_ = 0x02;
        unit.sensor_query_outstanding_ = true;
        const auto wrapped = hm_wire_frame(hm_wrap(
            {0xA0, 0x00, 0x1A, 0x0D, 0x00, 0x08, 0x00, 0x00, 0x41, 0x00, 0xEF, 0x00, 0x80, 0x00, 0x2C, 0x00, 0x16}));
        assert(unit.receive_data_frame(&wrapped));
        near(intake.state, celsius ? 22.0f : (22 - 32) / 1.8f);
      }
    }
  }

  // A reply addressed to another remote (e.g. the wired AWSU52 at 0x40 on the
  // air handler's bus) is not ours: the outstanding query stays pending.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
    unit.set_monitor_code_table_vrf(true);
    unit.set_master_address(0x00);
    unit.set_remote_address(0x41);
    sensor::Sensor ta;
    unit.add_polled_sensor(0x02, 1.0f, 0, &ta);
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    const auto f = hm_wire_frame(hm_wrap(
        {0xA0, 0x00, 0x1A, 0x0D, 0x00, 0x08, 0x00, 0x00, 0x40, 0x00, 0xEF, 0x00, 0x80, 0x00, 0x2C, 0x00, 0x40}));
    assert(unit.receive_data_frame(&f));
    assert(!ta.has_state());
    assert(unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == 0x02);
  }

  // A2 repeats are quiet and keep the queue moving; the air handler's 7-byte
  // classic form (80 EF 80 00 A2 00 2C) is "not available" too.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
    unit.set_monitor_code_table_vrf(true);
    unit.set_master_address(0x00);
    unit.set_remote_address(0x41);
    sensor::Sensor rpm;
    unit.add_polled_sensor(0x07, 1.0f, 0, &rpm);
    for (int i = 0; i < 2; ++i) {
      unit.last_sensor_query_id_ = 0x07;
      unit.sensor_query_outstanding_ = true;
      const auto f = hm_wire_frame(hex_bytes("00 41 1A 07 80 EF 80 00 A2 00 2C 3D"));
      assert(!f.is_hm_wrapped() && f.validate_crc());
      assert(unit.receive_data_frame(&f));
      assert(!unit.sensor_query_outstanding_ && !rpm.has_state());
      assert(unit.monitor_backoff_(0x07)->misses == i + 1);
    }
    assert(unit.crc_failure_count_ == 0);
  }

  // The classic short rpm reply (ID 07, 16-bit) still decodes unscaled in HM mode.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
    unit.set_monitor_code_table_vrf(true);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    sensor::Sensor rpm;
    unit.add_polled_sensor(0x07, 1.0f, 0, &rpm);
    unit.last_sensor_query_id_ = 0x07;
    unit.sensor_query_outstanding_ = true;
    auto wire = hex_bytes("03 40 1A 07 80 EF 80 00 2C 01 F9 00");
    uint8_t x = 0;
    for (size_t i = 0; i + 1 < wire.size(); ++i)
      x ^= wire[i];
    wire.back() = x;
    const auto f = hm_wire_frame(wire);
    assert(unit.receive_data_frame(&f));
    near(rpm.state, 505.0f);
    assert(!unit.sensor_query_outstanding_);
  }
}

// Binary sensors publish their first decoded value, even false, so Home
// Assistant does not show Unknown until the state first changes.
static void initial_binary_sensor_checks() {
  // Filter alert: published by the 0x58 that carries it, not by 0x1C.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    binary_sensor::BinarySensor filter;
    unit.set_filter_alert_sensor(&filter);
    unsigned publishes = 0;
    filter.add_on_state_callback([&](bool) { ++publishes; });
    // A classic 0x1C status (no filter flag) publishes nothing.
    auto status = hex_bytes("03 FE 1C 08 80 81 35 84 00 00 68 71 00");
    uint8_t x = 0;
    for (size_t i = 0; i + 1 < status.size(); ++i)
      x ^= status[i];
    status.back() = x;
    const auto s1c = hm_wire_frame(status);
    assert(unit.receive_data_frame(&s1c));
    assert(!filter.has_state());
    // The first 0x58 publishes false; a repeat does not publish again.
    auto wire = hex_bytes(
        "03:FE:58:1C:80:81:35:84:00:00:68:71:E9:00:50:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:B1");
    const auto ext = hm_wire_frame(wire);
    assert(unit.receive_data_frame(&ext));
    assert(filter.has_state() && !filter.state && publishes == 1);
    assert(unit.receive_data_frame(&ext));
    assert(publishes == 1);
    // The filter bit (data[4] & 0x80) sets it.
    wire[8] |= 0x80;
    wire.back() ^= 0x80;
    const auto alert = hm_wire_frame(wire);
    assert(unit.receive_data_frame(&alert));
    assert(filter.state && publishes == 2);
  }
  // Remote error: the first healthy wall-remote temperature report publishes false.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::NORMAL);
    unit.set_master_address(0x00);
    unit.set_remote_address(0x41);
    binary_sensor::BinarySensor remote_error;
    unit.set_remote_error_binary_sensor(&remote_error);
    auto push = hex_bytes("40 00 55 05 08 81 01 6E 00 00");
    uint8_t x = 0;
    for (size_t i = 0; i + 1 < push.size(); ++i)
      x ^= push[i];
    push.back() = x;
    DataFrameReader reader;
    for (size_t i = 0; i < push.size(); ++i)
      assert(reader.put(push[i]) == (i + 1 == push.size()));
    assert(unit.receive_data_frame(&reader.frame));
    assert(remote_error.has_state() && !remote_error.state);
  }
}

// Rebuild the HM wire frame for a converted frame (src dst op len mode opcode2
// tail...; no trailer): A0 00 op len+5 00 SMODE src DMODE dst 00 opcode2 tail CRC16.
static std::vector<uint8_t> hm_wire_from_canonical(const char *canonical) {
  const auto c = hex_bytes(canonical);
  assert(c.size() == 4u + c[3]);
  std::vector<uint8_t> wire{0xA0, 0x00, c[2], static_cast<uint8_t>(c[3] + 5), 0x00, uint8_t(c[4] >> 4), c[0],
                            uint8_t(c[4] & 0x0F), c[1], 0x00, c[5]};
  wire.insert(wire.end(), c.begin() + 6, c.end());
  return hm_wrap(wire);
}

struct HeadUnit : TestEstia {
  HeadUnit(uint8_t master = 0x03, uint8_t remote = 0x40) {
    set_frame_format(FrameFormat::HM);
    set_master_address(master);
    set_remote_address(remote);
  }
  // Replay a canonical HM frame (rebuilt on the wire) or a classic frame as-is.
  void hm(const char *canonical) {
    const auto f = hm_wire_frame(hm_wire_from_canonical(canonical));
    assert(f.is_hm_wrapped() && f.validate_hm_crc16());
    assert(receive_data_frame(&f));
  }
  void classic(const char *wire) {
    const auto f = hm_wire_frame(hex_bytes(wire));
    assert(!f.is_hm_wrapped() && f.validate_crc());
    assert(receive_data_frame(&f));
  }
};

// Read-only status extras on the u-series wall head (0x03).
static void hm_status_extras_checks() {
  // Item 1: mode conflict (flags & 0x04).
  {
    HeadUnit unit;
    binary_sensor::BinarySensor conflict;
    unit.set_mode_conflict_binary_sensor(&conflict);
    unsigned publishes = 0;
    conflict.add_on_state_callback([&](bool) { ++publishes; });
    // First value after boot is published even when off.
    unit.hm("03:FE:1C:13:80:81:3D:44:00:00:68:00:70:00:00:00:00:00:76:6E:00:00:00");
    assert(conflict.has_state() && !conflict.state && publishes == 1);
    unit.hm("03:FE:1C:13:80:81:3D:44:00:00:68:00:70:00:00:00:00:00:76:6E:00:00:00");
    assert(publishes == 1);
    unit.hm("03:FE:1C:13:80:81:4D:44:04:00:68:00:30:00:00:00:00:00:76:6E:00:00:00");  // cool, set
    assert(conflict.state && publishes == 2);
    unit.hm("03:FE:1C:13:80:81:3D:44:04:00:68:00:70:00:00:00:00:00:76:6E:00:00:00");  // heat, still set
    assert(conflict.state && publishes == 2);
    unit.hm("03:FE:1C:13:80:81:3D:44:00:00:68:00:70:00:00:00:00:00:76:6E:00:00:00");  // cleared
    assert(!conflict.state && publishes == 3);
    // Classic 0x58 carries the same flag.
    unit.classic("03:FE:58:1C:80:81:4D:44:04:00:68:71:E9:00:30:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:6D");
    assert(conflict.state && publishes == 4);
    // First value from a 0x58 on a fresh unit, set.
    HeadUnit fresh;
    binary_sensor::BinarySensor conflict2;
    fresh.set_mode_conflict_binary_sensor(&conflict2);
    fresh.classic("03:FE:58:1C:80:81:4D:44:04:00:68:71:E9:00:30:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:6D");
    assert(conflict2.has_state() && conflict2.state);
    // Fan-only (fan medium) also sets it, about 30 s after switching from heat,
    // and the fan keeps running meanwhile.
    HeadUnit fan_only;
    binary_sensor::BinarySensor conflict3;
    fan_only.set_mode_conflict_binary_sensor(&conflict3);
    fan_only.hm("03:FE:1C:13:80:81:6D:84:00:00:6A:00:30:00:00:00:00:00:76:6E:00:00:00");  // ~30 s earlier
    assert(conflict3.has_state() && !conflict3.state);
    assert(fan_only.tcc_state.mode == MODE_FAN_ONLY && fan_only.tcc_state.fan == FAN_PEED_MED);
    fan_only.hm("03:FE:1C:13:80:81:6D:84:04:00:6A:00:30:00:00:00:00:00:76:6E:00:00:00");
    assert(conflict3.state);
    fan_only.classic(
        "03:FE:58:1C:80:81:6D:84:04:00:6A:73:E9:00:30:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:8D");
    assert(conflict3.state && fan_only.tcc_state.mode == MODE_FAN_ONLY);
  }
  // Item 2: pre-heat / defrost (flags & 0x02), from 0x1C and 0x58.
  {
    HeadUnit unit;
    binary_sensor::BinarySensor preheat;
    unit.set_preheating_binary_sensor(&preheat);
    unsigned publishes = 0;
    preheat.add_on_state_callback([&](bool) { ++publishes; });
    unit.hm("03:FE:1C:13:80:81:3D:44:00:00:68:00:70:00:00:00:00:00:76:6E:00:00:00");
    assert(preheat.has_state() && !preheat.state && publishes == 1);
    assert(unit.tcc_state.preheating == 0);
    unit.hm("03:FE:1C:13:80:81:25:64:02:00:7C:00:10:00:00:00:00:00:76:6E:00:00:00");
    assert(preheat.state && publishes == 2 && unit.tcc_state.preheating == 1);
    unit.classic("03:FE:58:1C:80:81:25:64:02:00:7C:6F:E9:00:10:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:09");
    assert(preheat.state && publishes == 2);
    // Pre-heat alone does not set mode conflict.
    binary_sensor::BinarySensor conflict;
    HeadUnit both;
    both.set_mode_conflict_binary_sensor(&conflict);
    both.set_preheating_binary_sensor(&preheat);
    both.hm("03:FE:1C:13:80:81:25:64:02:00:7C:00:10:00:00:00:00:00:76:6E:00:00:00");
    assert(conflict.has_state() && !conflict.state);
  }
  // Item 3: louvre state from 0x1C/0x58 and from the head's louvre broadcast.
  {
    HeadUnit unit;
    binary_sensor::BinarySensor swing;
    sensor::Sensor position;
    unit.set_louver_swing_binary_sensor(&swing);
    unit.set_louver_position_sensor(&position);
    unsigned swing_publishes = 0, position_publishes = 0;
    swing.add_on_state_callback([&](bool) { ++swing_publishes; });
    position.add_on_state_callback([&](float) { ++position_publishes; });
    unit.hm("03:FE:1C:13:80:81:35:84:00:00:68:00:50:00:00:00:00:00:76:6E:00:00:00");  // default (5)
    assert(swing.has_state() && !swing.state && swing_publishes == 1);
    near(position.state, 5);
    unit.hm("03:FE:1C:13:80:81:35:84:00:00:68:00:50:00:00:00:00:00:76:6E:00:00:00");
    assert(swing_publishes == 1 && position_publishes == 1);
    unit.hm("03:FE:1C:13:80:81:25:64:00:00:7C:00:10:00:00:00:00:00:76:6E:00:00:00");  // swing on (1)
    assert(swing.state && swing_publishes == 2);
    near(position.state, 1);
    unit.hm("03:FE:1C:13:80:81:3D:64:00:00:7C:00:70:00:00:00:00:00:76:6E:00:00:00");  // fixed (7)
    assert(!swing.state);
    near(position.state, 7);
    unit.hm("03:FE:1C:13:80:81:4D:64:00:00:68:00:30:00:00:00:00:00:76:6E:00:00:00");  // cool (3)
    near(position.state, 3);
    // 0x58: mirror at data[10].
    unit.classic("03:FE:58:1C:80:81:25:64:02:00:7C:6F:E9:00:10:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:09");
    assert(swing.state);
    near(position.state, 1);
    // Louvre broadcast (HM-wrapped captures) updates at once: fixed, then swing.
    const auto fixed = hm_wire_frame(hex_bytes("A0 00 10 0A 00 08 03 00 F0 00 4C 21 38 00 E2 1B"));
    assert(fixed.is_hm_wrapped() && fixed.validate_hm_crc16());
    assert(unit.receive_data_frame(&fixed));
    assert(!swing.state);
    near(position.state, 7);
    const auto swing_on = hm_wire_frame(hex_bytes("A0 00 10 0A 00 08 03 00 F0 00 4C 21 08 00 54 B9"));
    assert(swing_on.validate_hm_crc16());
    const unsigned before = position_publishes;
    assert(unit.receive_data_frame(&swing_on));
    assert(swing.state && position_publishes == before + 1);
    near(position.state, 1);
    assert(unit.receive_data_frame(&swing_on));  // repeats publish nothing
    assert(position_publishes == before + 1);
    // From a source other than the configured master it is ignored.
    HeadUnit other(0x00, 0x41);
    binary_sensor::BinarySensor other_swing;
    sensor::Sensor other_position;
    other.set_louver_swing_binary_sensor(&other_swing);
    other.set_louver_position_sensor(&other_position);
    assert(other.receive_data_frame(&swing_on));
    assert(!other_swing.has_state() && !other_position.has_state());
    // A master keep-alive is not a louvre broadcast.
    const auto ping = hm_wire_frame(HM_MASTER_PING);
    assert(other.receive_data_frame(&ping));
    assert(!other_swing.has_state() && !other_position.has_state());
  }
  // The air handler's 0x58 publishes no louvre entities unless configured.
  {
    HeadUnit unit(0x00, 0x41);
    binary_sensor::BinarySensor conflict, preheat, swing;
    sensor::Sensor position;
    unit.set_mode_conflict_binary_sensor(&conflict);
    unit.set_preheating_binary_sensor(&preheat);
    const auto f = hm_wire_frame(hex_bytes("A0 00 58 21 00 08 00 00 FE 00 81 35 44 00 00 6A 72 E9 00 55 55 40 00 00 "
                                           "00 76 6E 55 00 00 00 00 00 01 00 00 00 53 B1"));
    assert(unit.receive_data_frame(&f));
    assert(conflict.has_state() && preheat.has_state());
    assert(!unit.louver_swing_state_.has_value() && !unit.louver_position_state_.has_value());
    assert(!swing.has_state() && !position.has_state());
  }
  // Item 4: five-step fan from the fan code and the half-step flag.
  {
    HeadUnit unit;
    sensor::Sensor step;
    unit.set_fan_step_sensor(&step);
    unsigned publishes = 0;
    step.add_on_state_callback([&](float) { ++publishes; });
    const struct {
      const char *canonical;
      float expected;
    } bars[] = {
        {"03:FE:1C:13:80:81:35:A4:00:00:68:00:50:00:00:00:00:00:76:6E:00:00:00", 1},
        {"03:FE:1C:13:80:81:35:A4:00:00:68:00:50:00:00:00:04:00:76:6E:00:00:00", 2},
        {"03:FE:1C:13:80:81:35:84:00:00:68:00:50:00:00:00:00:00:76:6E:00:00:00", 3},
        {"03:FE:1C:13:80:81:35:84:00:00:68:00:50:00:00:00:04:00:76:6E:00:00:00", 4},
        {"03:FE:1C:13:80:81:35:64:00:00:68:00:50:00:00:00:00:00:76:6E:00:00:00", 5},
        {"03:FE:1C:13:80:81:3D:44:00:00:68:00:70:00:00:00:00:00:76:6E:00:00:00", 0},  // auto
    };
    unsigned expected_publishes = 0;
    for (const auto &bar : bars) {
      unit.hm(bar.canonical);
      near(step.state, bar.expected);
      assert(publishes == ++expected_publishes);
      unit.hm(bar.canonical);  // repeat: no publish
      assert(publishes == expected_publishes);
    }
    // The climate entity's fan mode is unchanged by the half step.
    assert(unit.tcc_state.fan == FAN_PEED_AUTO);
    // 0x58 (classic), 2 bars: half-step flag at data[14].
    unit.classic("03:FE:58:1C:80:81:35:A4:00:00:68:72:E9:00:50:00:00:00:04:00:76:6E:00:00:00:00:00:00:00:00:00:00:96");
    near(step.state, 2);
    // First value after boot is published even when it is auto (0).
    HeadUnit fresh;
    sensor::Sensor first;
    fresh.set_fan_step_sensor(&first);
    fresh.hm("03:FE:1C:13:80:81:3D:44:00:00:68:00:70:00:00:00:00:00:76:6E:00:00:00");
    assert(first.has_state());
    near(first.state, 0);
    assert(status_fan_step(FAN_PEED_HIGH, true) == -1 && status_fan_step(0x06, false) == -1);
  }
  // Item 5: another wired remote's sensor temperature (0x55).
  {
    HeadUnit unit(0x00, 0x41);  // air handler board; the AWSU52 is 0x40
    sensor::Sensor remote_temp;
    binary_sensor::BinarySensor remote_error;
    unit.set_remote_sensor_temperature_sensor(&remote_temp);
    unit.set_remote_error_binary_sensor(&remote_error);
    unsigned publishes = 0;
    remote_temp.add_on_state_callback([&](float) { ++publishes; });
    // HM-wrapped AWSU52 report (remote -> master: mode 08).
    unit.hm("40:00:55:06:08:81:01:71:00:00");
    near(remote_temp.state, 21.5f);
    assert(publishes == 1);
    // It is now recognised as a healthy remote report.
    assert(remote_error.has_state() && !remote_error.state);
    unit.hm("40:00:55:06:08:81:01:71:00:00");
    assert(publishes == 1);
    unit.hm("40:00:55:06:08:81:01:72:00:00");
    near(remote_temp.state, 22.0f);
    assert(publishes == 2);
    // Classic layout from another remote: data[3] too.
    unit.classic("40 00 55 05 08 81 01 6E 00 F6");
    near(remote_temp.state, 20.0f);
    // This board's own report (classic 41 ... 55 05 08 81 00 6D 00) is not published.
    HeadUnit own(0x03, 0x40);
    sensor::Sensor own_temp;
    own.set_remote_sensor_temperature_sensor(&own_temp);
    own.classic("40 03 55 05 08 81 00 6D 00 F7");
    assert(!own_temp.has_state());
  }
}

// HM wire frame for a converted frame (SRC DST OP LEN MODE OPCODE2 tail).
static DataFrame registration_hm(const char *canonical) {
  const auto f = hm_wire_frame(hm_wire_from_canonical(canonical));
  assert(f.is_hm_wrapped() && f.validate_hm_crc16());
  return f;
}

static void registration_setup(TestEstia &unit, uint8_t master, uint8_t remote, bool listening) {
  unit.set_frame_format(FrameFormat::HM);
  unit.set_master_address(master);
  if (remote != 0) unit.set_remote_address(remote);
  unit.set_autonomous(false);
  unit.boot_millis_ = listening ? millis() : millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
}

// Only the ACK of an announce registers the board; the 40-80 s window and a
// remote address change around it.
static void hm_registration_checks() {
  // The head's presence probe as captured on the wire.
  assert(hm_wrap(hex_bytes("A0 00 15 07 00 08 03 00 40 00 08")) ==
         hex_bytes("A0 00 15 07 00 08 03 00 40 00 08 27 92"));
  const auto command = hm_wire_frame(hex_bytes("40:03:11:0B:08:4C:09:2A:6A:00:55:55:00:00:00:54"));
  // The master's ACK of the 30 s 0x15/0x0C keep-alive is not a registration:
  // the wall head's and the air handler's classic form, and the HM one.
  struct Ack {
    uint8_t master, remote;
    DataFrame frame;
  };
  const Ack acks[] = {
      {0x03, 0x40, hm_wire_frame(hex_bytes("03:40:18:08:80:0C:04:03:00:00:48:00:90"))},
      {0x00, 0x41, hm_wire_frame(hex_bytes("00:41:18:08:80:0C:84:03:00:00:48:00:12"))},
      {0x00, 0x41, registration_hm("00:41:18:08:80:0C:84:03:00:00:48:00")},
  };
  for (const auto &ack : acks) {
    for (const auto format : {FrameFormat::HM, FrameFormat::NORMAL}) {
      if (format == FrameFormat::NORMAL && ack.frame.is_hm_wrapped()) continue;
      TestEstia unit;
      registration_setup(unit, ack.master, ack.remote, false);
      unit.set_frame_format(format);
      unit.set_master_address(ack.master);
      unit.remote_reannounce_pending_ = true;
      assert(unit.receive_data_frame(&ack.frame));
      assert(!unit.announce_ack_received_ && unit.remote_reannounce_pending_);
      unit.send_command(command);
      assert(unit.write_queue_.empty());  // Still held.
      unit.registration_tick_();
      unit.hm_announce_step_(millis());
      assert(unit.write_queue_.size() + unit.raw_write_queue_.size() == 1);  // Still announcing.
      // Never answered: commands go out after 80 s all the same.
      unit.write_queue_ = {};
      unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS * 2;
      unit.send_command(command);
      assert(unit.write_queue_.size() == 1);
    }
  }
  // The announce's ACK registers.
  {
    TestEstia classic;
    registration_setup(classic, 0x03, 0x40, false);
    const auto announce_ack = hm_wire_frame(hex_bytes("03:40:18:02:80:0D:D4"));
    assert(classic.receive_data_frame(&announce_ack) && classic.announce_ack_received_);
    classic.registration_tick_();
    classic.hm_announce_step_(millis());
    assert(classic.write_queue_.empty() && classic.raw_write_queue_.empty());
  }

  // The head's presence probe neither registers nor causes any TX.
  {
    TestEstia unit;
    registration_setup(unit, 0x03, 0x40, false);
    const auto probe = hm_wire_frame(hex_bytes("A0 00 15 07 00 08 03 00 40 00 08 27 92"));
    assert(probe.is_hm_wrapped() && probe.dest == 0x40 && probe.data_length == 2);
    assert(unit.is_presence_probe_(&probe));
    for (int i = 0; i < 4; ++i) assert(unit.receive_data_frame(&probe));
    assert(!unit.announce_ack_received_ && unit.write_queue_.empty() && unit.raw_write_queue_.empty());
  }

  // Address collision still wins: the AWSU52 at 0x40 moves an auto-addressed
  // board to 0x41, and the master's ACK to the AWSU52 does not register it.
  {
    TestEstia unit;
    registration_setup(unit, 0x00, 0, true);
    assert(unit.remote_address_ == 0x40);
    const auto query = registration_hm("40:00:15:07:08:0C:81:00:00:48:00");
    assert(unit.receive_data_frame(&query));
    assert(unit.remote_address_ == 0x41);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    assert(unit.receive_data_frame(&query));
    const auto ack = registration_hm("00:40:18:08:80:0C:84:03:00:00:48:00");
    assert(unit.receive_data_frame(&ack));
    assert(unit.remote_address_ == 0x41 && !unit.announce_ack_received_);
    unit.announce_ack_received_ = true;
    // A later collision at our address re-registers.
    const auto clash = registration_hm("41:00:15:07:08:0C:81:00:00:48:00");
    assert(unit.receive_data_frame(&clash));
    assert(unit.remote_address_ == 0x43 && !unit.announce_ack_received_);
    assert(unit.remote_reannounce_pending_);
  }
}

// u-series command ACKs carry four data bytes and echo the command's opcode2.
static void hm_four_byte_command_ack_checks() {
  struct Case {
    uint8_t master, remote;
    const char *command;
  };
  const Case cases[] = {
      // Wall head, setting 18 °C (Dec 15 capture).
      {0x03, 0x40, "40:03:11:0B:08:4C:09:2A:6A:00:55:55:00:00:00:54"},
      // Air handler, the same command from the board at 0x41.
      {0x00, 0x41, "41:00:11:0B:08:4C:09:2A:6A:00:55:55:00:00:00:56"},
  };
  for (const auto &c : cases) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    registration_setup(unit, c.master, c.remote, false);
    unit.announce_ack_received_ = true;
    const auto command = hm_wire_frame(hex_bytes(c.command));
    assert(unit.should_track_command_ack_(command));
    auto quiet = [&]() {
      unit.last_read_millis_ = millis() - 1000;
      unit.last_sent_frame_millis_ = millis() - 1000;
    };
    quiet();
    assert(unit.enqueue_command_(command));
    unit.loop();
    assert(unit.last_unconfirmed_command_.has_value() && unit.last_unconfirmed_command_attempts_ == 1);
    const size_t writes = uart.writes.size();
    assert(writes == 1 && uart.writes.back() == hex_bytes(c.command));

    auto still_pending = [&](const DataFrame &ack) {
      assert(unit.receive_data_frame(&ack));
      assert(unit.last_unconfirmed_command_.has_value());
    };
    // The AWSU52's HM ACKs, addressed to 0x40, never acknowledge 0x41's command.
    if (c.remote == 0x41) {
      still_pending(registration_hm("00:40:18:04:80:A1:00:4C"));
      still_pending(registration_hm("00:40:18:04:80:A1:00:54"));
    }
    // A different echoed opcode2 does not match.
    const uint8_t m = c.master, r = c.remote;
    still_pending(hm_wire_frame({m, r, 0x18, 0x04, 0x80, 0xA1, 0x00, 0x54,
                                 uint8_t(m ^ r ^ 0x18 ^ 0x04 ^ 0x80 ^ 0xA1 ^ 0x54)}));
    // Neither does the marker in the wrong place (opcode2 00, A1 after it).
    still_pending(registration_hm(c.remote == 0x41 ? "00:41:18:04:80:00:A1:4C" : "03:40:18:04:80:00:A1:4C"));

    if (c.remote == 0x40) {
      // The captured classic reply, about 100 ms later.
      const auto ack = hm_wire_frame(hex_bytes("03:40:18:04:80:A1:00:4C:32"));
      assert(!ack.is_hm_wrapped() && unit.receive_data_frame(&ack));
    } else {
      // HM-converted reply addressed to us, as the air handler sends the AWSU52.
      const auto ack = registration_hm("00:41:18:04:80:A1:00:4C");
      assert(unit.receive_data_frame(&ack));
    }
    assert(!unit.last_unconfirmed_command_.has_value());
    // No retries.
    for (int i = 0; i < 3; ++i) {
      quiet();
      unit.last_unconfirmed_command_sent_ms_ = millis() - 1000;
      unit.loop();
    }
    assert(uart.writes.size() == writes);
  }
  // The 2-byte ACK still matches.
  {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    registration_setup(unit, 0x03, 0x40, false);
    unit.announce_ack_received_ = true;
    unit.last_read_millis_ = millis() - 1000;
    unit.last_sent_frame_millis_ = millis() - 1000;
    assert(unit.enqueue_command_(hm_wire_frame(hex_bytes("40:03:11:0B:08:4C:09:2A:6A:00:55:55:00:00:00:54"))));
    unit.loop();
    assert(unit.last_unconfirmed_command_.has_value());
    const auto ack = hm_wire_frame(hex_bytes("03:40:18:02:80:A1:78"));
    assert(unit.receive_data_frame(&ack) && !unit.last_unconfirmed_command_.has_value());
  }
}

// Normal/HM setpoints outside 16-29 °C: u-series units hold 10.0 °C (0x5A).
static void target_range_checks() {
  TestEstia unit;
  registration_setup(unit, 0x03, 0x40, false);
  const auto at_17 = hm_wire_frame(hex_bytes(
      "03:FE:58:1C:80:81:4D:44:04:00:68:71:E9:00:30:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:6D"));
  const auto at_10 = hm_wire_frame(hex_bytes(
      "03:FE:58:1C:80:81:4D:44:04:00:5A:71:E9:00:30:00:00:00:00:00:76:6E:00:00:00:00:00:00:00:00:00:00:5F"));
  unsigned publishes = 0;
  float published = NAN;
  unit.add_on_state_callback([&](climate::Climate &c) {
    ++publishes;
    published = c.target_temperature;
  });
  assert(unit.receive_data_frame(&at_17));
  near(unit.target_temperature, 17.0f);
  const unsigned before = publishes;
  assert(unit.receive_data_frame(&at_10));
  near(unit.tcc_state.target_temp, 10.0f);
  near(unit.target_temperature, 10.0f);
  assert(publishes == before + 1);
  near(published, 10.0f);
  // Normal/HM sanity range is 5-35 °C.
  for (auto format : {FrameFormat::NORMAL, FrameFormat::HM}) {
    TestEstia u;
    u.set_frame_format(format);
    u.target_temperature = 20.0f;
    for (float t : {4.5f, 35.5f}) {
      u.tcc_state.target_temp = t;
      u.sync_from_received_state();
      near(u.target_temperature, 20.0f);
    }
    for (float t : {5.0f, 35.0f}) {
      u.tcc_state.target_temp = t;
      u.sync_from_received_state();
      near(u.target_temperature, t);
    }
  }
  // TU2C keeps 16-29 °C.
  TestEstia tu2c;
  tu2c.set_frame_format(FrameFormat::TU2C);
  tu2c.target_temperature = 20.0f;
  for (float t : {10.0f, 15.5f, 29.5f}) {
    tu2c.tcc_state.target_temp = t;
    tu2c.sync_from_received_state();
    near(tu2c.target_temperature, 20.0f);
  }
  tu2c.tcc_state.target_temp = 16.0f;
  tu2c.sync_from_received_state();
  near(tu2c.target_temperature, 16.0f);
}

// HM wire 0x1A reply from `src` to `dst`: status 2C with a 16-bit value, or A2.
static DataFrame hm_monitor_reply(uint8_t src, uint8_t dst, uint16_t value, bool available = true) {
  std::vector<uint8_t> wire{0xA0, 0x00, 0x1A, 0x0D, 0x00, 0x08, src, 0x00, dst, 0x00, 0xEF, 0x00, 0x80, 0x00};
  if (available) {
    wire.insert(wire.end(), {0x2C, uint8_t(value >> 8), uint8_t(value)});
  } else {
    wire.insert(wire.end(), {0xA2, 0x00, 0x2C});
  }
  const auto f = hm_wire_frame(hm_wrap(wire));
  assert(f.is_hm_wrapped() && f.validate_hm_crc16());
  return f;
}

static void hm_monitor_setup(TestEstia &unit) {
  unit.set_frame_format(FrameFormat::HM);
  unit.set_master_address(0x00);
  unit.set_remote_address(0x41);
  unit.set_autonomous(false);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  unit.announce_ack_received_ = true;
  unit.read_only_ = false;
  // The u-series settings these checks model (README's recommended block).
  unit.set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
  unit.set_monitor_code_table_vrf(true);
  unit.set_restore_power_after_setting_mode(true);
  unit.set_setting_mode_guard(true);
}

// Answer the board's outstanding query for `id` with `reply`.
static void hm_monitor_answer(TestEstia &unit, uint8_t id, const DataFrame &reply) {
  unit.last_sensor_query_id_ = id;
  unit.sensor_query_outstanding_ = true;
  assert(unit.receive_data_frame(&reply));
  assert(!unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == 0xFF);
}

// Captured wire bytes, through the real reader, for decoders that read the
// converted mode and opcode2 bytes.
static void hm_captured_wire_checks() {
  const auto wire = [](const char *text) { return hm_wire_frame(hex_bytes(text)); };

  // The master's ACK of the 15/0C query doesn't register the board.
  {
    TestEstia unit;
    registration_setup(unit, 0x00, 0x40, false);
    const auto ack = wire("A0 00 18 0D 00 08 00 00 40 00 0C 84 03 00 00 48 00 2D FE");
    assert(unit.receive_data_frame(&ack) && !unit.announce_ack_received_);
  }

  // A remote's HM announce counts for address collision detection.
  {
    TestEstia unit;
    registration_setup(unit, 0x00, 0, true);
    assert(unit.remote_address_ == 0x40);
    const auto announce = wire("A0 00 15 07 00 00 40 00 F0 00 0D 07 CB");
    assert(unit.receive_data_frame(&announce) && unit.remote_address_ == 0x41);
  }

  // Monitor scan replies: a value, not available, and busy (retried once).
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    unit.set_master_address(0x00);
    unit.set_remote_address(0x41);
    auto &scan = unit.scan_;
    scan.active = true;
    scan.first = 0x00;
    scan.last = 0xFE;
    const auto reply = [&](const char *text) {
      scan.awaiting = true;
      const auto f = wire(text);
      assert(unit.receive_data_frame(&f) && !scan.awaiting);
    };
    reply("A0 00 1A 0D 00 08 00 00 41 00 EF 00 80 00 2C 00 3F 1F 7C");
    assert(scan.answered == 1 && scan.other == 0);
    reply("A0 00 1A 0D 00 08 00 00 41 00 EF 00 80 00 A3 00 2C 7B 4D");
    assert(scan.retried && scan.a3 == 0);
    reply("A0 00 1A 0D 00 08 00 00 41 00 EF 00 80 00 A3 00 2C 7B 4D");
    assert(scan.a3 == 1 && scan.other == 0);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    reply("A0 00 1A 0D 00 08 03 00 40 00 EF 00 80 00 A2 00 2C 92 DF");
    assert(scan.a2 == 1 && scan.other == 0);
  }

#ifdef USE_TOSHIBA_AB_FUNCTIONS
  // A wired remote switching night operation on.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    unit.set_master_address(0x00);
    unit.set_remote_address(0x41);
    ToshibaAbFunctionSwitch night{&unit, 0};
    unit.set_function_switch(0, &night);
    const auto on = wire("A0 00 11 0C 00 00 40 08 00 00 54 04 20 00 00 00 70 9C");
    assert(unit.receive_data_frame(&on));
    assert(night.state && unit.function_on_[0] && unit.function_known_[0]);
  }
#endif
}

// A raw HM frame comes back from the reader converted: it is still our echo.
static void hm_raw_echo_checks() {
  const auto raw = hex_bytes("A0 00 15 09 00 00 40 08 00 00 07 00 C2 F3 DC");
  for (const bool sent : {true, false}) {
    RecordingUart uart;
    TestEstia unit;
    unit.set_uart_parent(&uart);
    registration_setup(unit, 0x00, 0, false);
    assert(unit.remote_address_ == 0x40);
    unit.announce_ack_received_ = true;  // Otherwise raw frames are refused.
    if (sent) {
      unit.last_read_millis_ = millis() - 1000;
      unit.last_sent_frame_millis_ = millis() - 1000;
      assert(unit.send_raw_frame_from_text("A0:00:15:09:00:00:40:08:00:00:07:00:C2:F3:DC"));
      unit.loop();
      assert(uart.writes.size() == 1 && uart.writes.back() == raw);
    }
    const auto heard = hm_wire_frame(raw);
    assert(unit.receive_data_frame(&heard));
    // Sent by us: swallowed. Otherwise it is another remote at our address.
    assert((unit.remote_address_ == 0x40) == sent);
  }
}

// The board announces in HM on an HM bus. Frames are wire bytes, replies go
// through the real reader.
static const char *const HM_ANNOUNCE_40 = "A0 00 15 07 00 00 40 00 F0 00 0D 07 CB";
static const char *const HM_ANNOUNCE_41 = "A0 00 15 07 00 00 41 00 F0 00 0D 0C 8F";
static const char *const HM_BUSY_03_40 = "A0 00 18 09 00 08 03 00 40 00 A3 00 0D B4 51";
static const char *const HM_BUSY_00_41 = "A0 00 18 09 00 08 00 00 41 00 A3 00 0D 17 7B";

static DataFrame hm_accepted(uint8_t master) {
  auto wire = hex_bytes(master == 0x03 ? "A0 00 18 27 00 08 03 00 40 00 0D 08 03"
                                       : "A0 00 18 27 00 08 00 00 41 00 0D 08 00");
  wire.insert(wire.end(), 30, 0xFE);
  const auto crc = hex_bytes(master == 0x03 ? "87 21" : "0B A5");
  wire.insert(wire.end(), crc.begin(), crc.end());
  const auto f = hm_wire_frame(wire);
  assert(f.is_hm_wrapped() && f.validate_hm_crc16());
  return f;
}

struct AnnounceUnit : TestEstia {
  RecordingUart uart;
  // remote == 0 leaves the address automatic (0x40).
  AnnounceUnit(uint8_t master, uint8_t remote) {
    set_uart_parent(&uart);
    registration_setup(*this, master, remote, false);
    master_address_confirmed_ = true;
  }
  void transmit() {
    last_read_millis_ = millis() - 1000;
    last_sent_frame_millis_ = millis() - 1000;
    loop();
  }
  // Time passing, without waiting for it.
  void elapse(uint32_t ms) {
    boot_millis_ -= ms;
    announce_ms_ -= ms;
    announce_round_ms_ -= ms;
    remote_reannounce_started_ms_ -= ms;
    last_tx_frame_millis_ -= ms;
  }
  // The next announce of a round is due within a second: it goes out, alone.
  void announce(const char *wire) {
    const size_t sent = uart.writes.size();
    elapse(1000);
    transmit();
    assert(write_queue_.empty() && raw_write_queue_.empty());
    assert(uart.writes.size() == sent + 1 && uart.writes.back() == hex_bytes(wire));
  }
  struct Sent {
    uint32_t at;
    std::vector<uint8_t> wire;
  };
  std::vector<Sent> sent_log;
  uint32_t clock{0};
  // Run the loop for a while in 50 ms steps, noting what went out and when.
  void run(uint32_t ms) {
    for (const uint32_t end = clock + ms; clock < end; clock += 50) {
      const size_t sent = uart.writes.size();
      transmit();
      for (size_t i = sent; i < uart.writes.size(); ++i) sent_log.push_back({clock, uart.writes[i]});
      elapse(50);
    }
  }
  void receive(const char *wire) {
    const auto f = hm_wire_frame(hex_bytes(wire));
    assert(receive_data_frame(&f));
  }
  bool command_allowed() {
    send_command(hm_wire_frame(hex_bytes("40:03:11:0B:08:4C:09:2A:6A:00:55:55:00:00:00:54")));
    return write_queue_.size() == 1;
  }
};

static void hm_announce_bytes_checks() {
  struct Case {
    uint8_t master, remote;
    const char *wire;
  };
  for (const auto &c : {Case{0x03, 0x40, HM_ANNOUNCE_40}, Case{0x00, 0x41, HM_ANNOUNCE_41}}) {
    AnnounceUnit unit(c.master, c.remote);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS + 1000;
    unit.remote_announce();
    assert(unit.write_queue_.empty() && unit.raw_write_queue_.empty());
    unit.transmit();
    assert(unit.uart.writes.empty());
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    unit.announce(c.wire);
  }
}

static void hm_announce_accepted_checks() {
  for (const uint8_t master : {0x03, 0x00}) {
    const uint8_t remote = master == 0x03 ? 0x40 : 0x41;
    AnnounceUnit unit(master, remote);
    unit.announce(remote == 0x40 ? HM_ANNOUNCE_40 : HM_ANNOUNCE_41);
    assert(!unit.command_allowed());
    const auto reply = hm_accepted(master);
    assert(unit.is_announce_ack_frame_(&reply));
    assert(unit.receive_data_frame(&reply) && unit.announce_ack_received_);
    unit.run(60000);
    assert(unit.sent_log.empty());
    assert(unit.command_allowed());
  }
  // An answer addressed to another remote.
  for (const uint8_t master : {0x03, 0x00}) {
    const uint8_t remote = master == 0x03 ? 0x41 : 0x40;
    AnnounceUnit unit(master, remote);
    unit.announce(remote == 0x40 ? HM_ANNOUNCE_40 : HM_ANNOUNCE_41);
    const auto reply = hm_accepted(master);
    assert(unit.receive_data_frame(&reply) && !unit.announce_ack_received_);
    assert(!unit.command_allowed());
  }
}

static void hm_announce_busy_checks() {
  for (const uint8_t master : {0x03, 0x00}) {
    const uint8_t remote = master == 0x03 ? 0x40 : 0x41;
    const char *announce = remote == 0x40 ? HM_ANNOUNCE_40 : HM_ANNOUNCE_41;
    AnnounceUnit unit(master, remote);
    unit.announce(announce);
    const auto busy = hm_wire_frame(hex_bytes(master == 0x03 ? HM_BUSY_03_40 : HM_BUSY_00_41));
    assert(busy.is_hm_wrapped() && busy.validate_hm_crc16() && !unit.is_announce_ack_frame_(&busy));
    // Converted: 03 40 18 04 80 A3 00 0D.
    assert(busy.data_length == 4 && busy.raw[5] == 0xA3 && busy.raw[7] == 0x0D);
    assert(unit.receive_data_frame(&busy) && !unit.announce_ack_received_);
    unit.announce(announce);
    unit.announce(announce);
    assert(unit.receive_data_frame(&busy));
    const auto reply = hm_accepted(master);
    assert(unit.receive_data_frame(&reply) && unit.announce_ack_received_);
    unit.run(60000);
    assert(unit.sent_log.empty());
  }
}

static const char *const CLASSIC_ANNOUNCE_40 = "40 F0 15 02 00 0D AA";

// A whole round starting at `start`, from the log at `first`.
static void expect_round(const AnnounceUnit &unit, size_t first, uint32_t start) {
  static const uint32_t OFFSET[] = {0, 1000, 2000, 3000, 3750, 4500};
  assert(unit.sent_log.size() >= first + 6);
  for (int i = 0; i < 6; ++i) {
    const auto &sent = unit.sent_log[first + i];
    assert(sent.wire == hex_bytes(i < 3 ? HM_ANNOUNCE_40 : CLASSIC_ANNOUNCE_40));
    assert(sent.at + 300 >= start + OFFSET[i] && sent.at <= start + OFFSET[i] + 300);
  }
}

// Never answered: the schedule, then a round every 30 s for as long as it takes,
// and registration when the unit is back.
static void hm_announce_silent_checks() {
  for (const bool hm_framing : {false, true}) {
    AnnounceUnit unit(0x03, 0x40);
    unit.set_hm_transmit_framing(hm_framing);
    unit.run(300000);
    // Rounds 9.5 s apart for the first 80 s after boot (40 s on), then 30 s.
    const uint32_t rounds[] = {0, 9500, 19000, 28500, 38000, 68000, 98000, 128000, 158000, 188000, 218000, 248000, 278000};
    size_t first = 0;
    for (size_t i = 0; i < sizeof(rounds) / sizeof(rounds[0]); ++i, first += 6) expect_round(unit, first, rounds[i]);
    assert(unit.sent_log.size() == first && !unit.announce_ack_received_);
    assert(unit.command_allowed());  // As before, once 80 s have passed.
    unit.write_queue_ = {};
    unit.run(9000);  // The next round, at 308 s.
    assert(unit.sent_log.size() > first);
    const auto reply = hm_accepted(0x03);
    assert(unit.receive_data_frame(&reply) && unit.announce_ack_received_);
    const size_t total = unit.sent_log.size();
    unit.run(60000);
    assert(unit.sent_log.size() == total && unit.write_queue_.empty() && unit.raw_write_queue_.empty());
  }
}

// A unit that only knows classic, and one that only answers the keep-alive: its
// ACK is not a registration.
static void hm_announce_classic_only_checks() {
  AnnounceUnit unit(0x03, 0x40);
  unit.run(3100);  // Three HM, the first classic.
  assert(unit.sent_log.size() == 4 && unit.sent_log.back().wire == hex_bytes(CLASSIC_ANNOUNCE_40));
  const auto hm = hm_accepted(0x03);
  DataFrame classic{};
  std::memcpy(classic.raw, hm.raw, hm.size());
  classic.data_length = hm.data_length;
  assert(unit.is_announce_ack_frame_(&classic));
  assert(unit.receive_data_frame(&classic) && unit.announce_ack_received_);
  unit.run(60000);
  assert(unit.sent_log.size() == 4);

  AnnounceUnit asked(0x03, 0x40);
  asked.run(15600);
  assert(asked.sent_log.size() == 12);
  asked.receive("03:40:18:08:80:0C:04:03:00:00:48:00:90");
  assert(!asked.announce_ack_received_ && !asked.command_allowed());
  asked.run(10000);
  assert(asked.sent_log.size() > 12);
}

// An announce still waiting for the bus is not sent again, nor passed over.
static void hm_announce_queued_checks() {
  AnnounceUnit unit(0x03, 0x40);
  for (int i = 0; i < 20; ++i) {
    unit.elapse(1000);
    unit.hm_announce_step_(millis());
    assert(unit.raw_write_queue_.size() == 1 && unit.write_queue_.empty());
  }
  // Accepted while one is queued: it is withdrawn.
  const auto reply = hm_accepted(0x03);
  assert(unit.receive_data_frame(&reply));
  unit.run(5000);
  assert(unit.sent_log.empty() && unit.raw_write_queue_.empty() && unit.write_queue_.empty());
}

// frame_format: auto with master: auto, through the real loop(). The unit pings
// every 5 s; a classic one accepts the first announce it hears.
struct AutoBoard : TestEstia {
  RecordingUart uart;
  std::vector<std::pair<uint32_t, std::vector<uint8_t>>> sent;
  uint32_t clock{0};
  std::optional<uint32_t> registered_at;
  AutoBoard() {
    set_uart_parent(&uart);
    set_frame_format_auto();
    boot_millis_ = millis();
    can_read_packet = true;  // past the first quiet gap on the bus
  }
  // From boot, in 50 ms steps, with the 2 s registration tick.
  void run(uint32_t ms, const std::vector<uint8_t> &ping, const char *accept) {
    for (const uint32_t end = clock + ms; clock < end; clock += 50) {
      if (clock % 5000 == 1000) uart.rx.insert(uart.rx.end(), ping.begin(), ping.end());
      if (clock % 2000 == 0) registration_tick_();
      const size_t before = uart.writes.size();
      last_sent_frame_millis_ = millis() - 1000;
      last_read_millis_ = millis() - 1000;
      last_master_keepalive_ms_.reset();
      loop();
      for (size_t i = before; i < uart.writes.size(); ++i) {
        sent.push_back({clock, uart.writes[i]});
        if (accept != nullptr && uart.writes[i].size() > 6 && uart.writes[i][1] == 0xF0) {
          const auto reply = hex_bytes(accept);
          uart.rx.insert(uart.rx.end(), reply.begin(), reply.end());
        }
      }
      if (announce_ack_received_ && !registered_at) registered_at = clock;
      boot_millis_ -= 50;
      last_tx_frame_millis_ -= 50;
      announce_ms_ -= 50;
      announce_round_ms_ -= 50;
    }
  }
  size_t classic_announces() const {
    size_t n = 0;
    for (const auto &s : sent) n += s.second.size() > 6 && s.second[1] == 0xF0 && s.second[2] == 0x15;
    return n;
  }
};

// A classic unit at 0x03: announced to at 40 s and registered by its answer, the
// same frames at the same times as on call-level.
static void auto_classic_unit_checks() {
  AutoBoard board;
  board.run(120000, hex_bytes("03 FE 10 02 80 8A E5"), "03 40 18 02 80 0D D4");
  assert(board.classic_announces() == 1);
  assert(board.sent[0].second == hex_bytes("40 F0 15 02 00 0D AA"));
  assert(board.sent[0].first >= 40000 && board.sent[0].first <= 40100);
  assert(board.registered_at && *board.registered_at <= board.sent[0].first + 200);
  assert(board.master_address_ == 0x03 && board.frame_format_confirmed_ &&
         board.data_reader.frame_format() == FrameFormat::NORMAL);
}

// HM units: once any wrapped frame with a good CRC has been heard, no classic
// announce until the bus is identified.
static void auto_hm_unit_checks() {
  // At 0x03: master: auto does not identify HM from its frames, so nothing is
  // announced at all.
  {
    AutoBoard board;
    board.run(300000, hm_wrap(hex_bytes("A0 00 10 07 00 08 03 00 FE 00 8A")), nullptr);
    assert(board.hm_frame_seen_ && board.classic_announces() == 0 && !board.frame_format_confirmed_);
  }
  // At 0x00: identified by its first frame, then HM announces first.
  {
    AutoBoard board;
    board.run(45000, hm_wrap(hex_bytes("A0 00 10 07 00 08 00 00 FE 00 8A")), nullptr);
    assert(board.frame_format_confirmed_ && board.data_reader.frame_format() == FrameFormat::HM);
    assert(board.sent[0].second == hex_bytes(HM_ANNOUNCE_40) && board.sent[0].first <= 40100);
  }
  // Any address counts (here a wired remote's frame), before or after 40 s; a
  // bad CRC does not.
  {
    AutoBoard board;
    auto remote = hm_wrap(hex_bytes("A0 00 15 07 00 00 41 00 F0 00 0D"));
    board.run(120000, remote, nullptr);
    assert(board.hm_frame_seen_ && board.classic_announces() == 0);
    AutoBoard noisy;
    remote.back() ^= 1;
    noisy.run(41000, remote, nullptr);
    assert(!noisy.hm_frame_seen_ && noisy.classic_announces() == 1);
  }
}

static void hm_announce_echo_checks() {
  AnnounceUnit unit(0x03, 0);
  assert(unit.remote_address_ == 0x40);
  unit.announce(HM_ANNOUNCE_40);
  unit.receive(HM_ANNOUNCE_40);
  assert(unit.remote_address_ == 0x40 && !unit.announce_ack_received_);
  // The same bytes after the echo window are a wired remote's: address taken.
  unit.last_tx_frame_millis_ = millis() - ToshibaAbClimate::ECHO_MATCH_WINDOW_MS - 1;
  unit.receive(HM_ANNOUNCE_40);
  assert(unit.remote_address_ == 0x41 && !unit.announce_ack_received_);
}

static void hm_announce_collision_checks() {
  const auto other = hex_bytes("A0 00 15 09 00 00 40 08 00 00 07 00 C2 F3 DC");
  AnnounceUnit unit(0x00, 0);
  for (int i = 0; i < 2; ++i) unit.announce(HM_ANNOUNCE_40);
  unit.elapse(1000);
  unit.hm_announce_step_(millis());  // Third announce still queued.
  assert(unit.enqueue_raw_frame_(other));
  unit.last_tx_frame_millis_ = millis() - ToshibaAbClimate::ECHO_MATCH_WINDOW_MS - 1;
  unit.receive(HM_ANNOUNCE_40);  // The wired remote.
  assert(unit.remote_address_ == 0x41 && !unit.announce_ack_received_ && unit.write_queue_.empty());
  assert(unit.raw_write_queue_.size() == 1 && unit.raw_write_queue_.front() == other);
  unit.uart.writes.clear();
  unit.transmit();
  unit.transmit();
  assert(unit.uart.writes.size() == 2 && unit.uart.writes[0] == other);
  assert(unit.uart.writes[1] == hex_bytes(HM_ANNOUNCE_41));
  // The rounds started again: two more HM announces, then classic.
  for (int i = 0; i < 2; ++i) unit.announce(HM_ANNOUNCE_41);
  unit.announce("41 F0 15 02 00 0D AB");
}

static void hm_announce_read_only_checks() {
  AnnounceUnit unit(0x03, 0x40);
  unit.set_read_only(true);
  unit.run(60000);
  unit.remote_announce();
  assert(unit.write_queue_.empty() && unit.raw_write_queue_.empty());
  unit.transmit();
  assert(unit.uart.writes.empty());
  // Nothing was counted while nothing could be sent.
  unit.set_read_only(false);
  unit.announce(HM_ANNOUNCE_40);
}

static void classic_announce_checks() {
  AnnounceUnit unit(0x03, 0x40);
  unit.set_frame_format(FrameFormat::NORMAL);
  unit.set_master_address(0x03);
  unit.master_address_confirmed_ = true;
  unit.registration_tick_();
  // The announce alone, no status query with it.
  assert(unit.raw_write_queue_.empty() && unit.write_queue_.size() == 1);
  unit.transmit();
  assert(unit.uart.writes.size() == 1);
  assert(unit.uart.writes[0] == hex_bytes("40 F0 15 02 00 0D AA"));
}

static void hm_dn_reply_checks() {
  // An outdoor DN read's reply (status 0x14) arriving while a monitor query is
  // outstanding is not its answer: the query stays pending, and the real reply
  // is still taken.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
    unit.set_monitor_code_table_vrf(true);
    unit.set_master_address(0x00);
    unit.set_remote_address(0x41);
    sensor::Sensor ta;
    unit.add_polled_sensor(0x02, 1.0f, 0, &ta);
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    const auto dn = hm_wire_frame(hm_wrap({0xA0, 0x00, 0x1A, 0x11, 0x00, 0x08, 0x00, 0x00, 0x41, 0x00, 0xEF, 0x00, 0x80,
                                           0x00, 0x14, 0x00, 0x19, 0x01, 0x03, 0x00, 0x00}));
    assert(dn.is_hm_wrapped() && dn.validate_hm_crc16() && unit.is_dn_reply_(&dn));
    assert(unit.receive_data_frame(&dn));
    assert(!ta.has_state());
    assert(unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == 0x02);
    hm_monitor_answer(unit, 0x02, hm_monitor_reply(0x00, 0x41, 0x0048));
    near(ta.state, 22.222f);
  }
}

// The wired AWSU52's 30 s ping on the air handler bus (captured 2026-12-21), HM-wrapped: it has no mode byte,
// and it is how the remote is listed in the bus inventory.
static void hm_remote_ping_checks() {
  TestEstia unit;
  unit.set_frame_format(FrameFormat::HM);
  unit.set_master_address(0x00);
  unit.set_remote_address(0x41);
  text_sensor::TextSensor remotes;
  unit.set_remote_addresses_text_sensor(&remotes);
  unit.boot_millis_ = millis();  // inside the discovery period
  const auto f = hm_wire_frame(hex_bytes("A0 00 15 0C 00 00 40 08 00 00 0C 81 00 00 48 00 49 E8"));
  assert(f.is_hm_wrapped() && f.validate_hm_crc16());
  assert(unit.receive_data_frame(&f));
  assert(unit.discovered_remotes_.test(0x40) && unit.discovered_remotes_.count() == 1);
  assert(remotes.state == "0x40");
  assert(unit.master_address_ == 0x00 && unit.remote_address_ == 0x41);
}

// HM service-monitor codes (air handler 0x00, board 0x41), scales and back-off.
static void hm_monitor_checks() {
  // Default scale by code, from tonight's captures.
  struct Code {
    uint8_t id;
    uint16_t raw;
    float expected;
  };
  const Code codes[] = {
      {0x02, 0x0048, 22.222f},  // TA 72 °F
      {0x03, 0x004A, 23.333f},  // TCJ 74 °F
      {0x05, 0x005C, 33.333f},  // TC1 92 °F
      {0x19, 0x0022, 1.111f},   // TO 34 °F
      {0x12, 0x0083, 55.0f},    // TD 131 °F
      {0x1A, 0x004D, 25.0f},    // TL1 77 °F
      {0x10, 0x048E, 116.6f},   // Pd psi x10
      {0x11, 0x041C, 105.2f},   // Ps psi x10
      {0x0B, 0x0029, 4.1f},     // total indoor capacity, tons x10
      {0x08, 0x0003, 30.0f},    // PMV pulses x1/10
      {0x0A, 0x0004, 4.0f},     // connected indoor units
      {0xB5, 0x0010, 160.0f},   // power W x1/10 (manual only)
      {0xB6, 0x0012, 1800.0f},  // energy Wh x1/100 (manual only)
      {0x0E, 0x0002, 2.0f},     // unknown: raw
      // Read on a u-series VRF, raw by default.
      {0x6F, 0x0028, 40.0f},    // outdoor unit capacity, tons x10
      {0xB0, 0x0001, 1.0f},     // heat/cool recovery control
      {0xB8, 0x270F, 9999.0f},  // termination resistor: 9999 none
      {0xB9, 0x0001, 1.0f},     // communications protocol
      {0xBA, 0x0001, 1.0f},     // U line speed
      {0xBB, 0x0000, 0.0f},     // demand control
      {0x66, 0x0067, 10.3f},    // compressor current, A x10
      {0x68, 0x01A1, 41.7f},    // compressor speed, rps x10
      {0x6B, 0x004C, 24.444f},  // compressor heat sink 76 °F
  };
  for (const auto &c : codes) {
    TestEstia unit;
    hm_monitor_setup(unit);
    sensor::Sensor intake, polled;
    unit.set_intake_air_temperature_sensor(&intake);
    unit.add_polled_sensor(c.id, 1.0f, 0, &polled);
    hm_monitor_answer(unit, c.id, hm_monitor_reply(0x00, 0x41, c.raw));
    near(polled.state, c.expected);
    assert(intake.has_state() == (c.id == 0x02));
    if (c.id == 0x02) near(intake.state, c.expected);
  }

  // Explicit scales, and a legacy numeric factor on top of the default.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    sensor::Sensor raw, div10, mul10, mul100, temp, factor;
    unit.add_polled_sensor(0x10, 1.0f, 0, &raw, uint8_t(MonitorScale::RAW));
    unit.add_polled_sensor(0x10, 0.1f, 0, &div10, uint8_t(MonitorScale::DIV10));
    unit.add_polled_sensor(0x10, 10.0f, 0, &mul10, uint8_t(MonitorScale::MUL10));
    unit.add_polled_sensor(0x10, 100.0f, 0, &mul100, uint8_t(MonitorScale::MUL100));
    unit.add_polled_sensor(0x10, 1.0f, 0, &temp, uint8_t(MonitorScale::TEMPERATURE));
    unit.add_polled_sensor(0x10, 2.0f, 0, &factor);
    hm_monitor_answer(unit, 0x10, hm_monitor_reply(0x00, 0x41, 0x048E));
    near(raw.state, 1166.0f);
    near(div10.state, 116.6f);
    near(mul10.state, 11660.0f);
    near(mul100.state, 116600.0f);
    near(temp.state, (1166 - 32) / 1.8f);
    near(factor.state, 233.2f);
  }

  // celsius and a negative value.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    unit.set_monitor_temperature_celsius(true);
    sensor::Sensor to;
    unit.add_polled_sensor(0x19, 1.0f, 0, &to);
    hm_monitor_answer(unit, 0x19, hm_monitor_reply(0x00, 0x41, 0x0016));
    near(to.state, 22.0f);
    unit.set_monitor_temperature_celsius(false);
    hm_monitor_answer(unit, 0x19, hm_monitor_reply(0x00, 0x41, 0xFFF6));
    near(to.state, -23.333f);
  }

  // A2: nothing published; three in a row back off to every 30 minutes; a
  // later success resets.
  for (uint8_t id : {uint8_t(0x07), uint8_t(0x02)}) {
    TestEstia unit;
    hm_monitor_setup(unit);
    sensor::Sensor intake, polled;
    unit.set_intake_air_temperature_sensor(&intake);
    if (id != 0x02) unit.add_polled_sensor(id, 1.0f, 0, &polled);
    unsigned publishes = 0;
    (id == 0x02 ? intake : polled).add_on_state_callback([&](float) { ++publishes; });
    auto *backoff = unit.monitor_backoff_(id);
    assert(backoff != nullptr);
    for (uint8_t i = 1; i <= MONITOR_BACKOFF_MISSES; ++i) {
      assert(unit.enqueue_sensor_query_(id));
      unit.pending_count_ = 0;
      hm_monitor_answer(unit, id, hm_monitor_reply(0x00, 0x41, 0, false));
      assert(backoff->misses == i);
    }
    assert(publishes == 0);
    assert(!unit.enqueue_sensor_query_(id));
    backoff->last_poll_ms = millis() - MONITOR_BACKOFF_INTERVAL_MS + 1000;
    assert(!unit.enqueue_sensor_query_(id));
    backoff->last_poll_ms = millis() - MONITOR_BACKOFF_INTERVAL_MS;
    assert(unit.enqueue_sensor_query_(id));  // The 30-minute retry.
    unit.pending_count_ = 0;
    assert(!unit.enqueue_sensor_query_(id));
    hm_monitor_answer(unit, id, hm_monitor_reply(0x00, 0x41, 0, false));
    assert(backoff->misses == MONITOR_BACKOFF_MISSES + 1 && publishes == 0);
    assert(!unit.enqueue_sensor_query_(id));
    // A successful reply resets the back-off.
    hm_monitor_answer(unit, id, hm_monitor_reply(0x00, 0x41, 0x0048));
    assert(backoff->misses == 0 && publishes == 1);
    assert(unit.enqueue_sensor_query_(id));
  }

  // A reply to the AWSU52 at 0x40 never satisfies the board's (0x41)
  // outstanding query; a reply with no query outstanding is ignored too.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    sensor::Sensor to;
    unit.add_polled_sensor(0x19, 1.0f, 0, &to);
    unit.send_sensor_query(0x19);
    assert(unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == 0x19);
    const auto theirs = hm_monitor_reply(0x00, 0x40, 0x0022);
    assert(unit.receive_data_frame(&theirs));
    assert(unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == 0x19 && !to.has_state());
    const auto theirs_a2 = hm_monitor_reply(0x00, 0x40, 0, false);
    assert(unit.receive_data_frame(&theirs_a2));
    assert(unit.sensor_query_outstanding_ && unit.monitor_backoff_(0x19)->misses == 0);
    const auto theirs_classic = hm_wire_frame(hex_bytes("00 40 1A 07 80 EF 80 00 2C 00 22 BC"));
    assert(unit.receive_data_frame(&theirs_classic));
    assert(unit.sensor_query_outstanding_ && !to.has_state());
    const auto ours = hm_monitor_reply(0x00, 0x41, 0x0022);
    assert(unit.receive_data_frame(&ours));
    assert(!unit.sensor_query_outstanding_);
    near(to.state, 1.111f);
    // Nothing outstanding: an addressed reply publishes nothing.
    const auto stray = hm_monitor_reply(0x00, 0x41, 0x0050);
    assert(unit.receive_data_frame(&stray));
    near(to.state, 1.111f);
  }

  // One query at a time, at least 2 s apart.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    assert(unit.enqueue_sensor_query_(0x19) && unit.enqueue_sensor_query_(0x12));
    unit.last_sensor_query_ms_ = millis() - MONITOR_QUERY_SPACING_MS;
    unit.drain_sensor_query_queue_();
    assert(unit.write_queue_.size() == 1 && unit.last_sensor_query_id_ == 0x19);
    unit.write_queue_ = {};
    unit.drain_sensor_query_queue_();  // Still outstanding.
    assert(unit.write_queue_.empty());
    const auto ours = hm_monitor_reply(0x00, 0x41, 0x0022);
    assert(unit.receive_data_frame(&ours) && !unit.sensor_query_outstanding_);
    unit.drain_sensor_query_queue_();  // Answered, but within 2 s.
    assert(unit.write_queue_.empty());
    unit.last_sensor_query_ms_ = millis() - MONITOR_QUERY_SPACING_MS;
    unit.drain_sensor_query_queue_();
    assert(unit.write_queue_.size() == 1 && unit.last_sensor_query_id_ == 0x12);
  }

  // Classic TCC-Link keeps its decoding: raw times the numeric factor, with
  // no default table.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    unit.set_frame_format(FrameFormat::NORMAL);
    sensor::Sensor pd, scaled, ta;
    unit.add_polled_sensor(0x10, 1.0f, 0, &pd);
    unit.add_polled_sensor(0x10, 0.1f, 0, &scaled, uint8_t(MonitorScale::DIV10));
    unit.set_intake_air_temperature_sensor(&ta);
    unit.last_sensor_query_id_ = 0x10;
    unit.sensor_query_outstanding_ = true;
    const auto pd_reply = hm_wire_frame(hex_bytes("00 41 1A 07 80 EF 80 00 2C 04 8E 15"));
    assert(unit.receive_data_frame(&pd_reply));
    near(pd.state, 1166.0f);
    near(scaled.state, 116.6f);
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    const auto ta_reply = hm_wire_frame(hex_bytes("00 41 1A 07 80 EF 80 00 2C FF FE 9E"));
    unit.set_intake_air_valid_range(-40.0f, 60.0f);  // -2 °C is outside the default 0-45
    assert(unit.receive_data_frame(&ta_reply));
    near(ta.state, -2.0f);
  }
}

// Captured field-setting session frames (u-series VRF, 2026-12-20), wire bytes with CRC.
namespace setting_frames {
// Air handler bus: AWSU52 0x40, master 0x00.
const char *const ENTER_10_61 = "A0 00 10 08 00 00 40 00 FE 00 61 00 10 FC";
const char *const ENTER_12_61 = "A0 00 12 0C 00 00 40 08 00 00 FE 00 EF 00 61 00 82 D3";
const char *const ENTER_12_64 = "A0 00 12 0C 00 00 40 08 00 00 FE 00 EF 00 64 00 FC 6B";
const char *const WAITING = "A0 00 17 0F 00 00 40 08 00 01 37 00 EF 00 14 F5 00 00 00 03 7A";
const char *const CONFIRM = "A0 00 13 0C 00 00 40 08 00 00 80 00 EF 00 64 01 6F AB";
const char *const CONFIRM_REPLY = "A0 00 1A 0D 00 08 00 00 40 00 EF 00 80 00 A1 00 64 4D 44";
const char *const DN_READ = "A0 00 17 0F 00 00 40 08 00 00 80 00 EF 00 14 F5 00 27 00 64 FE";
// 14 00 27 00 02 00 02: outdoor DN 027 (night operation level), value 0x00, maximum 0x02. The component
// never decodes it.
const char *const DN_READ_REPLY = "A0 00 1A 11 00 08 00 00 40 00 EF 00 80 00 14 00 27 00 02 00 02 85 8D";
const char *const OTHER_REPLY = "A0 00 1A 0C 00 08 00 00 40 00 EF 00 80 02 1B 21 7F 5B";
const char *const DN_WRITE = "A0 00 13 0E 00 00 40 08 00 00 80 00 EF 00 15 00 27 01 23 62";
const char *const DN_WRITE_REPLY = "A0 00 1A 0D 00 08 00 00 40 00 EF 00 80 00 A1 00 15 2F 4A";
const char *const EXIT_12_62 = "A0 00 12 0B 00 00 40 08 00 00 FE 00 EF 00 62 5B E5";
const char *const EXIT_10_62 = "A0 00 10 07 00 00 40 00 FE 00 62 FE 39";
const char *const MASTER_EXIT_ECHO = "A0 00 10 07 00 08 00 00 FE 00 62 1E 43";
const char *const REINIT_95 = "A0 00 95 0B 00 08 00 00 F0 96 84 9C E7 00 10 59 BC";
const char *const AWSU52_ANNOUNCE = "40 F0 15 02 00 0D AA";
const char *const AH_STATUS_OFF =
    "A0 00 1C 19 00 08 00 00 FE 00 81 34 40 00 00 6A 00 55 55 40 00 00 00 76 6E 55 00 01 00 59 60";
const char *const AH_TA_GARBAGE = "A0 00 1A 0D 00 08 00 00 41 00 EF 00 80 00 2C FF E1 DF 4F";
const char *const AH_A3 = "A0 00 1A 0D 00 08 00 00 41 00 EF 00 80 00 A3 00 2C 7B 4D";
// Wall head bus: head 0x03, board 0x40.
const char *const HEAD_EXIT_ECHO = "A0 00 10 07 00 08 03 00 FE 00 62 03 8F";
const char *const HEAD_STATUS_OFF =
    "A0 00 1C 18 00 08 03 00 FE 00 81 34 40 00 00 67 00 50 00 00 00 00 00 76 6E 00 00 00 2D F5";
const char *const HEAD_TA_GARBAGE = "A0 00 1A 0D 00 08 03 00 40 00 EF 00 80 00 2C FF E1 6C 01";
}  // namespace setting_frames

static bool feed_frame(TestEstia &unit, const DataFrame &f) { return unit.receive_data_frame(&f); }

static bool feed(TestEstia &unit, const char *wire) {
  const auto f = hm_wire_frame(hex_bytes(wire));
  return unit.receive_data_frame(&f);
}

static void setting_mode_checks() {
  using namespace setting_frames;
  // Every captured frame passes the reader and its CRC.
  for (const char *w : {ENTER_10_61,    ENTER_12_61,      ENTER_12_64,    WAITING,       CONFIRM,        CONFIRM_REPLY,
                        DN_READ,        DN_READ_REPLY,    OTHER_REPLY,    DN_WRITE,      DN_WRITE_REPLY, EXIT_12_62,
                        EXIT_10_62,     MASTER_EXIT_ECHO, REINIT_95,      AH_STATUS_OFF, AH_TA_GARBAGE,  AH_A3,
                        HEAD_EXIT_ECHO, HEAD_STATUS_OFF,  HEAD_TA_GARBAGE}) {
    const auto f = hm_wire_frame(hex_bytes(w));
    assert(f.is_hm_wrapped() && f.validate_hm_crc16());
  }
  const auto announce = hm_wire_frame(hex_bytes(AWSU52_ANNOUNCE));
  assert(!announce.is_hm_wrapped() && announce.validate_crc());

  // Air handler bus: two back-to-back sessions.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    binary_sensor::BinarySensor setting;
    std::vector<bool> setting_states;
    setting.add_on_state_callback([&](bool on) { setting_states.push_back(on); });
    unit.set_setting_mode_binary_sensor(&setting);
    sensor::Sensor intake;
    unsigned intake_publishes = 0;
    intake.add_on_state_callback([&](float) { ++intake_publishes; });
    unit.set_intake_air_temperature_sensor(&intake);
    auto poll = [&]() {
      unit.write_queue_ = {};
      unit.enqueue_sensor_query_(0x02);
      unit.last_sensor_query_ms_ = millis() - MONITOR_QUERY_SPACING_MS;
      unit.drain_sensor_query_queue_();
      return unit.write_queue_.size();
    };
    // Normal traffic: the board polls and publishes TA.
    assert(poll() == 1);
    assert(unit.receive_data_frame(&static_cast<const DataFrame &>(hm_monitor_reply(0x00, 0x41, 0x0048))));
    assert(intake_publishes == 1);

    // A query is outstanding when the session starts.
    assert(poll() == 1 && unit.sensor_query_outstanding_);
    assert(feed(unit, ENTER_10_61));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::IN_SESSION);
    assert(setting.state && setting_states.size() == 1);
    for (const char *w : {ENTER_10_61, ENTER_10_61, ENTER_12_61, ENTER_12_64})
      assert(feed(unit, w));
    // The garbage reply to the outstanding query is dropped.
    assert(feed(unit, AH_TA_GARBAGE));
    assert(intake_publishes == 1 && !unit.sensor_query_outstanding_);
    assert(unit.intake_air_backoff_.misses == 0);
    // No queries, no commands while the session runs.
    const auto session = [&]() {
      assert(poll() == 0);
      assert(unit.pending_count_ > 0);  // Kept for later.
      auto call = unit.make_call();
      call.set_target_temperature(25.0f);
      call.perform();
      assert(unit.write_queue_.empty());
    };
    session();
    for (const char *w :
         {WAITING, CONFIRM, CONFIRM_REPLY, DN_READ, DN_READ_REPLY, OTHER_REPLY, DN_WRITE, DN_WRITE_REPLY, EXIT_12_62}) {
      assert(feed(unit, w));
      assert(unit.setting_guard_ == TestEstia::SettingGuard::IN_SESSION);
    }
    session();
    assert(intake_publishes == 1);
    // Exit marker from the AWSU52, the master's echo, re-init, status.
    assert(feed(unit, EXIT_10_62));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::EXITED);
    assert(feed(unit, MASTER_EXIT_ECHO) && feed(unit, REINIT_95));
    assert(unit.receive_data_frame(&announce));
    session();
    assert(feed(unit, AH_STATUS_OFF));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::SETTLING);
    unit.setting_guard_tick_(unit.setting_guard_phase_ms_ + 59999);
    assert(unit.setting_guard_active_());
    session();
    // Session 2, 49 s after the first exit: straight back into session.
    assert(feed(unit, ENTER_10_61));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::IN_SESSION);
    for (const char *w : {ENTER_12_61, DN_WRITE, DN_WRITE_REPLY, EXIT_12_62, EXIT_10_62, MASTER_EXIT_ECHO}) {
      assert(feed(unit, w));
    }
    session();
    assert(feed(unit, AH_STATUS_OFF));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::SETTLING);
    unit.setting_guard_tick_(unit.setting_guard_phase_ms_ + 60000);
    assert(!unit.setting_guard_active_() && !setting.state);
    assert(setting_states.size() == 2);  // On once, cleared once.
    assert(intake_publishes == 1);
    // Polling resumes with the queries kept pending.
    assert(poll() == 1);
  }

  // A3 busy: not published or counted; polling pauses 60 s. Once this bus
  // has shown a session, an A3 with no recent session also starts the
  // guard, which times out after 5 minutes.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    sensor::Sensor intake;
    unit.set_intake_air_temperature_sensor(&intake);
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    assert(feed(unit, AH_A3));
    assert(!intake.has_state() && unit.intake_air_backoff_.misses == 0 && !unit.sensor_query_outstanding_);
    assert(unit.monitor_busy_active_(millis()));
    assert(!unit.monitor_busy_active_(unit.monitor_busy_since_ms_ + 60000));
    // No session seen on this bus yet: polling pauses, commands still go.
    assert(!unit.setting_guard_active_());
    unit.setting_session_seen_ = true;
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    assert(feed(unit, AH_A3));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::IN_SESSION && unit.setting_guard_a3_only_);
    unit.setting_guard_since_ms_ = millis() - (5 * 60 * 1000 - 1000);
    unit.setting_guard_tick_(millis());
    assert(unit.setting_guard_active_());
    unit.setting_guard_since_ms_ = millis() - 5 * 60 * 1000;
    unit.setting_guard_tick_(millis());
    assert(!unit.setting_guard_active_());
    // Within 10 minutes of a cleared session, A3 only pauses polling.
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    assert(feed(unit, AH_A3));
    assert(!unit.setting_guard_active_() && unit.monitor_busy_active_(millis()));
    unit.enqueue_sensor_query_(0x02);
    unit.last_sensor_query_ms_ = millis() - MONITOR_QUERY_SPACING_MS;
    unit.drain_sensor_query_queue_();
    assert(unit.write_queue_.empty());
  }

  // Failsafes: 30 minutes in session, 3 minutes after the exit marker.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    assert(feed(unit, ENTER_12_64));
    unit.setting_guard_tick_(unit.setting_guard_since_ms_ + 30 * 60 * 1000 - 1);
    assert(unit.setting_guard_active_());
    unit.setting_guard_tick_(unit.setting_guard_since_ms_ + 30 * 60 * 1000);
    assert(!unit.setting_guard_active_());
    assert(feed(unit, EXIT_10_62));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::EXITED);
    unit.setting_guard_tick_(unit.setting_guard_phase_ms_ + 3 * 60 * 1000);
    assert(!unit.setting_guard_active_());
  }

  // Head bus: the session shows only as the master's exit echo. The regular
  // 0x55 report is held until the guard clears.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    unit.set_autonomous(false);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    unit.announce_ack_received_ = true;
    unit.read_only_ = false;
    unit.set_setting_mode_guard(true);
    unit.target_temperature = 22.0f;
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.size() == 1);
    unit.write_queue_ = {};
    assert(feed(unit, HEAD_EXIT_ECHO));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::EXITED);
    // The exit marker resumes the report and sends one at once.
    assert(unit.write_queue_.size() == 1 && unit.write_queue_.front().opcode1 == OPCODE_TEMPERATURE);
    unit.write_queue_ = {};
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.size() == 1);
    unit.write_queue_ = {};
    assert(feed(unit, HEAD_STATUS_OFF));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::SETTLING);
    unit.setting_guard_tick_(unit.setting_guard_phase_ms_ + 60000);
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.size() == 1);
  }

  // Off unless configured: the frames change nothing and commands go out.
  for (auto format : {FrameFormat::NORMAL, FrameFormat::HM}) {
    TestEstia unit;
    hm_monitor_setup(unit);
    unit.set_frame_format(format);
    unit.set_master_address(0x00);
    unit.set_restore_power_after_setting_mode(false);
    unit.set_setting_mode_guard(false);
    for (uint8_t opcode2 : {0x61, 0x62}) {
      DataFrame f{};
      f.source = 0x40;
      f.dest = 0xFE;
      f.opcode1 = OPCODE_PING;
      f.data_length = 2;
      f.data[1] = opcode2;
      f.data[2] = f.calculate_crc();
      assert(unit.receive_data_frame(&f));
      assert(!unit.setting_guard_active_() && !unit.setting_session_seen_);
    }
    unit.tcc_state.power = 1;
    unit.tcc_state.mode = MODE_HEAT;
    unit.tcc_state.target_temp = 20;
    auto call = unit.make_call();
    call.set_target_temperature(22);
    unit.control(call);
    assert(!unit.write_queue_.empty());
    unit.write_queue_ = {};
    if (format == FrameFormat::HM) {  // A3 still pauses polling, without starting the guard.
      unit.last_sensor_query_id_ = 0x02;
      unit.sensor_query_outstanding_ = true;
      assert(feed(unit, AH_A3));
      assert(unit.monitor_busy_active_(millis()) && !unit.setting_guard_active_());
    }
  }

  // Other formats: none of this applies.
  for (auto format : {FrameFormat::TU2C, FrameFormat::ESTIA, FrameFormat::A0}) {
    TestEstia unit;
    unit.set_frame_format(format);
    unit.set_setting_mode_guard(true);
    DataFrame f{};
    f.source = 0x40;
    f.dest = 0xFE;
    f.opcode1 = OPCODE_PING;
    f.data_length = 2;
    f.data[0] = 0x00;
    f.data[1] = 0x61;
    unit.observe_setting_session_(&f);
    assert(!unit.setting_guard_active_());
  }
}

// Plausibility: TA range and jump filter, FF E1, last-good age, 0x55
// source order, per-sensor valid_range.
// The README's recommended u-series VRF (UL) settings.
static void u_series(TestEstia &unit) {
  unit.set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
  unit.set_monitor_code_table_vrf(true);
  unit.set_restore_power_after_setting_mode(true);
  unit.set_setting_mode_guard(true);
}

static uint8_t report_payload(float c) { return static_cast<uint8_t>(std::lround((c + 35.0f) * 2.0f)); }

static void plausibility_checks() {
  using namespace setting_frames;
  // FF E1 to TA and TCJ on the head bus. The head bus sees no enter frames, so
  // the guard is not active: the checks alone keep -35 °C out.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::HM);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    unit.set_autonomous(false);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    unit.announce_ack_received_ = true;
    unit.read_only_ = false;
    u_series(unit);
    sensor::Sensor intake, tcj;
    std::vector<float> published;
    intake.add_on_state_callback([&](float v) { published.push_back(v); });
    tcj.add_on_state_callback([&](float v) { published.push_back(v); });
    unit.set_intake_air_temperature_sensor(&intake);
    unit.add_polled_sensor(0x03, 1.0f, 0, &tcj);
    // A good TA first.
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    assert(unit.receive_data_frame(&static_cast<const DataFrame &>(hm_monitor_reply(0x03, 0x40, 0x0048))));
    assert(published.size() == 1);
    near(unit.intake_air_temperature_, (72 - 32) / 1.8f);
    for (uint8_t id : {uint8_t(0x02), uint8_t(0x03), uint8_t(0x02)}) {
      unit.last_sensor_query_id_ = id;
      unit.sensor_query_outstanding_ = true;
      assert(feed(unit, HEAD_TA_GARBAGE));
      assert(!unit.sensor_query_outstanding_);
    }
    assert(published.size() == 1);
    near(unit.intake_air_temperature_, (72 - 32) / 1.8f);
    // The 0x55 report uses the last good TA - 0.5, never the garbage.
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.size() == 1);
    const uint8_t sent = unit.write_queue_.front().data[3];
    assert(sent == report_payload(unit.intake_air_temperature_ - 0.5f) && sent != 0x08);
    unit.write_queue_ = {};
    // After 10 minutes the last good TA is too old: the target is used.
    unit.intake_air_good_ms_ = millis() - TA_LAST_GOOD_MAX_AGE_MS;
    unit.target_temperature = 21.0f;
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.front().data[3] == report_payload(21.0f));
    unit.write_queue_ = {};
    // Nothing plausible: nothing is sent.
    unit.target_temperature = NAN;
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.empty());
    // An external sensor out of range falls back to TA.
    sensor::Sensor room;
    unit.set_ext_temp_source(&room);
    room.publish_state(-35.0f);
    unit.intake_air_good_ms_ = millis();
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.front().data[3] == report_payload(unit.intake_air_temperature_ - 0.5f));
    unit.write_queue_ = {};
    room.publish_state(23.0f);
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.front().data[3] == report_payload(23.0f));
  }

  // Range and jump filter, celsius monitor values for readability.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    unit.set_monitor_temperature_celsius(true);
    sensor::Sensor intake;
    std::vector<float> published;
    intake.add_on_state_callback([&](float v) { published.push_back(v); });
    unit.set_intake_air_temperature_sensor(&intake);
    auto ta = [&](int16_t c) {
      unit.last_sensor_query_id_ = 0x02;
      unit.sensor_query_outstanding_ = true;
      assert(unit.receive_data_frame(
          &static_cast<const DataFrame &>(hm_monitor_reply(0x00, 0x41, static_cast<uint16_t>(c)))));
    };
    // Every reading is published; `kept` is what the temperature report may use.
    auto expect = [&](int16_t c, float kept) {
      const size_t before = published.size();
      ta(c);
      assert(published.size() == before + 1);
      near(published.back(), c);
      if (std::isnan(kept))
        assert(std::isnan(unit.intake_air_temperature_));
      else
        near(unit.intake_air_temperature_, kept);
    };
    expect(46, NAN);  // Above 45.
    expect(-1, NAN);
    expect(22, 22);
    expect(35, 22);  // +13: held.
    expect(23, 23);  // Not confirmed: the outlier is dropped, 23 accepted.
    expect(33, 23);  // +10: held,
    expect(34, 34);  // confirmed within 1 °C: the step is accepted.
    expect(30, 30);
    // A configured range applies.
    unit.set_intake_air_valid_range(10.0f, 31.0f);
    expect(32, 30);
    unit.set_remote_address(0x40);
    unit.write_queue_ = {};
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.size() == 1 && unit.write_queue_.front().data[3] == report_payload(29.5f));
    // FF E1 is not a reading: neither published nor kept.
    const size_t before = published.size();
    ta(static_cast<int16_t>(0xFFE1));
    assert(published.size() == before);
    near(unit.intake_air_temperature_, 30.0f);
  }

  // valid_range on another code, and the sentinel on non-TA temperature codes.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    sensor::Sensor td, tcj, pd;
    unit.add_polled_sensor(0x05, 1.0f, 0, &td);  // TD, a temperature code
    unit.set_last_polled_sensor_valid_range(0.0f, 120.0f);
    unit.add_polled_sensor(0x03, 1.0f, 0, &tcj);  // no range: open
    unit.add_polled_sensor(0x10, 1.0f, 0, &pd);   // pressure, not a temperature code
    auto reply = [&](uint8_t id, uint16_t raw) {
      unit.last_sensor_query_id_ = id;
      unit.sensor_query_outstanding_ = true;
      assert(unit.receive_data_frame(&static_cast<const DataFrame &>(hm_monitor_reply(0x00, 0x41, raw))));
    };
    reply(0x05, 0x0100);  // 256 °F = 124.4 °C: above the range
    assert(!td.has_state());
    reply(0x05, 0x00D4);  // 212 °F = 100 °C
    near(td.state, 100.0f);
    reply(0x05, 0xFFE1);
    near(td.state, 100.0f);
    reply(0x03, 0xFFE1);
    assert(!tcj.has_state());
    reply(0x03, 0xFFE0);  // -32 °F is a value, the sentinel is exactly FF E1
    near(tcj.state, (-32 - 32) / 1.8f);
    reply(0x10, 0xFFE1);  // not a temperature code: published as its value
    assert(pd.has_state());
  }

  // TU2C keeps its unfiltered TA.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::TU2C);
    unit.publish_polled_sensor_state_(0x02, 60.0f);
    near(unit.intake_air_temperature_, 60.0f);
  }
}

// Status with the power bit set or cleared, from a captured HM status (wire
// byte 11 is the mode/power byte; its bit 0 is power).
static DataFrame status_with_power(const char *captured, bool on) {
  auto wire = hex_bytes(captured);
  wire.resize(wire.size() - 2);
  wire[11] = on ? (wire[11] | 0x01) : (wire[11] & ~0x01);
  return hm_wire_frame(hm_wrap(wire));
}

// The board's power commands in the write queue (classic 11 .. 41 0x).
static unsigned power_commands(const TestEstia &unit, bool on) {
  auto q = unit.write_queue_;
  unsigned n = 0;
  for (; !q.empty(); q.pop()) {
    const auto &f = q.front();
    if (f.opcode1 == OPCODE_PARAMETER && f.data_length >= 3 && f.data[1] == 0x41 && (f.data[2] & 1) == on)
      ++n;
  }
  return n;
}

// The master's classic 4-byte ACK of the board's power command, with the
// command tracked as it is once transmitted.
static void ack_power(TestEstia &unit) {
  auto q = unit.write_queue_;
  for (; !q.empty(); q.pop()) {
    if (q.front().opcode1 == OPCODE_PARAMETER)
      unit.last_unconfirmed_command_ = q.front();
  }
  assert(unit.last_unconfirmed_command_.has_value());
  const uint8_t m = unit.master_address_, r = unit.remote_address_;
  const auto ack = hm_wire_frame(
      {m, r, 0x18, 0x04, 0x80, 0xA1, 0x00, 0x41, uint8_t(m ^ r ^ 0x18 ^ 0x04 ^ 0x80 ^ 0xA1 ^ 0x00 ^ 0x41)});
  assert(unit.receive_data_frame(&ack));
  assert(unit.restore_acked_);
}

static void settle(TestEstia &unit) {
  assert(unit.setting_guard_ == TestEstia::SettingGuard::SETTLING);
  unit.setting_mode_tick_(unit.setting_guard_phase_ms_ + unit.setting_mode_settle_ms_);
  assert(!unit.setting_guard_active_());
}

static void power_restore_checks() {
  using namespace setting_frames;
  const auto awsu52_on = hm_wire_frame(hex_bytes("A0 00 11 08 00 00 40 08 00 00 41 03 AE 3A"));
  assert(awsu52_on.validate_hm_crc16());

  // Air handler: two back-to-back sessions; the first session's snapshot is
  // kept and exactly one restore is sent after the last settle.
  auto air_handler = [&](TestEstia &unit, bool cancel_with_awsu52, bool restore = true) {
    hm_monitor_setup(unit);
    unit.set_restore_power_after_setting_mode(restore);
    assert(feed_frame(unit, status_with_power(AH_STATUS_OFF, true)));
    assert(unit.unit_power_known_ && unit.unit_power_on_);
    for (const char *w : {ENTER_10_61, ENTER_12_61, ENTER_12_64, WAITING, CONFIRM, CONFIRM_REPLY, DN_WRITE,
                          DN_WRITE_REPLY, EXIT_12_62, EXIT_10_62, MASTER_EXIT_ECHO, REINIT_95})
      assert(feed(unit, w));
    assert(unit.snapshot_valid_ && unit.snapshot_on_);
    assert(feed(unit, AH_STATUS_OFF));
    assert(!unit.unit_power_on_);
    // Session 2 during settle: the snapshot (on) is kept, not retaken (off).
    for (const char *w : {ENTER_10_61, DN_WRITE, DN_WRITE_REPLY, EXIT_10_62, MASTER_EXIT_ECHO, REINIT_95})
      assert(feed(unit, w));
    assert(unit.snapshot_on_ && unit.snapshot_reason_ == TestEstia::RestoreReason::SNAPSHOT);
    assert(feed(unit, AH_STATUS_OFF));
    if (cancel_with_awsu52)
      assert(unit.receive_data_frame(&awsu52_on));
    assert(power_commands(unit, true) == 0);
    settle(unit);
  };
  {
    TestEstia unit;
    air_handler(unit, false);
    assert(power_commands(unit, true) == 1 && unit.restore_in_flight_);
    assert(power_commands(unit, false) == 0);
    // No monitor query while the restore is in flight.
    unit.enqueue_sensor_query_(0x02);
    unit.last_sensor_query_ms_ = millis() - MONITOR_QUERY_SPACING_MS;
    const size_t queued = unit.write_queue_.size();
    unit.drain_sensor_query_queue_();
    assert(unit.write_queue_.size() == queued);
    ack_power(unit);
    assert(feed_frame(unit, status_with_power(AH_STATUS_OFF, true)));
    assert(!unit.restore_in_flight_ && !unit.restore_pending_ && !unit.snapshot_valid_);
    unit.setting_mode_tick_(unit.restore_sent_ms_ + 60000);
    assert(power_commands(unit, true) == 1);
  }
  {
    // A replayed AWSU52 power-on before the restore cancels it.
    TestEstia unit;
    air_handler(unit, true);
    assert(power_commands(unit, true) == 0 && !unit.restore_pending_ && !unit.snapshot_valid_);
  }
  {
    TestEstia unit;
    air_handler(unit, false, false);
    assert(power_commands(unit, true) == 0);
  }
  {
    // The switch off cancels; on again only affects later sessions.
    TestEstia unit;
    hm_monitor_setup(unit);
    assert(feed_frame(unit, status_with_power(AH_STATUS_OFF, true)));
    assert(feed(unit, ENTER_10_61));
    unit.set_restore_power_switch_state(false);
    assert(!unit.snapshot_on_);
    unit.set_restore_power_switch_state(true);
    assert(feed(unit, EXIT_10_62) && feed(unit, AH_STATUS_OFF));
    settle(unit);
    assert(power_commands(unit, true) == 0);
  }
  {
    // ACKed but the unit stays off: one retry, then give up.
    TestEstia unit;
    air_handler(unit, false);
    ack_power(unit);
    unit.write_queue_ = {};  // transmitted
    unit.setting_mode_tick_(unit.restore_sent_ms_ + 30000);
    assert(power_commands(unit, true) == 1 && unit.restore_attempts_ == 2);
    ack_power(unit);
    unit.write_queue_ = {};
    unit.setting_mode_tick_(unit.restore_sent_ms_ + 30000);
    assert(!unit.restore_in_flight_ && !unit.restore_pending_ && power_commands(unit, true) == 0);
    assert(!unit.setting_guard_active_());
  }
  {
    // No ACK: maybe a new session. The guard comes back and the restore
    // waits for the next exit; a second failure gives up.
    TestEstia unit;
    air_handler(unit, false);
    unit.setting_mode_tick_(unit.restore_sent_ms_ + 30000);
    assert(unit.setting_guard_ == TestEstia::SettingGuard::IN_SESSION && unit.restore_pending_);
    assert(!unit.restore_in_flight_ && power_commands(unit, true) == 1);
    unit.write_queue_ = {};  // transmitted
    assert(feed(unit, EXIT_10_62) && feed(unit, AH_STATUS_OFF));
    settle(unit);
    assert(power_commands(unit, true) == 1 && unit.restore_in_flight_);
    unit.setting_mode_tick_(unit.restore_sent_ms_ + 30000);
    assert(!unit.restore_pending_ && !unit.restore_in_flight_ && !unit.setting_guard_active_());
  }
  {
    // An A3 to the restore: the same as no ACK.
    TestEstia unit;
    air_handler(unit, false);
    assert(feed(unit, AH_A3));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::IN_SESSION && unit.restore_pending_);
    // The 30-minute failsafe cancels it.
    unit.setting_guard_since_ms_ = millis() - 30 * 60 * 1000;
    unit.setting_mode_tick_(millis());
    assert(!unit.setting_guard_active_() && !unit.restore_pending_ && power_commands(unit, true) == 1);
  }

  // Wall-head bus: the session shows only at its exit, so power is inferred.
  auto head = [&](TestEstia &unit) {
    unit.set_frame_format(FrameFormat::HM);
    u_series(unit);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    unit.set_autonomous(false);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    unit.announce_ack_received_ = true;
    unit.read_only_ = false;
    unit.set_setting_mode_guard(true);
    unit.target_temperature = 22.0f;
    assert(feed_frame(unit, status_with_power(HEAD_STATUS_OFF, true)));
  };
  const auto head_reinit = hm_wire_frame(hm_wrap(hex_bytes("A0 00 95 0B 00 08 03 00 F0 96 84 9C E7 00 10")));
  auto head_session = [&](TestEstia &unit) {
    // TA/TCJ answer FF E1 while the unit is stopped.
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    assert(feed(unit, HEAD_TA_GARBAGE));
    assert(feed(unit, HEAD_EXIT_ECHO));
    assert(unit.setting_guard_ == TestEstia::SettingGuard::EXITED);
    // Polling stops from the exit marker to settle.
    unit.enqueue_sensor_query_(0x02);
    unit.last_sensor_query_ms_ = millis() - MONITOR_QUERY_SPACING_MS;
    unit.drain_sensor_query_queue_();
    while (!unit.write_queue_.empty()) {  // the exit marker's temperature report, no monitor query
      assert(unit.write_queue_.front().opcode1 == OPCODE_TEMPERATURE);
      unit.write_queue_.pop();
    }
    assert(unit.receive_data_frame(&head_reinit));
    assert(feed(unit, HEAD_STATUS_OFF));
    settle(unit);
  };
  {
    TestEstia unit;
    head(unit);
    assert(feed(unit, HEAD_STATUS_OFF));  // stopped, nothing commanded
    head_session(unit);
    assert(power_commands(unit, true) == 1);
    assert(unit.snapshot_reason_ == TestEstia::RestoreReason::INFERRED);
  }
  {
    // Off by the board's own HA command: not restored.
    TestEstia unit;
    head(unit);
    unit.tcc_state.power = 1;
    auto call = unit.make_call();
    call.set_mode(climate::CLIMATE_MODE_OFF);
    call.perform();
    assert(power_commands(unit, false) == 1);
    unit.write_queue_ = {};
    assert(feed(unit, HEAD_STATUS_OFF));
    head_session(unit);
    assert(power_commands(unit, true) == 0);
  }
  {
    // An off followed by another remote's 0x41 power-off: not restored.
    TestEstia unit;
    head(unit);
    assert(feed(unit, HEAD_STATUS_OFF));
    const auto remote_off = hm_wire_frame(hm_wrap(hex_bytes("A0 00 11 08 00 00 42 08 03 00 41 02")));
    assert(unit.receive_data_frame(&remote_off));
    head_session(unit);
    assert(power_commands(unit, true) == 0);
  }
  {
    // An off longer ago than uncommanded_off_window: not restored.
    TestEstia unit;
    head(unit);
    assert(feed(unit, HEAD_STATUS_OFF));
    unit.unit_off_ms_ = millis() - 20 * 60 * 1000 - 1000;
    head_session(unit);
    assert(power_commands(unit, true) == 0);
  }
  {
    TestEstia unit;
    head(unit);
    unit.set_restore_power_after_setting_mode(false);
    assert(feed(unit, HEAD_STATUS_OFF));
    head_session(unit);
    assert(power_commands(unit, true) == 0);
  }

  // Wall head with the air handler's setting_mode as a hint.
  struct Hinted {
    TestEstia unit;
    binary_sensor::BinarySensor hint, provider;
  };
  auto hinted = [&](Hinted &h) {
    head(h.unit);
    h.unit.set_setting_mode_hint(&h.hint);
    h.unit.set_setting_mode_hint_status(&h.provider);
    h.provider.publish_state(true);
    h.hint.publish_state(false);
    h.unit.setting_mode_tick_(millis());
    assert(h.unit.hint_usable_);
  };
  auto local_exit = [&](TestEstia &unit) {
    assert(feed(unit, HEAD_EXIT_ECHO));
    assert(unit.receive_data_frame(&head_reinit));
    assert(feed(unit, HEAD_STATUS_OFF));
    settle(unit);
  };
  // Post-session status on a header remote's bus: the hint starts and ends the
  // session, the master answers the board's own 0x55 report with a 0x58.
  {
    auto head_ext_status = [&]() {
      auto wire = hex_bytes(HEAD_STATUS_OFF);
      wire.resize(wire.size() - 2);
      wire[2] = 0x58;  // extended status
      wire[8] = 0x40;  // to the board
      const auto f = hm_wire_frame(hm_wrap(wire));
      assert(f.is_hm_wrapped() && f.validate_hm_crc16() && f.opcode1 == OPCODE_EXTENDED_STATUS);
      return f;
    };
    Hinted h;
    hinted(h);
    h.unit.target_temperature = 22.0f;
    h.unit.enqueue_sensor_query_(0x02);
    h.hint.publish_state(true);
    assert(h.unit.setting_guard_ == TestEstia::SettingGuard::IN_SESSION);
    h.unit.send_regular_remote_temperature_();
    assert(h.unit.write_queue_.empty());  // held in the session
    h.hint.publish_state(false);
    assert(h.unit.setting_guard_ == TestEstia::SettingGuard::EXITED);
    assert(h.unit.write_queue_.size() == 1 && h.unit.write_queue_.front().opcode1 == OPCODE_TEMPERATURE);
    h.unit.write_queue_ = {};
    // The master's reply starts the settle timer at once.
    const uint32_t reply_at = millis();
    assert(feed_frame(h.unit, head_ext_status()));
    assert(h.unit.setting_guard_ == TestEstia::SettingGuard::SETTLING);
    assert(h.unit.setting_guard_phase_ms_ - reply_at < 1000);
    assert(!h.unit.exit_report_retry_);
    // Not cleared before the settle time, cleared after, polling resumes.
    h.unit.last_sensor_query_ms_ = millis() - MONITOR_QUERY_SPACING_MS;
    h.unit.drain_sensor_query_queue_();
    assert(h.unit.write_queue_.empty());
    h.unit.setting_guard_tick_(h.unit.setting_guard_phase_ms_ + 59999);
    assert(h.unit.setting_guard_active_());
    h.unit.setting_guard_tick_(h.unit.setting_guard_phase_ms_ + 60000);
    assert(!h.unit.setting_guard_active_());
    h.unit.drain_sensor_query_queue_();
    assert(h.unit.write_queue_.size() == 1 && h.unit.write_queue_.front().opcode1 == OPCODE_SENSOR_QUERY);
  }
  {
    // No status after the first report: one more at 20 s, then the failsafe still applies.
    Hinted h;
    hinted(h);
    h.unit.target_temperature = 22.0f;
    h.hint.publish_state(true);
    h.hint.publish_state(false);
    assert(h.unit.write_queue_.size() == 1);
    h.unit.write_queue_ = {};
    h.unit.setting_guard_tick_(h.unit.setting_guard_phase_ms_ + 19999);
    assert(h.unit.write_queue_.empty());
    h.unit.setting_guard_tick_(h.unit.setting_guard_phase_ms_ + 20000);
    assert(h.unit.write_queue_.size() == 1 && h.unit.write_queue_.front().opcode1 == OPCODE_TEMPERATURE);
    h.unit.write_queue_ = {};
    h.unit.setting_guard_tick_(h.unit.setting_guard_phase_ms_ + 40000);
    assert(h.unit.write_queue_.empty());  // only one retry
    h.unit.setting_guard_tick_(h.unit.setting_guard_phase_ms_ + 180000);
    assert(!h.unit.setting_guard_active_());  // failsafe
  }
  {
    // A board that sends no regular report (the air handler's 0x41) sends nothing at the exit marker.
    TestEstia unit;
    hm_monitor_setup(unit);
    assert(feed(unit, ENTER_10_61));
    assert(feed(unit, EXIT_10_62));
    assert(unit.write_queue_.empty());
    // always_report_temperature makes it a reporting board.
    TestEstia always;
    hm_monitor_setup(always);
    always.set_always_report_temperature(true);
    always.target_temperature = 22.0f;
    assert(feed(always, ENTER_10_61));
    assert(feed(always, EXIT_10_62));
    assert(always.write_queue_.size() == 1 && always.write_queue_.front().opcode1 == OPCODE_TEMPERATURE);
  }

  {
    // The guard starts at the hint, the snapshot comes from it, and the
    // restore follows the local exit.
    Hinted h;
    hinted(h);
    h.hint.publish_state(true);
    assert(h.unit.setting_guard_ == TestEstia::SettingGuard::IN_SESSION);
    assert(h.unit.snapshot_on_ && h.unit.snapshot_reason_ == TestEstia::RestoreReason::HINT);
    h.unit.enqueue_sensor_query_(0x02);
    h.unit.enqueue_sensor_query_(0x03);
    h.unit.last_sensor_query_ms_ = millis() - MONITOR_QUERY_SPACING_MS;
    h.unit.drain_sensor_query_queue_();
    assert(h.unit.write_queue_.empty());
    assert(feed(h.unit, HEAD_STATUS_OFF));
    h.hint.publish_state(false);
    assert(h.unit.setting_guard_ == TestEstia::SettingGuard::EXITED);
    local_exit(h.unit);
    assert(power_commands(h.unit, true) == 1);
  }
  {
    // Hint off and status alone never turn the unit on.
    Hinted h;
    hinted(h);
    h.hint.publish_state(true);
    assert(feed(h.unit, HEAD_STATUS_OFF));
    h.hint.publish_state(false);
    assert(feed(h.unit, HEAD_STATUS_OFF));
    settle(h.unit);
    assert(power_commands(h.unit, true) == 0);
  }
  {
    // An IR-style off before the hint is not restored: the hint replaces
    // inference.
    Hinted h;
    hinted(h);
    assert(feed(h.unit, HEAD_STATUS_OFF));
    h.unit.unit_off_ms_ = millis() - 20000;
    h.hint.publish_state(true);
    assert(!h.unit.snapshot_on_);
    h.hint.publish_state(false);
    local_exit(h.unit);
    assert(power_commands(h.unit, true) == 0);
  }
  {
    // The unit stopped just before the hint arrived: still "on before".
    Hinted h;
    hinted(h);
    assert(feed(h.unit, HEAD_STATUS_OFF));
    h.hint.publish_state(true);
    assert(h.unit.snapshot_on_);
  }
  {
    // A repeat of the same value keeps the hint fresh; silence for 60 s
    // makes it stale.
    Hinted h;
    hinted(h);
    h.unit.hint_update_ms_ = millis() - 59000;
    h.hint.publish_state(false);
    h.unit.setting_mode_tick_(millis());
    assert(h.unit.hint_usable_ && millis() - h.unit.hint_update_ms_ < 1000);
    h.unit.hint_update_ms_ = millis() - 60000;
    h.unit.setting_mode_tick_(millis());
    assert(!h.unit.hint_usable_);
    // Stale (the provider fell silent, so no "on" arrived): the local exit
    // marker falls back to inference, as without a hint.
    assert(feed(h.unit, HEAD_STATUS_OFF));
    head_session(h.unit);
    assert(power_commands(h.unit, true) == 1);
    assert(h.unit.snapshot_reason_ == TestEstia::RestoreReason::INFERRED);
  }
  {
    // A usable hint that never showed a session: no inference.
    Hinted h;
    hinted(h);
    assert(feed(h.unit, HEAD_STATUS_OFF));
    head_session(h.unit);
    assert(power_commands(h.unit, true) == 0);
  }
  {
    // Provider offline: unusable.
    Hinted h;
    hinted(h);
    h.provider.publish_state(false);
    h.unit.setting_mode_tick_(millis());
    assert(!h.unit.hint_usable_);
    h.hint.publish_state(true);
    assert(!h.unit.setting_guard_active_());
  }
}

// ---------------------------------------------------------------------------
// monitor_scan: one query per code, log lines, pause of regular polling, aborts.
// ---------------------------------------------------------------------------
namespace scan_test {

static DataFrame hm_status_reply(uint8_t src, uint8_t dst, std::vector<uint8_t> tail) {
  std::vector<uint8_t> wire{0xA0, 0x00, 0x1A, uint8_t(0x0A + tail.size()), 0x00, 0x08, src, 0x00, dst, 0x00,
                            0xEF, 0x00, 0x80, 0x00};
  wire.insert(wire.end(), tail.begin(), tail.end());
  const auto f = hm_wire_frame(hm_wrap(wire));
  assert(f.is_hm_wrapped() && f.validate_hm_crc16());
  return f;
}
static DataFrame hm_value(uint8_t src, uint8_t dst, uint16_t v) {
  return hm_status_reply(src, dst, {0x2C, uint8_t(v >> 8), uint8_t(v)});
}
static DataFrame hm_a2(uint8_t src, uint8_t dst) { return hm_status_reply(src, dst, {0xA2, 0x00, 0x2C}); }
static DataFrame hm_a3(uint8_t src, uint8_t dst) { return hm_status_reply(src, dst, {0xA3, 0x00, 0x2C}); }

// Classic framing: SRC DST 1A LEN 80 EF 80 00 <status...> XOR
static DataFrame classic_reply(uint8_t src, uint8_t dst, std::vector<uint8_t> status_and_value) {
  std::vector<uint8_t> bytes{src, dst, 0x1A, uint8_t(4 + status_and_value.size()), 0x80, 0xEF, 0x80, 0x00};
  bytes.insert(bytes.end(), status_and_value.begin(), status_and_value.end());
  uint8_t x = 0;
  for (auto b : bytes) x ^= b;
  bytes.push_back(x);
  const auto f = hm_wire_frame(bytes);
  assert(!f.is_hm_wrapped() && f.validate_crc());
  return f;
}

struct Sim {
  TestEstia &unit;
  std::string log;
  struct Query {
    uint32_t t;
    uint8_t code;
  };
  std::vector<Query> queries;
  struct Due {
    uint32_t t;
    DataFrame f;
  };
  std::vector<Due> due;
  std::function<void(Sim &, uint8_t code, unsigned attempt, uint32_t t)> behaviour;
  unsigned attempts[256] = {};
  uint32_t now{1000};

  explicit Sim(TestEstia &u) : unit(u) { g_scan_log_capture = &log; g_scan_clock_ms = now; }
  ~Sim() { g_scan_log_capture = nullptr; }
  void reply_at(uint32_t t, const DataFrame &f) { due.push_back({t, f}); }

  // Advance one millisecond: deliver replies, run the scan, put its query on the bus.
  void step() {
    ++now;
    g_scan_clock_ms = now;
    for (size_t i = 0; i < due.size();) {
      if (due[i].t <= now) {
        const DataFrame f = due[i].f;
        due.erase(due.begin() + i);
        assert(unit.receive_data_frame(&f));
      } else {
        ++i;
      }
    }
    unit.monitor_scan_tick_(now, true);
    drain();
  }
  // Everything the board puts on the wire must be the standard monitor query.
  void drain() {
    while (!unit.write_queue_.empty()) {
      const DataFrame f = unit.write_queue_.front();
      unit.write_queue_.pop();
      assert(f.opcode1 == OPCODE_SENSOR_QUERY && f.data_length == 8);
      assert(f.source == unit.remote_address_ && f.dest == unit.master_address_);
      assert(f.data[0] == unit.command_mode_read_ && f.data[1] == 0x80 && f.data[2] == 0xEF && f.data[3] == 0x00 &&
             f.data[4] == 0x2C && f.data[5] == unit.command_mode_read_ && f.data[6] == 0x00);
      queries.push_back({now, f.data[7]});
      if (behaviour) behaviour(*this, f.data[7], ++attempts[f.data[7]], now);
    }
    assert(unit.raw_write_queue_.empty());
  }
  void run(uint32_t max_ms) {
    for (uint32_t i = 0; i < max_ms && unit.scan_.active; ++i) step();
  }
  bool has(const char *line) const { return log.find(std::string(line) + "\n") != std::string::npos; }
  bool has_prefix(const char *p) const { return log.find(p) != std::string::npos; }
};

static void setup_air_handler(TestEstia &unit) {
  hm_monitor_setup(unit);
  unit.setting_session_seen_ = true;  // an A3 could start the guard on this bus
  unit.set_monitor_scan_range(0x00, 0x09);
}

}  // namespace scan_test

static void monitor_scan_checks() {
  using namespace scan_test;
  using namespace setting_frames;

  // 1. A scan over every kind of answer.
  {
    TestEstia unit;
    setup_air_handler(unit);
    text_sensor::TextSensor progress;
    std::vector<std::string> progress_states;
    progress.add_on_state_callback([&](const std::string &s) { progress_states.push_back(s); });
    unit.set_monitor_scan_progress(&progress);
    sensor::Sensor intake, polled;
    unit.set_intake_air_temperature_sensor(&intake);
    unit.add_polled_sensor(0x08, 1.0f, 0, &polled);
    unit.intake_air_backoff_.misses = 2;  // one more A2 would start the 30-minute back-off
    assert(unit.enqueue_sensor_query_(0x02) && unit.pending_count_ == 1);

    Sim sim(unit);
    sim.behaviour = [](Sim &s, uint8_t code, unsigned attempt, uint32_t t) {
      const uint8_t m = 0x00, b = 0x41;
      switch (code) {
        case 0x00:  // an outdoor DN read's reply first: not this code's answer
          s.reply_at(t + 60, hm_status_reply(m, b, {0x14, 0x00, 0x19, 0x01, 0x03, 0x00, 0x00}));
          s.reply_at(t + 118, hm_value(m, b, 0x002B));
          break;
        case 0x01: case 0x02: case 0x03: s.reply_at(t + 121, hm_a2(m, b)); break;
        case 0x04: s.reply_at(t + 130, attempt == 1 ? hm_a3(m, b) : hm_value(m, b, 0x0048)); break;
        case 0x05: s.reply_at(t + 130, hm_a3(m, b)); break;
        case 0x06: break;  // never answers
        case 0x07: s.reply_at(t + 5600, hm_value(m, b, 0x7777)); break;  // late: after the 5 s timeout
        case 0x08: s.reply_at(t + 125, hm_value(m, b, 0x0123)); break;
        case 0x09: s.reply_at(t + 125, hm_status_reply(m, b, {0x5A, 0x00, 0x01})); break;
      }
    };
    unit.start_monitor_scan();
    assert(unit.scan_.active);
    assert(unit.pending_count_ == 0);  // regular polling dropped
    assert(sim.has("SCAN start first=0x00 last=0x09 reply_timeout=5000ms spacing=1000ms"));

    // Regular polling is paused for the whole scan.
    assert(!unit.enqueue_sensor_query_(0x02) && !unit.enqueue_sensor_query_(0x08));
    // Commands and external-sensor reports go out during a scan; raw frames are held.
    {
      auto call = unit.make_call();
      call.set_target_temperature(24.0f);
      call.perform();
      unit.send_remote_temp(21.0f);
      assert(!unit.send_raw_frame_from_text("A0 00 15 0C"));
      assert(unit.write_queue_.size() == 2 && unit.raw_write_queue_.empty());
      unit.write_queue_ = {};
    }
    unit.drain_sensor_query_queue_();
    assert(unit.write_queue_.empty());

    sim.run(120000);
    assert(!unit.scan_.active && unit.scan_.end == 1);

    // One query per code, one extra each for the two A3 codes; in order.
    const uint8_t order[] = {0, 1, 2, 3, 4, 4, 5, 5, 6, 7, 8, 9};
    assert(sim.queries.size() == sizeof(order));
    for (size_t i = 0; i < sizeof(order); ++i) assert(sim.queries[i].code == order[i]);
    // Spacing: never under 1 s; 10 s after an A3; 6 s after a timeout (5 s + 1 s).
    for (size_t i = 1; i < sim.queries.size(); ++i) {
      const uint32_t gap = sim.queries[i].t - sim.queries[i - 1].t;
      assert(gap >= MONITOR_QUERY_SPACING_MS);
      if (sim.queries[i].code == sim.queries[i - 1].code) assert(gap == 130 + 10000);  // A3 retry
    }
    assert(sim.queries[1].t - sim.queries[0].t == 118 + 1000);
    assert(sim.queries[9].t - sim.queries[8].t == 5000 + 1000);   // 06 -> 07
    assert(sim.queries[10].t - sim.queries[9].t == 5000 + 1000);  // 07 -> 08: the late reply came in between
    // The first query waits one spacing after the press.
    assert(sim.queries[0].t == 2000);

    // Exactly one line per code, in the documented format.
    assert(sim.has("SCAN code=0x00 result=ok raw=0x002B ms=118"));
    assert(sim.has("SCAN code=0x01 result=a2 ms=121"));
    assert(sim.has("SCAN code=0x02 result=a2 ms=121"));
    assert(sim.has("SCAN code=0x03 result=a2 ms=121"));
    assert(sim.has("SCAN code=0x04 result=ok raw=0x0048 ms=130 retried=1"));
    assert(sim.has("SCAN code=0x05 result=a3 ms=130 retried=1"));
    assert(sim.has("SCAN code=0x06 result=timeout ms=5000"));
    assert(sim.has("SCAN code=0x07 result=timeout ms=5000"));
    assert(sim.has("SCAN code=0x08 result=ok raw=0x0123 ms=125"));  // not the late 0x7777
    assert(sim.has("SCAN code=0x09 result=other ms=125 frame=EF:80:00:5A:00:01"));
    assert(!sim.has_prefix("raw=0x7777"));
    size_t code_lines = 0;
    for (size_t pos = 0; (pos = sim.log.find("SCAN code=", pos)) != std::string::npos; ++pos) ++code_lines;
    assert(code_lines == 10);
    assert(sim.has_prefix("SCAN done answered=3 a2=3 a3=1 timeout=2 other=1 elapsed="));
    assert(unit.scan_.answered == 3 && unit.scan_.a2 == 3 && unit.scan_.a3 == 1 && unit.scan_.timeouts == 2 &&
           unit.scan_.other == 1);

    // The regular monitor saw nothing: no values, no back-off count, no A3 pause or guard.
    assert(!intake.has_state() && !polled.has_state());
    assert(unit.intake_air_backoff_.misses == 2);
    assert(!unit.monitor_busy_ && !unit.setting_guard_active_());
    assert(!unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == 0xFF);

    // Progress text.
    assert(!progress_states.empty());
    assert(progress_states.front() == "0x00/0x09");
    assert(std::find(progress_states.begin(), progress_states.end(), "0x05/0x09") != progress_states.end());
    for (int i = 0; i < 5; ++i) unit.monitor_scan_tick_(g_scan_clock_ms, true);
    assert(progress_states.back() == "done: 3 answered");

    // Regular polling resumes: a TA query is sent and its reply published.
    assert(unit.enqueue_sensor_query_(0x02));
    unit.last_sensor_query_ms_ = millis() - MONITOR_QUERY_SPACING_MS;
    unit.drain_sensor_query_queue_();
    assert(unit.write_queue_.size() == 1 && unit.write_queue_.front().data[7] == 0x02);
    unit.write_queue_ = {};
    assert(unit.receive_data_frame(&static_cast<const DataFrame &>(hm_value(0x00, 0x41, 0x0048))));
    assert(intake.has_state());
  }

  // 2. A session frame mid-scan aborts it, with no automatic resume.
  {
    TestEstia unit;
    setup_air_handler(unit);
    text_sensor::TextSensor progress;
    unit.set_monitor_scan_progress(&progress);
    Sim sim(unit);
    sim.behaviour = [](Sim &s, uint8_t, unsigned, uint32_t t) { s.reply_at(t + 100, hm_value(0x00, 0x41, 0x0001)); };
    unit.start_monitor_scan();
    for (int i = 0; i < 6000; ++i) sim.step();  // codes 0 and 1 done, 2 in flight or waiting
    assert(unit.scan_.active && sim.queries.size() >= 2);
    const size_t before = sim.queries.size();
    assert(feed(unit, ENTER_10_61));  // the AWSU52 opens its field menu
    assert(!unit.scan_.active && unit.scan_.end == 2);
    assert(unit.setting_guard_active_());
    assert(sim.has_prefix("SCAN aborted reason=\"setting mode\" code=0x"));
    for (int i = 0; i < 3; ++i) sim.step();
    assert(progress.state == "aborted: setting mode");
    // The session ends and the guard clears; the scan stays stopped.
    for (const char *w : {EXIT_10_62, MASTER_EXIT_ECHO, REINIT_95, AH_STATUS_OFF}) assert(feed(unit, w));
    unit.setting_guard_tick_(unit.setting_guard_phase_ms_ + 60000);
    assert(!unit.setting_guard_active_());
    for (int i = 0; i < 20000; ++i) sim.step();
    assert(sim.queries.size() == before && !unit.scan_.active);
    assert(!sim.has_prefix("SCAN done"));
  }

  // 3. Refusals.
  {
    // Guard active.
    TestEstia unit;
    setup_air_handler(unit);
    text_sensor::TextSensor progress;
    unit.set_monitor_scan_progress(&progress);
    Sim sim(unit);
    assert(feed(unit, ENTER_10_61));
    unit.start_monitor_scan();
    assert(!unit.scan_.active && sim.has("SCAN refused: setting mode is active"));
    sim.step();
    assert(progress.state == "refused: setting mode is active");
    for (int i = 0; i < 5000; ++i) sim.step();
    assert(sim.queries.empty());
  }
  {
    // read_only.
    TestEstia unit;
    setup_air_handler(unit);
    Sim sim(unit);
    unit.read_only_ = true;
    unit.start_monitor_scan();
    assert(!unit.scan_.active && sim.has("SCAN refused: read-only mode is on"));
    for (int i = 0; i < 5000; ++i) sim.step();
    assert(sim.queries.empty());
    // read_only turned on mid-scan aborts it.
    unit.read_only_ = false;
    unit.start_monitor_scan();
    assert(unit.scan_.active);
    unit.read_only_ = true;
    sim.step();
    assert(!unit.scan_.active && sim.has_prefix("SCAN aborted reason=\"read-only mode\""));
  }
  {
    // Already scanning: the second press changes nothing.
    TestEstia unit;
    setup_air_handler(unit);
    text_sensor::TextSensor progress;
    unit.set_monitor_scan_progress(&progress);
    Sim sim(unit);
    sim.behaviour = [](Sim &s, uint8_t, unsigned, uint32_t t) { s.reply_at(t + 100, hm_value(0x00, 0x41, 0x0002)); };
    unit.start_monitor_scan();
    for (int i = 0; i < 2600; ++i) sim.step();
    const auto started = unit.scan_.started_ms;
    const auto code = unit.scan_.code;
    const auto answered = unit.scan_.answered;
    const std::string shown = progress.state;
    unit.start_monitor_scan();
    assert(unit.scan_.active && unit.scan_.started_ms == started && unit.scan_.code == code &&
           unit.scan_.answered == answered && unit.scan_.end == 0);
    assert(sim.has("SCAN refused: a scan is already running"));
    sim.step();
    assert(progress.state == shown || progress.state.rfind("0x", 0) == 0);  // never "refused"
    // Stop button.
    unit.stop_monitor_scan();
    assert(!unit.scan_.active && sim.has_prefix("SCAN aborted reason=\"stopped\""));
    sim.step();
    assert(progress.state == "aborted: stopped");
    const size_t queries = sim.queries.size();
    for (int i = 0; i < 5000; ++i) sim.step();
    assert(sim.queries.size() == queries);
    unit.stop_monitor_scan();  // nothing running: harmless
  }
  {
    // Not Normal/HM, and not yet registered.
    for (FrameFormat format : {FrameFormat::A0, FrameFormat::TU2C, FrameFormat::ESTIA}) {
      TestEstia unit;
      setup_air_handler(unit);
      unit.set_frame_format(format);
      Sim sim(unit);
      unit.start_monitor_scan();
      assert(!unit.scan_.active && sim.has("SCAN refused: needs a Normal or HM bus"));
    }
    TestEstia unit;
    setup_air_handler(unit);
    unit.announce_ack_received_ = false;
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    Sim sim(unit);
    unit.start_monitor_scan();
    assert(!unit.scan_.active && sim.has("SCAN refused: the board is not registered yet"));
    // A command still waiting to go out (or to be acknowledged) delays the start.
    TestEstia busy;
    setup_air_handler(busy);
    Sim sim2(busy);
    auto call = busy.make_call();
    call.set_target_temperature(24.0f);
    call.perform();
    assert(!busy.write_queue_.empty());
    busy.start_monitor_scan();
    assert(!busy.scan_.active && sim2.has("SCAN refused: a command is still being sent"));
    busy.write_queue_ = {};
    busy.start_monitor_scan();
    assert(busy.scan_.active);
    busy.stop_monitor_scan();
  }

  // 4. Wall head bus (master 0x03, board 0x40): classic replies, A3 after a retry, a busy-then-ok code.
  {
    TestEstia unit;
    unit.set_frame_format(FrameFormat::NORMAL);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    unit.set_autonomous(false);
    unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
    unit.announce_ack_received_ = true;
    unit.read_only_ = false;
    unit.set_monitor_scan_range(0x05, 0x09);
    Sim sim(unit);
    sim.behaviour = [](Sim &s, uint8_t code, unsigned attempt, uint32_t t) {
      const uint8_t m = 0x03, b = 0x40;
      switch (code) {
        case 0x05: s.reply_at(t + 100, classic_reply(m, b, {0x2C, 0x02, 0x00})); break;      // 07 works on a wall head
        case 0x06: s.reply_at(t + 100, classic_reply(m, b, {0xA2})); break;                 // 5-byte A2
        case 0x07: s.reply_at(t + 100, classic_reply(m, b, {0xA2, 0x00, 0x2C})); break;     // 7-byte A2
        case 0x08: s.reply_at(t + 100, attempt == 1 ? classic_reply(m, b, {0xA3, 0x00, 0x2C})
                                                      : classic_reply(m, b, {0x2C, 0x00, 0x22})); break;
        case 0x09: s.reply_at(t + 100, classic_reply(0x03, 0x41, {0x2C, 0x00, 0x01})); break;  // for someone else
      }
    };
    unit.start_monitor_scan();
    assert(unit.scan_.active);
    sim.run(120000);
    assert(sim.has("SCAN code=0x05 result=ok raw=0x0200 ms=100"));
    assert(sim.has("SCAN code=0x06 result=a2 ms=100"));
    assert(sim.has("SCAN code=0x07 result=a2 ms=100"));
    assert(sim.has("SCAN code=0x08 result=ok raw=0x0022 ms=100 retried=1"));
    assert(sim.has("SCAN code=0x09 result=timeout ms=5000"));  // another remote's reply is not ours
    assert(sim.has_prefix("SCAN done answered=2 a2=2 a3=0 timeout=1 other=0 elapsed="));
  }

  // 5. Timing options and a short first/last range.
  {
    TestEstia unit;
    setup_air_handler(unit);
    unit.set_monitor_scan_range(0x70, 0x71);
    unit.set_monitor_scan_timing(1500, 3000);
    Sim sim(unit);
    unit.start_monitor_scan();
    sim.run(60000);
    assert(sim.queries.size() == 2 && sim.queries[0].code == 0x70 && sim.queries[1].code == 0x71);
    assert(sim.queries[1].t - sim.queries[0].t == 1500 + 3000);
    assert(sim.has("SCAN code=0x70 result=timeout ms=1500"));
    assert(sim.has_prefix("SCAN done answered=0 a2=0 a3=0 timeout=2 other=0"));
    // Code 0xFF clears the outdoor unit's check code: skipped, never queried, even when asked for.
    TestEstia full;
    setup_air_handler(full);
    full.set_monitor_scan_range(0xFE, 0xFF);
    Sim sim2(full);
    sim2.behaviour = [](Sim &s, uint8_t, unsigned, uint32_t t) { s.reply_at(t + 90, hm_value(0x00, 0x41, 0x0001)); };
    full.start_monitor_scan();
    sim2.run(60000);
    assert(sim2.queries.size() == 1 && sim2.queries[0].code == 0xFE && !full.scan_.active);
    assert(sim2.has("SCAN code=0xFF result=skipped"));
    assert(sim2.has_prefix("SCAN done answered=1"));
    // Only FF asked for: nothing is sent and the scan ends.
    TestEstia only;
    setup_air_handler(only);
    only.set_monitor_scan_range(0xFF, 0xFF);
    Sim sim3(only);
    only.start_monitor_scan();
    sim3.run(60000);
    assert(sim3.queries.empty() && !only.scan_.active && sim3.has("SCAN code=0xFF result=skipped"));
    // The default range stops before FF.
    TestEstia dflt;
    assert(dflt.scan_.last == 0xFE);
  }

  // 6. A reply to someone else's query during the scan, and a reply with the scan not running, are not ours.
  {
    TestEstia unit;
    setup_air_handler(unit);
    Sim sim(unit);
    unit.start_monitor_scan();
    // Nothing outstanding yet: a reply addressed to the board is dropped, not credited to code 0x00.
    assert(unit.receive_data_frame(&static_cast<const DataFrame &>(hm_value(0x00, 0x41, 0x1234))));
    assert(unit.scan_.answered == 0);
    unit.stop_monitor_scan();
  }

  // 7. Disabled: with no scan running nothing changes for the regular path (also covered by the HM monitor checks).
  {
    TestEstia unit;
    setup_air_handler(unit);
    assert(!unit.scan_.active);
    sensor::Sensor intake;
    unit.set_intake_air_temperature_sensor(&intake);
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    assert(unit.receive_data_frame(&static_cast<const DataFrame &>(hm_value(0x00, 0x41, 0x0048))));
    assert(intake.has_state());
  }

  // Optional: write the captured log for the parser test.
  if (const char *out = std::getenv("SCAN_LOG_OUT")) {
    TestEstia unit;
    setup_air_handler(unit);
    unit.set_monitor_scan_range(0x00, 0x0D);
    Sim sim(unit);
    sim.behaviour = [](Sim &s, uint8_t code, unsigned attempt, uint32_t t) {
      const uint8_t m = 0x00, b = 0x41;
      switch (code) {
        case 0x02: s.reply_at(t + 118, hm_value(m, b, 0x0048)); break;   // TA 72 F
        case 0x03: s.reply_at(t + 118, hm_value(m, b, 0x004A)); break;
        case 0x06: s.reply_at(t + 120, hm_a2(m, b)); break;
        case 0x07: s.reply_at(t + 125, hm_a3(m, b)); break;
        case 0x08: s.reply_at(t + 125, hm_value(m, b, 0x0003)); break;
        case 0x0A: s.reply_at(t + 125, hm_value(m, b, 0x0004)); break;
        case 0x0B: s.reply_at(t + 125, hm_value(m, b, 0x0029)); break;
        case 0x0C: s.reply_at(t + 125, hm_status_reply(m, b, {0x5A, 0x00, 0x01})); break;
        case 0x0D: s.reply_at(t + 125, hm_value(m, b, 0x0028)); break;
        default: if (code < 0x0A) s.reply_at(t + 125, hm_a2(m, b));
      }
      (void) attempt;
    };
    unit.start_monitor_scan();
    sim.run(300000);
    assert(!unit.scan_.active);
    // Dress it like a real log: ESPHome prefix, ANSI colour, a logger's date prefix, other noise.
    std::string dressed = "[12:00:00][D][tcc_link.climate:1234]: unrelated line\n";
    unsigned n = 0;
    size_t pos = 0;
    while (pos < sim.log.size()) {
      const size_t eol = sim.log.find('\n', pos);
      const std::string line = sim.log.substr(pos, eol - pos);
      pos = eol + 1;
      char buf[64];
      if (n % 3 == 0)
        std::snprintf(buf, sizeof(buf), "[12:%02u:%02u][I][tcc_link.scan:99]: ", n / 60 % 60, n % 60);
      else if (n % 3 == 1)
        std::snprintf(buf, sizeof(buf), "2026-12-20T12:%02u:%02uZ \x1b[0;32m[12:00:00][I][tcc_link.scan:99]: ", n / 60 % 60, n % 60);
      else
        std::snprintf(buf, sizeof(buf), "Dec 20 12:%02u:%02u loghost esphome: [I][tcc_link.scan:99]: ", n / 60 % 60, n % 60);
      dressed += buf + line + (n % 3 == 1 ? "\x1b[0m\n" : "\n");
      ++n;
    }
    FILE *fh = std::fopen(out, "w");
    assert(fh != nullptr);
    std::fwrite(dressed.data(), 1, dressed.size(), fh);
    std::fclose(fh);
  }
}

namespace esphome::toshiba_ab {
uint8_t temp_celcius_to_payload(float t);
}

// Per-mode setpoint limits (cool_min_temperature etc.) and their enforcement.
static void setpoint_limit_checks() {
  const float F64 = (64.0f - 32.0f) / 1.8f, F78 = (78.0f - 32.0f) / 1.8f;  // 17.78 and 25.56 °C
  auto setup = [&](TestEstia &u, uint8_t power, uint8_t mode, float target, float cmin = NAN, float cmax = NAN,
                   float hmin = NAN, float hmax = NAN) {
    hm_monitor_setup(u);
    u.tcc_state = TccState{};
    u.tcc_state.power = power;
    u.tcc_state.mode = mode;
    u.tcc_state.fan = 0;
    u.tcc_state.vent = 0;
    u.tcc_state.target_temp = target;
    u.set_setpoint_limits(cmin, cmax, hmin, hmax);
  };
  // The 4C commands queued, as (mode byte, temperature byte).
  auto temps = [](TestEstia &u) {
    std::vector<uint8_t> out;
    auto q = u.write_queue_;
    for (; !q.empty(); q.pop())
      if (q.front().opcode1 == OPCODE_PARAMETER && q.front().data[1] == 0x4C)
        out.push_back(q.front().data[4]);
    return out;
  };
  auto raw = [](float t) { return temp_celcius_to_payload(t); };
  {
    // Cool at 10 °C is sent as the cool minimum; HA's slider snaps back.
    TestEstia u;
    setup(u, 1, MODE_COOL, 22.0f, F64);
    u.make_call().set_target_temperature(10.0f).perform();
    assert(temps(u) == std::vector<uint8_t>{raw(F64)});
    assert(std::fabs(u.target_temperature - F64) < 0.01f);
  }
  {
    // Heat to cool with a 16.5 °C setpoint: cool at the minimum.
    TestEstia u;
    setup(u, 1, MODE_HEAT, 16.5f, F64);
    u.make_call().set_mode(climate::CLIMATE_MODE_COOL).perform();
    assert(temps(u) == std::vector<uint8_t>{raw(F64)});
    // The mode command is still sent.
    assert(u.write_queue_.size() == 2);
  }
  {
    // Heat at 16.5 °C with no heat limits is untouched, and so is a request.
    TestEstia u;
    setup(u, 1, MODE_HEAT, 22.0f, F64);
    u.make_call().set_target_temperature(16.5f).perform();
    assert(temps(u) == std::vector<uint8_t>{raw(16.5f)});
  }
  {
    // heat_max_temperature clamps; the cool maximum doesn't apply to heat.
    TestEstia u;
    setup(u, 1, MODE_HEAT, 22.0f, NAN, 24.0f, NAN, F78);
    u.make_call().set_target_temperature(30.0f).perform();
    assert(temps(u) == std::vector<uint8_t>{raw(F78)});
    // Dry uses the cool limits.
    TestEstia d;
    setup(d, 1, MODE_DRY, 22.0f, NAN, 24.0f, NAN, F78);
    d.make_call().set_target_temperature(30.0f).perform();
    assert(temps(d) == std::vector<uint8_t>{raw(24.0f)});
  }
  {
    // Auto uses the wider range: lower minimum, higher maximum.
    TestEstia u;
    setup(u, 1, MODE_AUTO, 22.0f, 18.0f, 24.0f, 10.0f, 30.0f);
    u.make_call().set_target_temperature(5.0f).perform();
    assert(temps(u) == std::vector<uint8_t>{raw(10.0f)});
    u.write_queue_ = {};
    u.make_call().set_target_temperature(35.0f).perform();
    assert(temps(u) == std::vector<uint8_t>{raw(30.0f)});
    u.write_queue_ = {};
    u.make_call().set_target_temperature(20.0f).perform();
    assert(temps(u) == std::vector<uint8_t>{raw(20.0f)});
    // A side one range leaves open stays open.
    TestEstia o;
    setup(o, 1, MODE_AUTO, 22.0f, 18.0f, NAN, NAN, 30.0f);
    o.make_call().set_target_temperature(5.0f).perform();
    assert(temps(o) == std::vector<uint8_t>{raw(5.0f)});
  }
  {
    // Fan only and off have no setpoint, so no limit.
    TestEstia u;
    setup(u, 1, MODE_COOL, 22.0f, F64, F78);
    u.make_call().set_mode(climate::CLIMATE_MODE_FAN_ONLY).set_target_temperature(10.0f).perform();
    assert(temps(u) == std::vector<uint8_t>{raw(10.0f)});
    TestEstia off;
    setup(off, 0, MODE_COOL, 22.0f, F64, F78);
    off.make_call().set_target_temperature(10.0f).perform();
    assert(temps(off) == std::vector<uint8_t>{raw(10.0f)});
  }
  {
    // Nothing configured, or a limit that doesn't bind: byte-identical commands.
    TestEstia none, wide;
    setup(none, 1, MODE_COOL, 22.0f);
    setup(wide, 1, MODE_COOL, 22.0f, 5.0f, 35.0f, 5.0f, 35.0f);
    for (float t : {10.0f, 16.5f, 24.0f}) {
      none.make_call().set_target_temperature(t).perform();
      wide.make_call().set_target_temperature(t).perform();
      assert(none.write_queue_.size() == wide.write_queue_.size());
      while (!none.write_queue_.empty()) {
        const DataFrame a = none.write_queue_.front(), b = wide.write_queue_.front();
        assert(a.size() == b.size() && std::memcmp(a.raw, b.raw, a.size()) == 0);
        none.write_queue_.pop();
        wide.write_queue_.pop();
      }
    }
  }
  // Enforcement on status. The unit reports 10 °C in cool (limit 17.8).
  {
    TestEstia u;
    setup(u, 1, MODE_COOL, 10.0f, F64);
    // Off by default: a status outside the limits is left alone.
    u.limits_tick_(1000);
    u.limits_tick_(100000);
    assert(u.write_queue_.empty());
    u.set_enforce_setpoint_limits_on_status(true);
    const uint32_t t = 200000;
    u.limits_tick_(t);              // seen
    u.limits_tick_(t + 9999);
    assert(u.write_queue_.empty());  // not stable for 10 s yet
    u.limits_tick_(t + 10000);
    assert(temps(u) == std::vector<uint8_t>{raw(F64)});
    u.write_queue_ = {};
    // The unit still reports 10 °C: no second correction inside 60 s.
    u.limits_tick_(t + 20000);
    u.limits_tick_(t + 69999);
    assert(u.write_queue_.empty());
    u.limits_tick_(t + 70000);
    assert(temps(u).size() == 1);
    u.write_queue_ = {};
    // A changing status restarts the 10 s wait.
    u.tcc_state.target_temp = 11.0f;
    u.limits_tick_(t + 200000);
    u.limits_tick_(t + 209999);
    assert(u.write_queue_.empty());
    u.limits_tick_(t + 210000);
    assert(temps(u).size() == 1);
    u.write_queue_ = {};
    // A setpoint inside the limits is never touched.
    u.tcc_state.target_temp = 20.0f;
    u.limits_tick_(t + 400000);
    u.limits_tick_(t + 500000);
    assert(u.write_queue_.empty());
  }
  {
    // Never while the guard or read-only is active; a scan doesn't hold it.
    TestEstia u;
    setup(u, 1, MODE_COOL, 10.0f, F64);
    u.set_enforce_setpoint_limits_on_status(true);
    u.limits_tick_(1000);
    u.read_only_ = true;
    u.limits_tick_(20000);
    assert(u.write_queue_.empty());
    u.read_only_ = false;
    u.setting_guard_enter_("test");
    u.limits_tick_(30000);
    assert(u.write_queue_.empty());
    u.setting_guard_clear_(40000, false);
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
    u.scan_.active = true;
#endif
    u.limits_tick_(60000);
    assert(temps(u).size() == 1);
  }
  {
    // A status from another remote is published as-is when not enforcing.
    TestEstia u;
    setup(u, 1, MODE_COOL, 10.0f, F64);
    u.sync_from_received_state();
    assert(std::fabs(u.target_temperature - 10.0f) < 0.01f && u.write_queue_.empty());
  }
}

static std::string hm_wrap_text(const std::string &without_crc) {
  const auto wire = hm_wrap(hex_bytes(without_crc.c_str()));
  std::string text;
  char byte[4];
  for (size_t i = 0; i < wire.size(); i++) {
    snprintf(byte, sizeof(byte), i ? " %02X" : "%02X", wire[i]);
    text += byte;
  }
  return text;
}

// Monitor code 0xFF clears the outdoor unit's check code on an HM bus: never queried.
static void monitor_code_ff_checks() {
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    assert(!unit.enqueue_sensor_query_(0xFF));
    assert(unit.pending_count_ == 0);
    sensor::Sensor polled;
    unit.add_polled_sensor(0xFF, 1.0f, 0, &polled);
    assert(!unit.enqueue_sensor_query_(0xFF) && unit.pending_count_ == 0);
    assert(unit.enqueue_sensor_query_(0xFE) && unit.pending_count_ == 1);
  }
  {
    // Other formats keep their behaviour.
    TestEstia unit;
    unit.set_frame_format(FrameFormat::NORMAL);
    assert(unit.enqueue_sensor_query_(0xFF) && unit.pending_count_ == 1);
  }
}

// Log names for the RBC-AWSU52's frames and the lowered head-bus noise.
static void awsu52_decode_checks() {
  auto decode = [](const std::string &without_crc, char *detail, size_t size) {
    const auto f = hm_wire_frame(hex_bytes(hm_wrap_text(without_crc).c_str()));
    assert(f.validate_hm_crc16());
    return describe_remote_command(&f, detail, size);
  };
  char d[64];
  // Full state. The two bytes after the pair are leftovers, never part of the meaning.
  const char *leftovers[] = {"00 00", "18 44", "26 BF", "D6 08", "55 55", "33 33", "E9 00"};
  for (const char *x : leftovers) {
    assert(decode(std::string("A0 00 11 10 00 00 40 08 00 00 4C 09 12 7F 00 55 55 ") + x + " 55", d, sizeof(d)) ==
           RemoteCommandKind::FULL_STATE);
    assert(std::string(d) == "mode heat, setpoint 28.5 °C (changed), fan auto");
  }
  // Captured wire frames, CRC included.
  {
    const struct { const char *wire; RemoteCommandKind kind; const char *detail; } captured[] = {
        {"A0 00 11 10 00 00 40 08 00 00 4C 11 13 6A 00 55 55 00 00 55 C0 A4", RemoteCommandKind::FULL_STATE,
         "mode heat, setpoint 18.0 °C, fan high (changed)"},
        {"A0 00 11 10 00 00 40 08 00 00 4C 11 15 6A 00 55 55 55 55 55 CA 04", RemoteCommandKind::FULL_STATE,
         "mode heat, setpoint 18.0 °C, fan low (changed)"},
        {"A0 00 11 10 00 00 40 08 00 00 4C 13 14 6A 00 33 33 33 33 55 7A 05", RemoteCommandKind::FULL_STATE,
         "mode fan, setpoint 18.0 °C, fan medium (changed)"},
        {"A0 00 11 10 00 00 40 08 00 00 4C 09 12 6A 00 33 33 33 33 55 7C 10", RemoteCommandKind::FULL_STATE,
         "mode heat, setpoint 18.0 °C (changed), fan auto"},
        {"A0 00 11 08 00 00 40 08 00 00 42 03 84 52", RemoteCommandKind::MODE, "fan"},
        {"A0 00 11 08 00 00 40 08 00 00 42 01 A7 40", RemoteCommandKind::MODE, "heat"},
    };
    for (const auto &c : captured) {
      const auto f = hm_wire_frame(hex_bytes(c.wire));
      assert(f.validate_hm_crc16());
      assert(describe_remote_command(&f, d, sizeof(d)) == c.kind);
      assert(std::string(d) == c.detail);
    }
  }
  // Unknown mode and fan values are shown raw; the longest line still fits.
  assert(decode("A0 00 11 10 00 00 40 08 00 00 4C 1E 60 7F 00 33 33 00 00 00", d, sizeof(d)) ==
         RemoteCommandKind::FULL_STATE);
  assert(std::string(d) == "mode 0x06, setpoint 28.5 °C (changed), fan 0x60 (changed)");
  assert(decode("A0 00 11 10 00 00 40 08 00 00 4C 1D 14 7F 00 55 55 00 00 55", d, sizeof(d)) ==
         RemoteCommandKind::FULL_STATE);
  assert(std::string(d) == "mode auto, setpoint 28.5 °C (changed), fan medium (changed)");
  // Any other pair is not the full state.
  assert(decode("A0 00 11 10 00 00 40 08 00 00 4C 11 13 6A 00 55 33 00 00 55", d, sizeof(d)) ==
         RemoteCommandKind::OTHER);
  // Functions.
  struct Case { const char *data; const char *expected; };
  const Case functions[] = {
      {"04 20 00 00 00", "night operation on"}, {"04 00 00 00 00", "night operation off"},
      {"01 01 00 00 00", "energy saving on"},   {"01 00 00 00 00", "energy saving off"},
      {"10 80 00 00 00", "soft cooling on"},    {"10 00 00 00 00", "soft cooling off"},
      {"02 01 00 00 00", "function 0x02 value 0x01"}, {"04 07 00 00 00", "night operation value 0x07"},
  };
  for (const auto &c : functions) {
    assert(decode(std::string("A0 00 11 0C 00 00 40 08 00 00 54 ") + c.data, d, sizeof(d)) ==
           RemoteCommandKind::FUNCTION);
    assert(std::string(d) == c.expected);
  }
  // Energy-saving percentage.
  assert(decode("A0 00 11 09 00 00 40 08 00 00 07 C2 50", d, sizeof(d)) == RemoteCommandKind::ENERGY_SAVING_PERCENT);
  assert(std::string(d) == "80 %");
  assert(decode("A0 00 11 09 00 00 40 08 00 00 07 C2 4B", d, sizeof(d)) == RemoteCommandKind::ENERGY_SAVING_PERCENT);
  assert(std::string(d) == "75 %");
  // Full AWSU52 wire frames, CRC included: power, power consumption reset, filter hours read.
  {
    const auto wire = [](const char *text) {
      const auto f = hm_wire_frame(hex_bytes(text));
      assert(f.validate_hm_crc16());
      return f;
    };
    const auto on = wire("A0 00 11 08 00 00 40 08 00 00 41 03 AE 3A");
    const auto off = wire("A0 00 11 08 00 00 40 08 00 00 41 02 BF B3");
    const auto reset = wire("A0 00 11 0A 00 00 40 08 00 00 24 03 61 00 27 BA");
    const auto hours = wire("A0 00 15 0B 00 00 40 08 00 00 E8 00 01 00 9E E8 27");
    assert(describe_remote_command(&on, d, sizeof(d)) == RemoteCommandKind::POWER_ON);
    assert(describe_remote_command(&off, d, sizeof(d)) == RemoteCommandKind::POWER_OFF);
    assert(describe_remote_command(&reset, d, sizeof(d)) == RemoteCommandKind::POWER_RESET);
    assert(std::string(d) == "24 03 61 00");
    assert(is_filter_hours_read(&hours, 0x08));
    assert(!is_filter_hours_read(&on, 0x08) && !is_filter_hours_read(&reset, 0x08));
    assert(describe_remote_command(&hours, d, sizeof(d)) == RemoteCommandKind::OTHER);
  }
  // The classic layouts (mode byte, then opcode2) still match.
  {
    const auto classic = [](uint8_t opcode1, const std::vector<uint8_t> &data) {
      DataFrame f{};
      f.source = 0x40; f.dest = 0x00; f.opcode1 = opcode1; f.data_length = data.size();
      std::copy(data.begin(), data.end(), f.data);
      return f;
    };
    const auto on = classic(OPCODE_PARAMETER, {0x08, 0x41, 0x03});
    const auto off = classic(OPCODE_PARAMETER, {0x08, 0x41, 0x02});
    const auto hours = classic(OPCODE_ERROR_HISTORY, {0x08, 0xE8, 0x00, 0x01, 0x00, 0x9E});
    assert(describe_remote_command(&on, d, sizeof(d)) == RemoteCommandKind::POWER_ON);
    assert(describe_remote_command(&off, d, sizeof(d)) == RemoteCommandKind::POWER_OFF);
    assert(is_filter_hours_read(&hours, 0x08));
  }
  assert(decode("A0 00 11 0A 00 00 40 08 00 00 24 03 61 01", d, sizeof(d)) == RemoteCommandKind::OTHER);
  assert(std::string(d).empty());
  // A short buffer never overruns.
  char tiny[4];
  assert(decode("A0 00 11 0C 00 00 40 08 00 00 54 04 20 00 00 00", tiny, sizeof(tiny)) == RemoteCommandKind::FUNCTION);
  assert(strlen(tiny) < sizeof(tiny));

  // The head bus master's 49 frame is not a status: nothing changes, whatever <x> is.
  for (const char *x : {"43", "00"}) {
    TestEstia unit;
    hm_monitor_setup(unit);
    unit.set_master_address(0x03);
    unit.set_remote_address(0x40);
    const float target = unit.tcc_state.target_temp;
    const auto f = hm_wire_frame(hex_bytes(
        hm_wrap_text(std::string("A0 00 1C 0D 00 08 03 00 FE 00 49 08 03 ") + x + " E9 00 00").c_str()));
    assert(f.is_hm_wrapped() && f.data[1] == 0x49 && f.data[4] == std::strtoul(x, nullptr, 16));
    assert(unit.receive_data_frame(&f));
    assert((std::isnan(target) ? std::isnan(unit.tcc_state.target_temp) : unit.tcc_state.target_temp == target) &&
           unit.setting_guard_ == TestEstia::SettingGuard::IDLE);
  }
  // A classic keepalive on an HM bus (00 FE 10 02 80 8A) is still a keepalive.
  {
    TestEstia unit;
    hm_monitor_setup(unit);
    unit.set_master_address(0x03);
    const auto f = hm_wire_frame({0x03, 0xFE, 0x10, 0x02, 0x80, 0x8A, uint8_t(0x03 ^ 0xFE ^ 0x10 ^ 0x02 ^ 0x80 ^ 0x8A)});
    assert(!f.is_hm_wrapped());
    assert(unit.receive_data_frame(&f));
  }
}

// Function switches (opcode2 0x54), read-backs and the energy-saving percentage.
static void function_checks() {
  using setting_frames::AH_STATUS_OFF;
  using setting_frames::HEAD_STATUS_OFF;
  const char *const prefix = "A0 00 11 0C 00 00 40 08 00 00 54";
  // RBC-AWSU52 captures with their CRC: a CRC test vector each.
  struct Capture {
    const char *data;  // after the prefix
    const char *crc;
    uint8_t function;
    bool on;
  };
  const Capture captures[] = {
      {"04 20 00 00 00", "70 9C", 0x04, true}, {"04 00 00 00 00", "FF CF", 0x04, false},
      {"01 01 00 00 00", "C5 20", 0x01, true}, {"01 00 00 00 00", "D9 9B", 0x01, false},
      {"10 80 00 00 00", "4B F1", 0x10, true}, {"10 00 00 00 00", "66 9F", 0x10, false},
  };
  auto wire_of = [&](const Capture &c) {
    return hex_bytes((std::string(prefix) + " " + c.data + " " + c.crc).c_str());
  };
  for (const auto &c : captures) {
    auto wire = wire_of(c);
    const auto without_crc = std::vector<uint8_t>(wire.begin(), wire.end() - 2);
    assert(hm_wrap(without_crc) == wire);  // the CRC-16/MCRF4XX of the capture
    const auto f = hm_wire_frame(wire);
    assert(f.is_hm_wrapped() && f.validate_hm_crc16());
  }
  // The master's ACK of the AWSU52's command.
  assert(hm_wire_frame(hex_bytes("A0 00 18 09 00 08 00 00 40 00 A1 00 54 66 C3")).validate_hm_crc16());

  struct Fn {
    TestEstia unit;
    ToshibaAbFunctionSwitch night{&unit, 0}, saving{&unit, 1}, soft{&unit, 2};
    sensor::Sensor percent;
  };
  auto setup = [&](Fn &f, uint32_t resend_ms = 0) {
    hm_monitor_setup(f.unit);
    f.unit.set_function_switch(0, &f.night);
    f.unit.set_function_switch(1, &f.saving);
    f.unit.set_function_switch(2, &f.soft);
    f.unit.set_night_operation_resend_interval(resend_ms);
    f.percent.configure_entity_("Energy Saving Percent", 0x5eed, 0);
    f.unit.set_energy_saving_percent_sensor(&f.percent);
    f.unit.functions_setup_();  // the preference slot; restores a stored percentage
  };
  auto sent = [](TestEstia &unit) {
    assert(unit.write_queue_.size() == 1);
    const DataFrame f = unit.write_queue_.front();
    unit.write_queue_ = {};
    return f;
  };
  // The board's own function frame: the power command's builder with
  // opcode2 0x54 and the data <function> <value> 00 00 00.
  auto expect_frame = [](const DataFrame &f, uint8_t function, uint8_t value) {
    assert(f.source == 0x41 && f.dest == 0x00 && f.opcode1 == OPCODE_PARAMETER);
    assert(f.data_length == 7 && f.data[0] == COMMAND_MODE_READ && f.data[1] == 0x54);
    assert(f.data[2] == function && f.data[3] == value && f.data[4] == 0 && f.data[5] == 0 && f.data[6] == 0);
    assert(f.crc() == f.calculate_crc());
  };
  {
    // Each switch sends its frame, tracks the ACK and publishes optimistically.
    Fn f;
    setup(f);
    f.night.control(true);
    const auto night_on = sent(f.unit);
    expect_frame(night_on, 0x04, 0x20);
    if (getenv("TOSHIBA_AB_TEST_VERBOSE")) {
      for (size_t i = 0; i < night_on.size(); i++) printf("%02X ", night_on.raw[i]);
      printf("<- board night operation on\n");
    }
    assert(f.night.state);
    f.night.control(false);
    expect_frame(sent(f.unit), 0x04, 0x00);
    f.saving.control(true);
    expect_frame(sent(f.unit), 0x01, 0x01);
    f.saving.control(false);
    const auto saving_off = sent(f.unit);
    expect_frame(saving_off, 0x01, 0x00);
    f.unit.function_command_acked_(saving_off);
    f.soft.control(true);
    expect_frame(sent(f.unit), 0x10, 0x80);
    assert(f.soft.state && !f.night.state && !f.saving.state);
    f.soft.control(false);
    const auto soft_off = sent(f.unit);
    expect_frame(soft_off, 0x10, 0x00);
    assert(f.unit.should_track_command_ack_(soft_off));
    // The master's ACK (classic form from the HM reader) releases the command.
    f.unit.last_unconfirmed_command_ = soft_off;
    f.unit.last_unconfirmed_command_attempts_ = 1;
    const auto ack = hm_wire_frame(hm_wrap(hex_bytes("A0 00 18 09 00 08 00 00 41 00 A1 00 54")));
    assert(f.unit.receive_data_frame(&ack));
    assert(!f.unit.last_unconfirmed_command_.has_value());
    // No ACK after the last attempt: the switch goes back to what it showed.
    f.saving.control(true);
    const auto lost = sent(f.unit);
    assert(f.saving.state);
    f.unit.function_command_failed_(lost);
    assert(!f.saving.state);
  }
  {
    // A failed command with no previous state leaves the switch alone.
    Fn f;
    setup(f);
    f.unit.read_only_ = true;
    f.night.control(true);
    assert(f.unit.write_queue_.empty() && !f.unit.function_known_[0]);
  }
  {
    // The setting-mode guard holds function commands like HA's.
    Fn f;
    setup(f);
    f.saving.publish_state(true);
    f.unit.function_on_[1] = f.unit.function_known_[1] = true;
    f.unit.setting_guard_enter_("test");
    assert(f.unit.setting_guard_active_());
    f.saving.control(false);
    f.night.control(true);
    assert(f.unit.write_queue_.empty());
    assert(f.saving.state && !f.unit.function_known_[0]);
  }
  {
    // Frames from any remote update the switches, ACKed or not.
    Fn f;
    setup(f);
    for (const auto &c : captures) assert(feed(f.unit, (std::string(prefix) + " " + c.data + " " + c.crc).c_str()));
    assert(f.unit.function_known_[0] && !f.night.state && !f.saving.state && !f.soft.state);
    assert(feed(f.unit, (std::string(prefix) + " 04 20 00 00 00 70 9C").c_str()));
    assert(f.night.state && !f.saving.state && !f.soft.state);
    assert(feed(f.unit, (std::string(prefix) + " 01 01 00 00 00 C5 20").c_str()));
    assert(feed(f.unit, (std::string(prefix) + " 10 80 00 00 00 4B F1").c_str()));
    assert(f.night.state && f.saving.state && f.soft.state);
    // Unknown functions and an absent switch are ignored.
    assert(feed(f.unit, hm_wrap_text(std::string(prefix) + " 02 01 00 00 00").c_str()));
    Fn bare;
    hm_monitor_setup(bare.unit);
    assert(feed(bare.unit, (std::string(prefix) + " 04 20 00 00 00 70 9C").c_str()));
  }
  {
    // Status read-back wins on the air handler layout; the head layout has none.
    Fn f;
    setup(f);
    auto status_with = [&](const char *wire_hex, const char *from, const char *to) {
      std::string text = wire_hex;
      const auto pos = text.find(from);
      assert(pos != std::string::npos);
      text.replace(pos, strlen(from), to);
      auto wire = hex_bytes(text.c_str());
      wire.resize(wire.size() - 2);
      return hm_wire_frame(hm_wrap(wire));
    };
    // Tracked on from the bus, read back off.
    assert(feed(f.unit, (std::string(prefix) + " 01 01 00 00 00 C5 20").c_str()));
    assert(f.saving.state);
    f.unit.function_changed_ms_[1] = f.unit.function_changed_ms_[0] = millis() - 3000;
    auto off = status_with(AH_STATUS_OFF, "55 55 40", "55 55 40");
    assert(f.unit.receive_data_frame(&off));
    assert(!f.saving.state);
    auto on = status_with(AH_STATUS_OFF, "55 55 40", "55 55 41");
    assert(f.unit.receive_data_frame(&on));
    assert(f.saving.state);
    // Soft cooling: the byte before 76 6E.
    auto soft_on = status_with(AH_STATUS_OFF, "55 55 40 00 00 00 76 6E", "55 55 40 00 00 40 76 6E");
    assert(f.unit.receive_data_frame(&soft_on));
    assert(f.soft.state && !f.saving.state);
    assert(f.unit.receive_data_frame(&off));
    assert(!f.soft.state);
    // 0x58 carries the energy-saving byte too; soft cooling is read from 0x1C only.
    const char *ext = "A0 00 58 21 00 08 00 00 FE 00 81 35 44 00 00 6A 72 E9 00 55 55 41 00 00 00 76 6E 55 00 00 00 00 00 01 00 00 00 53 B1";
    auto ext_on = hm_wire_frame(hm_wrap([&] { auto w = hex_bytes(ext); w.resize(w.size() - 2); return w; }()));
    assert(f.unit.receive_data_frame(&ext_on));
    assert(f.saving.state);
    auto ext_soft = status_with(ext, "55 55 41 00 00 00 76 6E", "55 55 40 00 00 40 76 6E");
    assert(f.unit.receive_data_frame(&ext_soft));
    assert(!f.saving.state && !f.soft.state);
    // Cool and fan mode carry 33 33 instead; a mixed pair is not the block.
    auto cool = status_with(AH_STATUS_OFF, "55 55 40 00 00 00 76 6E", "33 33 41 00 00 40 76 6E");
    assert(f.unit.receive_data_frame(&cool));
    assert(f.saving.state && f.soft.state && f.night.state);
    auto mixed = status_with(AH_STATUS_OFF, "55 55 40", "55 33 00");
    assert(f.unit.receive_data_frame(&mixed));
    assert(f.saving.state && f.soft.state && f.night.state);
    // Night operation: 0x40 of the same byte as energy saving, in 0x1C and 0x58.
    auto night_off = status_with(AH_STATUS_OFF, "55 55 40", "55 55 00");
    assert(f.unit.receive_data_frame(&night_off));
    assert(!f.night.state && !f.saving.state && !f.soft.state);
    assert(f.unit.receive_data_frame(&ext_on));
    assert(f.night.state && f.saving.state);
    // The head bus layout has no such block: nothing is read back.
    f.unit.function_on_[1] = f.unit.function_known_[1] = true;
    f.saving.publish_state(true);
    assert(feed(f.unit, HEAD_STATUS_OFF));
    assert(f.saving.state);
  }
  {
    // A status sent before the unit took the command doesn't undo it.
    Fn f;
    setup(f);
    auto feed_status = [&](const char *flags) {
      std::string text = setting_frames::AH_STATUS_OFF;
      text.replace(text.find("55 55 40"), 8, std::string("55 55 ") + flags);
      auto wire = hex_bytes(text.c_str());
      wire.resize(wire.size() - 2);
      const auto status = hm_wire_frame(hm_wrap(wire));
      assert(f.unit.receive_data_frame(&status));
    };
    f.night.control(true);
    feed_status("00");  // queued
    assert(f.night.state && !f.unit.function_stale_(f.unit.write_queue_.front()));
    f.unit.function_command_acked_(sent(f.unit));
    feed_status("00");  // just ACKed
    assert(f.night.state && f.unit.function_confirmed_on_[0]);
    f.unit.function_changed_ms_[0] -= 3000;
    feed_status("40");
    assert(f.night.state);
    // The unit drops it by itself: shown, and resend_interval still goes on.
    f.unit.set_night_operation_resend_interval(300000);
    feed_status("00");
    assert(!f.night.state);
    f.unit.functions_tick_(f.unit.night_on_ms_ + 300000);
    const auto resend = sent(f.unit);
    expect_frame(resend, 0x04, 0x20);
    assert(!f.unit.function_stale_(resend));
    // A command that was neither ACKed nor given up holds it for a minute at most.
    assert(f.unit.function_pending_[0]);
    f.unit.function_changed_ms_[0] = millis() - 60000;
    feed_status("40");
    assert(f.night.state);
  }
  {
    // A re-send that is never ACKed: the unit took the first "on", so the
    // switch stays on and the next re-send goes out.
    Fn f;
    setup(f, 300000);
    f.night.control(true);
    f.unit.function_command_acked_(sent(f.unit));
    for (int i = 0; i < 2; ++i) {
      f.unit.functions_tick_(f.unit.night_on_ms_ + 300000);
      const auto lost = sent(f.unit);
      expect_frame(lost, 0x04, 0x20);
      f.unit.function_command_failed_(lost);
      assert(f.night.state && f.unit.function_on_[0]);
    }
    // A failed press still goes back.
    f.night.control(false);
    f.unit.function_command_failed_(sent(f.unit));
    assert(f.night.state);
  }
  {
    // resend_interval: only while on, from the last "on" on the bus or sent.
    Fn f;
    setup(f, 300000);
    f.night.control(true);
    sent(f.unit);
    const uint32_t t = f.unit.night_on_ms_;
    f.unit.functions_tick_(t + 299999);
    assert(f.unit.write_queue_.empty());
    f.unit.functions_tick_(t + 300000);
    expect_frame(sent(f.unit), 0x04, 0x20);
    // An AWSU52's own re-send counts as the last "on".
    f.unit.night_on_ms_ = millis() - 299000;
    assert(feed(f.unit, (std::string(prefix) + " 04 20 00 00 00 70 9C").c_str()));
    f.unit.functions_tick_(millis() + 2000);
    assert(f.unit.write_queue_.empty());
    // Off: nothing to re-send, however long it has been.
    f.night.control(false);
    sent(f.unit);
    f.unit.functions_tick_(millis() + 3600000);
    assert(f.unit.write_queue_.empty());
    // Not configured: never.
    Fn none;
    setup(none, 0);
    none.night.control(true);
    sent(none.unit);
    none.unit.functions_tick_(millis() + 3600000);
    assert(none.unit.write_queue_.empty());
  }
  {
    // Replay of 2026-12-20: night operation on from HA with resend_interval
    // 5min, each re-send ACKed (22:04 ... 22:49); at 22:51:17 the AWSU52 (0x40)
    // sends night operation off and the master ACKs it. No further `54 04 20`
    // may go out until HA turns the switch on again.
    RecordingUart uart;
    Fn f;
    setup(f, 300000);
    f.unit.set_uart_parent(&uart);
    auto drive = [&]() {  // one TX slot on a quiet bus after a master keep-alive
      f.unit.last_read_millis_ = millis() - 1000;
      f.unit.last_sent_frame_millis_ = millis() - 1000;
      f.unit.last_master_keepalive_ms_ = millis() - 6000;
      f.unit.loop();
    };
    auto board_ack = [&]() {  // the master's ACK of the board's 0x54 command
      const auto ack = hm_wire_frame(hm_wrap(hex_bytes("A0 00 18 09 00 08 00 00 41 00 A1 00 54")));
      assert(f.unit.receive_data_frame(&ack));
      assert(!f.unit.last_unconfirmed_command_.has_value());
    };
    auto expect_night_on_sent = [&]() {
      assert(uart.transmitted > 0 && f.unit.write_queue_.empty());
      const auto &w = uart.writes.back();  // A0 00 ... 54 04 20 ...
      const std::vector<uint8_t> tail{0x54, 0x04, 0x20};
      assert(std::search(w.begin(), w.end(), tail.begin(), tail.end()) != w.end());
      uart.transmitted = 0;
      uart.writes.clear();
    };
    f.night.control(true);
    drive();
    expect_night_on_sent();
    board_ack();
    for (int i = 0; i < 3; i++) {  // 22:04, 22:09, 22:14
      f.unit.functions_tick_(f.unit.night_on_ms_ + 300000);
      drive();
      expect_night_on_sent();
      board_ack();
      assert(f.night.state);
    }
    const std::string off_frame = std::string(prefix) + " 04 00 00 00 00 FF CF";
    assert(feed(f.unit, off_frame.c_str()));
    assert(feed(f.unit, "A0 00 18 09 00 08 00 00 40 00 A1 00 54 66 C3"));  // the master's ACK
    assert(f.unit.function_known_[0] && !f.unit.function_on_[0] && !f.night.state);
    // 22:54:15 and every 5 minutes after: nothing goes out.
    const uint32_t from = millis();
    for (uint32_t step = 1; step <= 12; step++) {
      f.unit.functions_tick_(from + step * 300000);
      drive();
      assert(f.unit.write_queue_.empty() && uart.transmitted == 0 && !f.unit.last_unconfirmed_command_.has_value());
    }
    assert(!f.night.state);
    // HA turns it on again: sent, and the re-send resumes.
    f.night.control(true);
    assert(f.night.state);
    drive();
    expect_night_on_sent();
    board_ack();
    f.unit.functions_tick_(f.unit.night_on_ms_ + 300000);
    drive();
    expect_night_on_sent();
  }
  {
    // A re-send already queued, or sent and awaiting its ACK, when another
    // remote turns night operation off is dropped, not sent or retried.
    RecordingUart uart;
    Fn f;
    setup(f, 300000);
    f.unit.set_uart_parent(&uart);
    auto drive = [&]() {
      f.unit.last_read_millis_ = millis() - 1000;
      f.unit.last_sent_frame_millis_ = millis() - 1000;
      f.unit.last_master_keepalive_ms_ = millis() - 6000;
      f.unit.loop();
    };
    const std::string off_frame = std::string(prefix) + " 04 00 00 00 00 FF CF";
    f.night.control(true);
    drive();
    f.unit.last_unconfirmed_command_.reset();
    uart.transmitted = 0;
    // Queued but not yet on the wire.
    f.unit.functions_tick_(f.unit.night_on_ms_ + 300000);
    assert(f.unit.write_queue_.size() == 1);
    assert(feed(f.unit, off_frame.c_str()));
    drive();
    assert(f.unit.write_queue_.empty() && uart.transmitted == 0 && !f.unit.last_unconfirmed_command_.has_value());
    // On the wire, not yet ACKed: no retry after the ACK timeout.
    f.night.control(true);
    drive();
    assert(f.unit.last_unconfirmed_command_.has_value() && uart.transmitted > 0);
    uart.transmitted = 0;
    assert(feed(f.unit, off_frame.c_str()));
    f.unit.last_unconfirmed_command_sent_ms_ = millis() - 1000;
    drive();
    assert(uart.transmitted == 0 && !f.unit.last_unconfirmed_command_.has_value() && !f.night.state);
    // An OFF is never dropped, and an ON for another function is untouched.
    f.saving.control(false);
    f.unit.function_on_[0] = f.unit.function_known_[0] = true;
    f.night.control(false);
    assert(f.unit.write_queue_.size() == 2);
    drive();
    assert(uart.transmitted > 0);
  }
  {
    // Another remote's ON or OFF sets the switch and publishes it, for all
    // three functions; only night operation has a re-send timer.
    Fn f;
    setup(f, 300000);
    unsigned publications = 0;
    f.night.add_on_state_callback([&](bool) { ++publications; });
    f.night.control(true);
    sent(f.unit);
    publications = 0;
    f.unit.night_on_ms_ = millis() - 200000;
    const uint32_t before = f.unit.night_on_ms_;
    assert(feed(f.unit, (std::string(prefix) + " 04 20 00 00 00 70 9C").c_str()));  // ON seen
    // Unsigned difference: on a freshly booted runner `before` has wrapped below zero.
    assert(f.night.state && f.unit.night_on_ms_ - before >= 200000u);  // re-send timer restarted
    assert(feed(f.unit, (std::string(prefix) + " 04 00 00 00 00 FF CF").c_str()));
    assert(!f.night.state && publications == 1);  // ON was already shown
    for (uint8_t i = 1; i < 3; i++) {
      auto &sw = i == 1 ? f.saving : f.soft;
      const auto &on = captures[i * 2], &off = captures[i * 2 + 1];
      assert(feed(f.unit, (std::string(prefix) + " " + on.data + " " + on.crc).c_str()));
      assert(sw.state && f.unit.function_on_[i] && f.unit.function_known_[i]);
      assert(feed(f.unit, (std::string(prefix) + " " + off.data + " " + off.crc).c_str()));
      assert(!sw.state && !f.unit.function_on_[i]);
      f.unit.functions_tick_(millis() + 3600000);
      assert(f.unit.write_queue_.empty());
    }
  }
  {
    // Energy-saving percentage: read-only, published when seen, restored.
    Fn f;
    setup(f);
    f.percent.set_has_state(false);  // a stored value from an earlier run is not the point here
    assert(!f.percent.has_state());
    assert(feed(f.unit, hm_wrap_text("A0 00 11 09 00 00 40 08 00 00 07 C2 50").c_str()));
    assert(f.percent.has_state() && f.percent.state == 80.0f);
    assert(feed(f.unit, hm_wrap_text("A0 00 11 09 00 00 40 08 00 00 07 C2 4B").c_str()));
    assert(f.percent.state == 75.0f);
    assert(f.unit.write_queue_.empty());  // never sent by the board
    Fn again;
    setup(again);
    assert(again.percent.has_state() && again.percent.state == 75.0f);
  }
}

// Default settings (monitor_temperature_unit: legacy, monitor_code_table:
// none) publish exactly what 54e83ca did for the same replies. Expected values
// are float bits recorded by running these replies through 54e83ca's code
// (intake, then sensors: 02, 03, 03 x0.5, 10 x0.1, 19, 12, 07).
static void legacy_default_checks() {
  constexpr uint32_t NONE = 0xFFFFFFFF;
  struct Row {
    uint8_t id;
    uint16_t raw;
    bool classic;
    uint32_t bits[8];
  };
  // clang-format off
  const Row rows[] = {
      {0x02, 0x0048, false, {0x41A80000, 0x41A80000, NONE, NONE, NONE, NONE, NONE, NONE}},
      {0x02, 0x004C, false, {0x41B80000, 0x41B80000, NONE, NONE, NONE, NONE, NONE, NONE}},
      {0x02, 0x0050, false, {0x41C80000, 0x41C80000, NONE, NONE, NONE, NONE, NONE, NONE}},
      {0x02, 0x0046, false, {0x41A00000, 0x41A00000, NONE, NONE, NONE, NONE, NONE, NONE}},
      {0x02, 0x0016, true, {0x41B00000, 0x41B00000, NONE, NONE, NONE, NONE, NONE, NONE}},
      {0x02, 0x0017, true, {0x41B80000, 0x41B80000, NONE, NONE, NONE, NONE, NONE, NONE}},
      {0x03, 0x0040, false, {0x41B80000, 0x41B80000, 0x41880000, 0x41080000, NONE, NONE, NONE, NONE}},
      {0x03, 0x0020, false, {0x41B80000, 0x41B80000, 0x3F800000, 0x3F000000, NONE, NONE, NONE, NONE}},
      {0x03, 0xFFF6, false, {0x41B80000, 0x41B80000, 0xC1A00000, 0xC1200000, NONE, NONE, NONE, NONE}},
      {0x03, 0x00C8, false, {0x41B80000, 0x41B80000, 0x42AA0000, 0x422A0000, NONE, NONE, NONE, NONE}},
      {0x03, 0x0014, true, {0x41B80000, 0x41B80000, 0x41A00000, 0x41200000, NONE, NONE, NONE, NONE}},
      {0x10, 0x048E, false, {0x41B80000, 0x41B80000, 0x41A00000, 0x41200000, 0x42E93333, NONE, NONE, NONE}},
      {0x10, 0x0400, true, {0x41B80000, 0x41B80000, 0x41A00000, 0x41200000, 0x42CCCCCD, NONE, NONE, NONE}},
      {0x19, 0x0022, false, {0x41B80000, 0x41B80000, 0x41A00000, 0x41200000, 0x42CCCCCD, 0x42080000, NONE, NONE}},
      {0x19, 0xFFF0, false, {0x41B80000, 0x41B80000, 0x41A00000, 0x41200000, 0x42CCCCCD, 0x477FF000, NONE, NONE}},
      {0x19, 0x0005, true, {0x41B80000, 0x41B80000, 0x41A00000, 0x41200000, 0x42CCCCCD, 0x40A00000, NONE, NONE}},
      {0x12, 0x00B4, false, {0x41B80000, 0x41B80000, 0x41A00000, 0x41200000, 0x42CCCCCD, 0x40A00000, 0x43340000, NONE}},
      {0x07, 0x01F9, false, {0x41B80000, 0x41B80000, 0x41A00000, 0x41200000, 0x42CCCCCD, 0x40A00000, 0x43340000, 0x43FC8000}},
      {0x07, 0x0300, true, {0x41B80000, 0x41B80000, 0x41A00000, 0x41200000, 0x42CCCCCD, 0x40A00000, 0x43340000, 0x44400000}},
  };
  // clang-format on
  TestEstia unit;
  unit.set_frame_format(FrameFormat::HM);
  unit.set_master_address(0x00);
  unit.set_remote_address(0x41);
  assert(unit.monitor_unit_ == MonitorUnit::LEGACY && !unit.monitor_code_table_vrf_);
  assert(!unit.restore_power_enabled_);
  sensor::Sensor intake, ta, tcj, tcj_half, pd, to, td, fan;
  unit.set_intake_air_temperature_sensor(&intake);
  unit.add_polled_sensor(0x02, 1.0f, 0, &ta);
  unit.add_polled_sensor(0x03, 1.0f, 0, &tcj);
  unit.add_polled_sensor(0x03, 0.5f, 0, &tcj_half);
  unit.add_polled_sensor(0x10, 0.1f, 0, &pd);
  unit.add_polled_sensor(0x19, 1.0f, 0, &to);
  unit.add_polled_sensor(0x12, 1.0f, 0, &td);
  unit.add_polled_sensor(0x07, 1.0f, 0, &fan);
  sensor::Sensor *all[] = {&intake, &ta, &tcj, &tcj_half, &pd, &to, &td, &fan};
  for (const auto &r : rows) {
    unit.last_sensor_query_id_ = r.id;
    unit.sensor_query_outstanding_ = true;
    std::vector<uint8_t> w;
    if (r.classic) {
      w = {0x00, 0x41, 0x1A, 0x07, 0x80, 0xEF, 0x80, 0x00, 0x2C, uint8_t(r.raw >> 8), uint8_t(r.raw)};
      uint8_t x = 0;
      for (auto b : w)
        x ^= b;
      w.push_back(x);
    } else {
      w = hm_wrap({0xA0, 0x00, 0x1A, 0x0D, 0x00, 0x08, 0x00, 0x00, 0x41, 0x00, 0xEF, 0x00, 0x80, 0x00, 0x2C,
                   uint8_t(r.raw >> 8), uint8_t(r.raw)});
    }
    const auto f = hm_wire_frame(w);
    assert(unit.receive_data_frame(&f));
    for (size_t i = 0; i < 8; ++i) {
      if (r.bits[i] == NONE) {
        assert(!all[i]->has_state());
      } else {
        uint32_t bits;
        std::memcpy(&bits, &all[i]->state, 4);
        if (bits != r.bits[i]) {
          std::cerr << "legacy 0x" << std::hex << int(r.id) << " raw 0x" << r.raw << " sensor " << i << ": 0x" << bits
                    << " != 0x" << r.bits[i] << std::endl;
          std::abort();
        }
      }
    }
  }
  // The protective checks still apply: FF E1 (-30.5 °C in the legacy decode)
  // on TCJ is not published, and a TA outside 0-45 °C is not kept for the report.
  const float tcj_before = tcj.state, kept = unit.intake_air_temperature_;
  unit.last_sensor_query_id_ = 0x03;
  unit.sensor_query_outstanding_ = true;
  assert(unit.receive_data_frame(&static_cast<const DataFrame &>(hm_monitor_reply(0x00, 0x41, 0xFFE1))));
  assert(tcj.state == tcj_before);
  unit.last_sensor_query_id_ = 0x02;
  unit.sensor_query_outstanding_ = true;
  assert(unit.receive_data_frame(&static_cast<const DataFrame &>(hm_monitor_reply(0x00, 0x41, 0x0000))));  // -15 °C
  near(intake.state, -15.0f);
  assert(unit.intake_air_temperature_ == kept);
  // Without a code table a named scale still applies.
  sensor::Sensor named;
  unit.add_polled_sensor(0x10, 1.0f, 0, &named, uint8_t(MonitorScale::DIV10));
  unit.last_sensor_query_id_ = 0x10;
  unit.sensor_query_outstanding_ = true;
  assert(unit.receive_data_frame(&static_cast<const DataFrame &>(hm_monitor_reply(0x00, 0x41, 0x048E))));
  near(named.state, 116.6f);
  near(pd.state, 116.6f);  // raw x 0.1, as before
  near(td.state, 180.0f);  // TD raw without the table
}

// A scan keeps the board's 0x55 report and 15/0C query going, and their
// replies never count as scan replies.
static void contact_during_scan_checks() {
  using scan_test::Sim;
  using scan_test::setup_air_handler;
  using scan_test::hm_value;
  TestEstia unit;
  setup_air_handler(unit);
  unit.always_report_temperature_ = true;  // this board is a follower, 0x41
  unit.set_monitor_scan_range(0x00, 0x00);
  unit.intake_air_temperature_ = 21.0f;
  unit.intake_air_good_ms_ = millis() - (TA_LAST_GOOD_MAX_AGE_MS - 1000);  // about to expire
  unit.target_temperature = 25.0f;
  Sim sim(unit);
  unit.start_monitor_scan();
  while (sim.queries.empty()) sim.step();

  const auto contact = [&]() {
    unit.send_regular_remote_temperature_();
    assert(unit.write_queue_.size() == 1);
    const DataFrame report = unit.write_queue_.front();
    unit.write_queue_.pop();
    assert(report.opcode1 == OPCODE_TEMPERATURE && report.data[1] == 0x81);
    unit.send_ping();
    assert(unit.write_queue_.size() == 1);
    assert(unit.write_queue_.front().opcode1 == OPCODE_ERROR_HISTORY);
    unit.write_queue_.pop();
    return report.data[3];
  };
  // TA - 0.5, although TA can't be polled during the scan and would have expired.
  const uint32_t age = unit.scan_.ta_age_ms;
  assert(age < TA_LAST_GOOD_MAX_AGE_MS);
  unit.intake_air_good_ms_ -= 3600000;  // as if an hour passed
  assert(contact() == 111);
  assert(!unit.send_raw_frame_from_text("A0 00 15 0C"));  // raw frames are held

  // The unit's answers (the 15/0C ACK and a status) leave the scan's query waiting.
  const auto ack = hm_wire_frame(hm_wrap(hex_bytes("A0 00 18 0B 00 08 00 00 41 00 0C 00 00 48 00")));
  assert(unit.receive_data_frame(&ack));
  const auto status = hm_wire_frame(hm_wrap(hex_bytes(
      "A0 00 58 21 00 08 00 00 FE 00 81 35 44 00 00 6A 75 E9 00 55 55 40 00 00 00 76 6E 55 00 00 00 00 00 01 00 00 00")));
  unit.receive_data_frame(&status);
  assert(unit.scan_.awaiting && unit.scan_.answered == 0);
  sim.reply_at(sim.now + 100, hm_value(0x00, 0x41, 0x002B));
  sim.run(20000);
  assert(unit.scan_.end == 1 && unit.scan_.answered == 1 && unit.scan_.other == 0);
  assert(sim.has_prefix("SCAN code=0x00 result=ok raw=0x002B"));
  // The TA is as old as it was when the scan began.
  assert(millis() - unit.intake_air_good_ms_ - age < 1000);
}

// HM check codes: captured frames of a ducted unit (master 0x00) and a wall head (0x03).
static void hm_check_code_checks() {
  const char *const E04 = "A0 00 1C 0D 00 08 00 00 FE 00 49 08 00 44 E9 00 00 75 95";
  const char *const E04_CLEAR = "A0 00 1C 0D 00 08 00 00 FE 00 49 08 00 00 E9 00 00 11 CE";
  const char *const E03 = "A0 00 1C 0D 00 08 03 00 FE 00 49 08 03 43 E9 00 00 C1 CB";
  const char *const E03_CLEAR = "A0 00 1C 0D 00 08 03 00 FE 00 49 08 03 00 E9 00 00 F2 B1";
  const char *const ASKED_E04 = "A0 00 58 0D 00 08 00 00 FE 00 49 08 00 44 E9 00 00 C6 9E";
  const char *const REQUEST = "A0 00 55 07 00 00 40 08 00 00 49 8C 64";
  const char *const AH_58_FAULT =
      "A0 00 58 21 00 08 00 00 FE 00 81 35 44 00 00 6A 75 E9 FF 55 55 40 00 00 00 76 6E 55 00 00 FF 00 00 01 00 00 00 "
      "87 85";
  const char *const HEAD_58_FAULT =
      "03 FE 58 1C 80 81 35 44 01 00 67 77 E9 FF 50 00 00 00 00 00 76 6E 00 00 00 FF 00 00 00 00 00 00 79";
  const char *const HEAD_58_CLEAR =
      "03 FE 58 1C 80 81 35 44 00 00 67 77 E9 00 50 00 00 00 00 00 76 6E 00 00 00 00 00 00 00 00 00 00 78";

  struct Board {
    TestEstia unit;
    text_sensor::TextSensor code;
    binary_sensor::BinarySensor active;
    std::vector<std::string> codes;
    explicit Board(uint8_t master) {
      hm_monitor_setup(unit);
      unit.set_master_address(master);
      unit.set_remote_address(master == 0 ? 0x41 : 0x40);
      unit.set_fault_code_text_sensor(&code);
      unit.set_fault_active_binary_sensor(&active);
      unit.set_autoreset_errors(true);  // must never come into it
      code.add_on_state_callback([this](const std::string &s) { codes.push_back(s); });
    }
    void feed(const char *wire) {
      const bool hm = std::string(wire).rfind("A0 00", 0) == 0;
      DataFrame f;
      if (hm) {
        f = hm_wire_frame(hex_bytes(wire));
        assert(f.validate_hm_crc16());
      } else {
        DataFrameReader reader;
        reader.set_frame_format(FrameFormat::HM);
        for (const uint8_t byte : hex_bytes(wire)) reader.put(byte);
        f = reader.frame;
      }
      unit.receive_data_frame(&f);
      assert(unit.write_queue_.empty() && unit.raw_write_queue_.empty());  // listen only
    }
    bool shows(const char *text, bool on) const {
      return code.has_state() && code.state == text && active.has_state() && active.state == on;
    }
  };

  {
    Board b(0x00);
    assert(!b.code.has_state() && !b.active.has_state());  // unknown after boot
    b.feed(E04);
    assert(b.shows("E04", true));
    b.feed(AH_58_FAULT);
    b.feed(ASKED_E04);
    // The wired remote's fault query (55 .. 49) is a classic remote error
    // report once converted. With autoreset off (the default) it only sets the
    // sensor; the check code itself still comes from the master's frames.
    binary_sensor::BinarySensor remote_error;
    b.unit.set_remote_error_binary_sensor(&remote_error);
    b.unit.set_autoreset_errors(false);
    b.feed(REQUEST);
    assert(remote_error.has_state() && remote_error.state);
    assert(b.shows("E04", true) && b.codes.size() == 1);
    // With autoreset on, the same query does send a reset.
    b.unit.set_autoreset_errors(true);
    const auto request = hm_wire_frame(hex_bytes(REQUEST));
    assert(b.unit.receive_data_frame(&request));
    assert(!b.unit.write_queue_.empty() || !b.unit.raw_write_queue_.empty());
    while (!b.unit.write_queue_.empty()) b.unit.write_queue_.pop();
    while (!b.unit.raw_write_queue_.empty()) b.unit.raw_write_queue_.pop();
    assert(b.shows("E04", true) && b.codes.size() == 1);
    b.feed(E04_CLEAR);
    assert(b.shows("None", false));
    b.feed(E03);  // the other unit's bus: not our master
    assert(b.shows("None", false));
  }
  {
    Board b(0x03);
    b.feed(E03);
    assert(b.shows("E03", true));
    b.feed(HEAD_58_FAULT);
    assert(b.shows("E03", true));
    b.feed(E03_CLEAR);
    assert(b.shows("None", false));
    b.feed(HEAD_58_CLEAR);
    assert(b.codes.size() == 2);
  }
  {
    // A wrong unit byte, from our own master, is ignored.
    Board b(0x00);
    const auto wire = hm_wrap(hex_bytes("A0 00 1C 0D 00 08 00 00 FE 00 49 08 03 43 E9 00 00"));
    const auto f = hm_wire_frame(wire);
    assert(f.validate_hm_crc16() && f.source == 0x00 && f.data[3] == 0x03);
    b.unit.receive_data_frame(&f);
    assert(!b.code.has_state() && !b.active.has_state());
  }
  {
    // Boot during a fault, classic 58: active, code unknown until a 49 frame.
    Board b(0x03);
    b.feed(HEAD_58_FAULT);
    assert(b.shows("Unknown", true));
    b.feed(E03);
    assert(b.shows("E03", true));
  }
  {
    // Boot during a fault, HM 58; then a missed clear frame.
    Board b(0x00);
    b.feed(AH_58_FAULT);
    assert(b.shows("Unknown", true));
    b.feed(E04);
    assert(b.shows("E04", true));
    Board head(0x03);
    head.feed(E03);
    head.feed(HEAD_58_CLEAR);
    assert(head.shows("None", false));
  }
  {
    // A clear marker is the first thing heard.
    Board b(0x03);
    b.feed(HEAD_58_CLEAR);
    assert(b.shows("None", false));
  }
  {
    // The marker is ignored in setting mode and while it settles.
    Board b(0x03);
    for (const auto state : {TestEstia::SettingGuard::IN_SESSION, TestEstia::SettingGuard::SETTLING}) {
      b.unit.setting_guard_ = state;
      b.feed(HEAD_58_FAULT);
      assert(!b.code.has_state());
    }
  }
  {
    // Encoding: every letter, and patterns with no name.
    const struct { uint8_t code; const char *text; } cases[] = {
        {0x21, "C01"}, {0x44, "E04"}, {0x77, "F23"}, {0x81, "H01"}, {0xA2, "J02"}, {0xC9, "L09"},
        {0xFF, "P31"}, {0x05, "0x05"}, {0x40, "0x40"}};
    Board b(0x00);
    for (const auto &c : cases) {
      b.unit.set_hm_check_code_(c.code);
      assert(b.shows(c.text, true));
    }
  }
  {
    // Estia keeps its own diagnostics: HM frames don't touch them.
    TestEstia unit;
    text_sensor::TextSensor code;
    unit.set_frame_format(FrameFormat::ESTIA);
    unit.set_master_address(0x00);
    unit.set_fault_code_text_sensor(&code);
    const auto f = hm_wire_frame(hex_bytes(E04));
    unit.observe_hm_check_code_(&f);
    const auto status = hm_wire_frame(hex_bytes(AH_58_FAULT));
    unit.observe_hm_check_marker_(&status);
    assert(!code.has_state());
  }
}

// The unit's own power-on after a power cut is a command, not a parameter report.
static void master_parameter_checks() {
  const auto heating = [](TestEstia &unit) {
    hm_monitor_setup(unit);
    unit.set_master_address(0x00);
    unit.set_remote_address(0x41);
    unit.tcc_state.power = 1;
    unit.tcc_state.mode = MODE_HEAT;
    unit.tcc_state.target_temp = 22.0f;
    unit.mode = climate::CLIMATE_MODE_HEAT;
    unit.target_temperature = 22.0f;
  };
  const auto unchanged = [](TestEstia &unit, unsigned publications) {
    assert(unit.tcc_state.power == 1 && unit.tcc_state.mode == MODE_HEAT && unit.tcc_state.target_temp == 22.0f);
    assert(unit.mode == climate::CLIMATE_MODE_HEAT && unit.target_temperature == 22.0f && publications == 0);
    assert(unit.write_queue_.empty() && unit.raw_write_queue_.empty() && !unit.last_unconfirmed_command_.has_value());
  };
  // The captured frame, then too-short ones: nothing is read past their end.
  const std::vector<std::vector<uint8_t>> ignored = {
      hex_bytes("A0 00 11 08 00 08 00 08 00 00 41 03 72 07"),
      hm_wrap(hex_bytes("A0 00 11 08 00 08 00 08 00 00 41 02")),
      hm_wrap(hex_bytes("A0 00 11 07 00 08 00 08 00 00 41")),
  };
  for (const auto &wire : ignored) {
    TestEstia unit;
    heating(unit);
    unsigned publications = 0;
    unit.add_on_state_callback([&](climate::Climate &) { ++publications; });
    const auto f = hm_wire_frame(wire);
    assert(f.validate_hm_crc16() && f.source == 0x00 && f.dest == 0x00 && f.data_length < 4);
    assert(unit.receive_data_frame(&f));
    unchanged(unit, publications);
  }
  // A parameter report still sets the state.
  {
    TestEstia unit;
    heating(unit);
    unit.tcc_state.power = 0;
    unit.mode = climate::CLIMATE_MODE_OFF;
    DataFrame f{};
    f.source = 0x00; f.dest = 0x52; f.opcode1 = OPCODE_PARAMETER; f.data_length = 4;
    const uint8_t data[] = {0x80, 0x86, 0x24, 0x01};
    std::copy(std::begin(data), std::end(data), f.data);
    f.data[4] = f.calculate_crc();
    assert(unit.receive_data_frame(&f));
    assert(unit.tcc_state.power == 1 && unit.mode != climate::CLIMATE_MODE_OFF);
    assert(unit.write_queue_.empty());
  }
}

// Receive errors flagged while we transmit are counted apart from the rest.
static void rx_error_checks() {
  TestEstia unit;
  RecordingUart uart;
  unit.set_uart_parent(&uart);
  sensor::Sensor received, during_tx;
  unit.set_rx_error_events_sensor(&received);
  unit.set_rx_error_events_tx_sensor(&during_tx);
  const uint8_t bytes[] = {0x00};
  const auto send = [&](bool before, bool during) {
    unit.rx_errors = {before, during};
    unit.write_bus_frame_(bytes, sizeof(bytes));
    assert(unit.rx_errors.empty());
  };
  send(false, false);
  send(true, false);
  send(false, true);
  send(true, true);
  unit.rx_errors = {true};
  unit.check_rx_error_(false);
  assert(!received.has_state() && !during_tx.has_state());  // only the one-minute timer publishes
  unit.publish_rx_error_events_();
  assert(received.state == 3 && during_tx.state == 2);
}

// Each frame sent should be heard back; only the ones that are not get counted.
static void tx_echo_checks() {
  TestEstia unit;
  RecordingUart uart;
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::HM);
  unit.set_read_only(true);  // nothing but the frames written below
  unit.can_read_packet = true;
  sensor::Sensor mismatches;

  const auto classic = hex_bytes("40 03 17 08 08 80 EF 00 2C 08 00 03 1C");
  const auto wrapped = hex_bytes("A0 00 15 0B 00 00 40 08 03 00 14 F2 00 10 00 54 38");
  const auto send = [&](const std::vector<uint8_t> &bytes) { unit.write_bus_frame_(bytes.data(), bytes.size()); };
  const auto hear = [&](const std::vector<uint8_t> &bytes) {
    uart.rx.insert(uart.rx.end(), bytes.begin(), bytes.end());
    for (unsigned i = 0; i < 4 && uart.available(); i++) unit.loop();
    assert(!uart.available());
  };
  const auto wait_out_window = [&]() {
    for (auto &pending : unit.pending_echoes_) pending.sent_ms -= 2000;
    unit.loop();
    assert(unit.pending_echoes_.empty());
  };

  send(classic);
  assert(unit.pending_echoes_.empty());  // sensor off: nothing is kept
  unit.set_tx_echo_mismatches_sensor(&mismatches);

  // Classic and A0:00-wrapped frames are both recognised.
  send(classic);
  hear(classic);
  send(wrapped);
  hear(wrapped);
  assert(unit.pending_echoes_.empty() && unit.tx_echo_mismatches_ == 0);

  // A second and third send before the first echo is processed, in either order.
  send(classic);
  send(wrapped);
  send(classic);
  assert(unit.pending_echoes_.size() == 3);
  hear(classic);
  hear(wrapped);
  assert(unit.pending_echoes_.size() == 1);  // one echo answers one send
  hear(classic);
  assert(unit.pending_echoes_.empty() && unit.tx_echo_mismatches_ == 0);

  // No echo, and a damaged one: counted once the window has passed, not before.
  send(classic);
  unit.loop();
  assert(unit.tx_echo_mismatches_ == 0);
  wait_out_window();
  assert(unit.tx_echo_mismatches_ == 1);
  auto damaged = wrapped;
  damaged.back() ^= 0x01;  // the CRC-16 trailer only
  send(wrapped);
  hear(damaged);
  wait_out_window();
  assert(unit.tx_echo_mismatches_ == 2);

  // More sends than are tracked: the oldest is counted rather than forgotten.
  for (unsigned i = 0; i < 5; i++) send(classic);
  assert(unit.pending_echoes_.size() == 4 && unit.tx_echo_mismatches_ == 3);
  for (unsigned i = 0; i < 4; i++) hear(classic);
  assert(unit.pending_echoes_.empty() && unit.tx_echo_mismatches_ == 3);

  // Only counted: one write per send, and nothing queued to go again.
  assert(uart.writes.size() == 13 && unit.write_queue_.empty() && unit.raw_write_queue_.empty());
  assert(!mismatches.has_state());
  unit.publish_rx_error_events_();
  assert(mismatches.state == 3);
}

// The converted form of the types HM pads with a 00 is the classic one, and a
// reply in either framing ends in the same place.
static void hm_classic_reply_checks() {
  const auto classic = [](const char *without_crc) {
    auto bytes = hex_bytes(without_crc);
    uint8_t crc = 0;
    for (const uint8_t b : bytes) crc ^= b;
    bytes.push_back(crc);
    return hm_wire_frame(bytes);
  };
  const auto same = [](const DataFrame &a, const DataFrame &b) {
    return a.size() == b.size() && std::memcmp(a.raw, b.raw, a.size()) == 0;
  };
  // Sensor code: value, not available, busy. HM is as captured on the wire.
  struct Reply {
    const char *hm, *classic;
  };
  const Reply value{"A0 00 1A 0D 00 08 00 00 41 00 EF 00 80 00 2C 00 3F 1F 7C", "00 41 1A 07 80 EF 80 00 2C 00 3F"};
  const Reply a2{"A0 00 1A 0D 00 08 00 00 41 00 EF 00 80 00 A2 00 2C", "00 41 1A 07 80 EF 80 00 A2 00 2C"};
  const Reply a3{"A0 00 1A 0D 00 08 00 00 41 00 EF 00 80 00 A3 00 2C", "00 41 1A 07 80 EF 80 00 A3 00 2C"};
  for (const auto &reply : {value, a2, a3}) {
    auto wire = hex_bytes(reply.hm);
    if (wire.size() == size_t(wire[3]) + 4) wire = hm_wrap(wire);
    const auto from_hm = hm_wire_frame(wire);
    assert(from_hm.is_hm_wrapped() && same(from_hm, classic(reply.classic)));
    std::vector<std::array<float, 3>> results;
    for (const auto &frame : {from_hm, classic(reply.classic)}) {
      TestEstia unit;
      hm_monitor_setup(unit);
      sensor::Sensor ta;
      unit.add_polled_sensor(0x02, 1.0f, 60000, &ta);
      hm_monitor_answer(unit, 0x02, frame);
      results.push_back({ta.has_state() ? ta.state : -1.0f, float(unit.monitor_busy_active_(millis())),
                         float(unit.setting_guard_active_())});
    }
    assert(results[0] == results[1]);
    assert((results[0][0] != -1.0f) == (reply.hm == value.hm));
    assert((results[0][1] != 0) == (reply.hm == a3.hm));
  }
  // An outdoor DN reply leaves the monitor query waiting.
  for (const auto &frame :
       {hm_wire_frame(hex_bytes("A0 00 1A 11 00 08 00 00 41 00 EF 00 80 00 14 00 18 00 03 00 02 64 D1")),
        classic("00 41 1A 0B 80 EF 80 00 14 00 18 00 03 00 02")}) {
    TestEstia unit;
    hm_monitor_setup(unit);
    unit.last_sensor_query_id_ = 0x02;
    unit.sensor_query_outstanding_ = true;
    assert(unit.is_dn_reply_(&frame) && unit.receive_data_frame(&frame));
    assert(unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == 0x02);
  }
  // E8 replies (type 18) never had the extra 00.
  for (const char *reply : {"00:40:18:06:80:E8:00:01:00:05", "00:40:18:04:80:A2:00:E8", "00:40:18:04:80:A3:00:E8"}) {
    std::string spaced = reply;
    for (auto &c : spaced) c = c == ':' ? ' ' : c;
    assert(same(registration_hm(reply), classic(spaced.c_str())));
  }
  // Each of the four types loses the 00; anything else there stays.
  for (const uint8_t type : {0x12, 0x13, 0x17, 0x1A}) {
    for (const uint8_t pad : {0x00, 0x01}) {
      const auto f = hm_wire_frame(hm_wrap({0xA0, 0x00, type, 0x0A, 0x00, 0x00, 0x40, 0x08, 0x00, 0x00, 0x80, pad,
                                            0xEF, 0x55}));
      const std::vector<uint8_t> got(f.raw, f.raw + f.size() - 1);
      const std::vector<uint8_t> dropped{0x40, 0x00, type, 0x04, 0x08, 0x80, 0xEF, 0x55};
      const std::vector<uint8_t> kept{0x40, 0x00, type, 0x05, 0x08, 0x80, pad, 0xEF, 0x55};
      assert(got == (pad == 0x00 ? dropped : kept) && f.crc() == f.calculate_crc());
    }
  }
  // Other types keep a 00 in that position.
  const auto status = hm_wire_frame(hm_wrap({0xA0, 0x00, 0x55, 0x09, 0x00, 0x00, 0x40, 0x08, 0x00, 0x00, 0x81, 0x00, 0x71}));
  assert(status.data_length == 4 && status.raw[6] == 0x00 && status.raw[7] == 0x71);
}
#include "test_hm_transmit.h"
#include "test_monitor_session.h"
#include "test_e8_reads.h"
#include "test_bus_sim.h"
#include "test_watch_snapshot.h"
#include "test_scan_pause.h"
#include "test_memory_scan.h"
#include "test_scan_commands.h"
#include "test_scheduler.h"
#include "test_modes.h"
#include "test_gaps.h"

// The quiet time before a transmission counts from the last byte, not from the
// last complete frame. Air handler bus, 2026-12-22 12:29:23: junk shifted the
// reader, so it threw away a wall remote's command in pieces, and the board then
// transmitted over the unit's ACK.
static void quiet_after_discarded_bytes_checks() {
  TestEstia unit;
  RecordingUart uart;
  unit.set_uart_parent(&uart);
  unit.set_frame_format(FrameFormat::HM);
  unit.boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS;
  unit.can_read_packet = true;
  const auto age = [&](uint32_t last_byte_ms) {
    unit.last_read_millis_ = millis() - last_byte_ms;
    unit.last_received_frame_millis_ = millis() - 1766;  // the last complete frame
    unit.last_sent_frame_millis_ = millis() - 1954;
  };
  const auto hear = [&](const char *hex) {
    const auto bytes = hex_bytes(hex);
    uart.rx.insert(uart.rx.end(), bytes.begin(), bytes.end());
    while (uart.available()) unit.loop();
  };

  age(1766);
  hear("00 FE A0 00 11 08 00 00 40 08 00 00 41 02 BF B3");
  assert(unit.data_reader.data_index_ == 0);  // all of it discarded, no frame completed
  assert(unit.enqueue_raw_frame_(hex_bytes("41 00 17 08 08 80 EF 00 2C 08 00 16 0B")));
  age(20);
  unit.loop();
  assert(uart.transmitted == 0);

  // Still held after the reader has given up on a fragment. The fragment counts
  // as one error, however long the silence that follows.
  hear("A0 00 11");
  unit.data_reader.consume_reset_count();
  age(300);
  for (unsigned i = 0; i < 5; i++) unit.loop();
  assert(unit.data_reader.data_index_ == 0);
  assert(unit.data_reader.consume_reset_count() == 1);
  assert(uart.transmitted == 0);

  age(600);
  unit.loop();
  assert(uart.transmitted == 13);
}

int main() {
  setup_sim_seed();
  zone_mode_capability_checks();
  new (&App) Application();
  host::setup_preferences();
  quiet_after_discarded_bytes_checks();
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
  new (&App) Application();
  first_gen_dhw_demand_checks();
  first_gen_activity_checks();
  first_gen_indicator_checks();
  first_gen_feature_control_checks();
  control_checks();
  tu2c_address_checks();
  startup_address_checks();
  intake_air_temperature_checks();
  hm_mixed_framing_status_checks();
  hm_sensor_reply_checks();
  hm_dn_reply_checks();
  hm_remote_ping_checks();
  initial_binary_sensor_checks();
  hm_status_extras_checks();
  regular_temperature_checks();
  first_gen_keepalive_checks();
  tu2c_fan_level_checks();
  read_only_transmission_checks();
  command_retry_checks();
  hm_registration_checks();
  hm_four_byte_command_ack_checks();
  hm_captured_wire_checks();
  hm_raw_echo_checks();
  hm_announce_bytes_checks();
  hm_announce_accepted_checks();
  hm_announce_busy_checks();
  hm_announce_silent_checks();
  hm_announce_classic_only_checks();
  hm_announce_queued_checks();
  auto_classic_unit_checks();
  auto_hm_unit_checks();
  hm_announce_echo_checks();
  hm_announce_collision_checks();
  hm_announce_read_only_checks();
  classic_announce_checks();
  target_range_checks();
  hm_monitor_checks();
  setting_mode_checks();
  plausibility_checks();
  power_restore_checks();
  setpoint_limit_checks();
  monitor_code_ff_checks();
  awsu52_decode_checks();
  function_checks();
  legacy_default_checks();
  monitor_scan_checks();
  contact_during_scan_checks();
  hm_check_code_checks();
  master_parameter_checks();
  rx_error_checks();
  tx_echo_checks();
  hm_classic_layout_checks();
  hm_classic_reply_checks();
  hm_transmit_checks();
  monitor_session_checks();
  e8_read_checks();
  bus_sim::first_question_checks();
  bus_sim::watch_checks();
  bus_sim::snapshot_checks();
  bus_sim::scan_pause_all_checks();
  bus_sim::dn_scan_checks();
  bus_sim::memory_checks();
  bus_sim::scan_command_checks();
  bus_sim::scheduler_checks();
  mode_checks();
  gap_checks();
  // What the board does is the same whichever framing it transmits in.
  test_hm_transmit_framing = true;
  hm_registration_checks();
  setting_mode_checks();
  power_restore_checks();
  setpoint_limit_checks();
  function_checks();
  contact_during_scan_checks();
  test_hm_transmit_framing = false;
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
