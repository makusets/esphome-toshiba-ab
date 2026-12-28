// hm_transmit_framing checks, included by test_estia_telemetry.cpp after its
// helpers (TestEstia, RecordingUart, hex_bytes, hm_wire_frame, hm_wrap,
// registration_hm, hm_monitor_setup, hm_monitor_answer).
#pragma once
#include <string>

static std::string wire_text(const std::vector<uint8_t> &bytes) {
  std::string out;
  char buf[4];
  for (const uint8_t b : bytes) {
    std::snprintf(buf, sizeof(buf), "%02X ", b);
    out += buf;
  }
  if (!out.empty()) out.pop_back();
  return out;
}

struct SendUnit : TestEstia {
  RecordingUart uart;
  explicit SendUnit(FrameFormat format = FrameFormat::HM) {
    set_uart_parent(&uart);
    set_frame_format(format);
    set_master_address(0x00);
    set_remote_address(0x40);
    set_autonomous(false);
    boot_millis_ = millis() - INITIAL_FRAME_SEND_BLOCK_MILLIS * 3;
    announce_ack_received_ = true;
    master_address_confirmed_ = true;
    read_only_ = false;
    set_restore_power_after_setting_mode(false);
  }
  void transmit() {
    last_read_millis_ = millis() - 1000;
    last_sent_frame_millis_ = millis() - 1000;
    last_master_keepalive_ms_.reset();
    loop();
  }
  // Sends everything queued, taking each tracked command as acknowledged.
  void flush() {
    for (int i = 0; i < 20 && (!write_queue_.empty() || !raw_write_queue_.empty()); ++i) {
      transmit();
      last_unconfirmed_command_.reset();
    }
    assert(write_queue_.empty() && raw_write_queue_.empty());
  }
};

// Every kind of frame a Normal/HM board sends, apart from the registration
// ticks. Uses only what 2e4a39e already had, so that its output could be taken
// from that commit (see CLASSIC_SESSION below).
static std::vector<std::string> classic_session(FrameFormat format) {
  SendUnit unit(format);
  unit.remote_announce();
  unit.flush();
  unit.send_ping();
  unit.flush();
  unit.target_temperature = 21.0f;
  unit.send_regular_remote_temperature_();
  unit.flush();
  unit.send_remote_temp(21.5f);
  unit.flush();
  unit.send_read_block(0xE8, 0x0001, 0x0094);
  unit.flush();
  unit.send_sensor_query(0x03);
  unit.flush();
  unit.tcc_state.power = 0;
  unit.tcc_state.mode = 1;
  unit.tcc_state.fan = 2;
  unit.tcc_state.vent = 0;
  unit.tcc_state.target_temp = 21.0f;
  TccState next = unit.tcc_state;
  next.power = 1;
  next.mode = 2;
  next.fan = 3;
  next.vent = 1;
  next.target_temp = 23.0f;
  unit.send_new_state(&next);
  unit.flush();
#ifdef USE_TOSHIBA_AB_FUNCTIONS
  unit.function_set_(0, true);
  unit.flush();
#endif
  unit.autoreset_remote_error_();
  unit.flush();
  unit.control_vent(true);
  unit.flush();
  if (format == FrameFormat::NORMAL) {
    unit.send_raw_frame_from_text("40:00:15:02:08:42:1D");
  } else {
    unit.send_raw_frame_from_text("A0:00:15:09:00:00:40:08:00:00:07:00:C2:F3:DC");
    unit.send_raw_frame_from_text("40:00:15:07:08:0C:81:00:00:48:00:9F");
  }
  unit.flush();
  // A command that is not acknowledged is sent again.
  unit.send_new_state(&next);
  unit.transmit();
  unit.last_unconfirmed_command_sent_ms_ = millis() - 5000;
  unit.transmit();
  unit.last_unconfirmed_command_.reset();
  unit.flush();
  std::vector<std::string> out;
  for (const auto &w : unit.uart.writes) out.push_back(wire_text(w));
  return out;
}

#ifdef CAPTURE_SESSION
static void hm_transmit_checks() {
  for (const auto format : {FrameFormat::NORMAL, FrameFormat::HM}) {
    std::cout << "SESSION\n";
    for (const auto &w : classic_session(format)) std::cout << "    \"" << w << "\",\n";
  }
}
#else

#include "hm_classic_session.inc"

struct Pair {
  const char *name, *classic, *hm;
};
// Real wired-remote frames.
static const Pair WIRED_REMOTE_PAIRS[] = {
    {"announce", "40 F0 15 02 00 0D AA", "A0 00 15 07 00 00 40 00 F0 00 0D 07 CB"},
    {"status question", "40 00 15 07 08 0C 81 00 00 48 00 9F",
     "A0 00 15 0C 00 00 40 08 00 00 0C 81 00 00 48 00 49 E8"},
    {"E8 94", "40 00 15 06 08 E8 00 01 00 94 26", "A0 00 15 0B 00 00 40 08 00 00 E8 00 01 00 94 47 7D"},
    {"power off", "40 00 11 03 08 41 02 19", "A0 00 11 08 00 00 40 08 00 00 41 02 BF B3"},
    {"mode, fan", "40 00 11 03 08 42 03 1B", "A0 00 11 08 00 00 40 08 00 00 42 03 84 52"},
    {"full state", "40 00 11 0B 08 4C 13 15 6A 00 33 33 F6 02 55 D3",
     "A0 00 11 10 00 00 40 08 00 00 4C 13 15 6A 00 33 33 F6 02 55 67 E7"},
    {"night operation on", "40 00 11 07 08 54 04 20 00 00 00 2E",
     "A0 00 11 0C 00 00 40 08 00 00 54 04 20 00 00 00 70 9C"},
    {"temperature report", "40 00 55 05 08 81 01 72 00 EA", "A0 00 55 0B 00 00 40 08 00 00 81 01 72 00 00 75 51"},
    {"monitor 06", "40 00 17 08 08 80 EF 00 2C 08 00 06 1A",
     "A0 00 17 0F 00 00 40 08 00 00 80 00 EF 00 2C 08 00 06 00 2C 40"},
};

static DataFrame classic_frame(const std::vector<uint8_t> &bytes) {
  DataFrame f{};
  std::copy(bytes.begin(), bytes.end(), f.raw);
  assert(f.size() == bytes.size() && f.crc() == f.calculate_crc());
  return f;
}

static void hm_pair_checks() {
  for (const auto &pair : WIRED_REMOTE_PAIRS) {
    const auto classic = classic_frame(hex_bytes(pair.classic));
    const auto hm = hex_bytes(pair.hm);
    const auto built = ToshibaAbClimate::hm_wire_from_classic_(classic);
    // The announce is never converted by the wire step: it has its own builder.
    if (std::string(pair.name) == "announce") {
      SendUnit unit;
      assert(built.empty() && unit.hm_announce_frame_() == hm);
    } else {
      assert(built == hm);
    }
    // Back to classic as the reader converts it. A monitor query and a 0x55
    // report keep the wired remote's 00 at the end.
    const auto back = hm_wire_frame(hm);
    assert(back.validate_hm_crc16());
    std::vector<uint8_t> bytes(back.raw, back.raw + back.size() - 1);
    if (classic.opcode1 == 0x17 || classic.opcode1 == 0x55) {
      assert(bytes.back() == 0x00);
      bytes.pop_back();
      bytes[3]--;
    }
    assert(bytes == std::vector<uint8_t>(classic.raw, classic.raw + classic.size() - 1));
    // Already in HM: left alone, so a raw or received wire frame is not wrapped twice.
    DataFrame wrapped{};
    std::copy(hm.begin(), hm.end(), wrapped.raw);
    assert(ToshibaAbClimate::hm_wire_from_classic_(wrapped).empty());
  }
}

static void classic_session_checks() {
  assert(classic_session(FrameFormat::NORMAL) == CLASSIC_SESSION_NORMAL);
  assert(classic_session(FrameFormat::HM) == CLASSIC_SESSION_HM);
}

// Sends what `queue` queued, and hands the board its own echo.
static std::vector<uint8_t> send_one_hm(SendUnit &unit, const std::function<void()> &queue) {
  unit.uart.writes.clear();
  queue();
  assert(unit.write_queue_.size() == 1);
  const auto classic = unit.write_queue_.front();
  unit.transmit();
  assert(unit.uart.writes.size() == 1);
  const auto wire = unit.uart.writes.back();
  assert(wire[0] == 0xA0 && wire[1] == 0x00 && wire == ToshibaAbClimate::hm_wire_from_classic_(classic));
  const auto echo = hm_wire_frame(wire);
  assert(echo.validate_hm_crc16() && unit.is_own_tx_echo_(&echo));
  // With an automatic address, an echo taken for another remote's frame would move the board.
  assert(unit.receive_data_frame(&echo) && unit.remote_address_ == 0x40);
  return wire;
}

static DataFrame classic_reply(const char *without_crc) {
  auto bytes = hex_bytes(without_crc);
  uint8_t crc = 0;
  for (const uint8_t b : bytes) crc ^= b;
  bytes.push_back(crc);
  return hm_wire_frame(bytes);
}

static void hm_tracked_command_checks() {
  TccState base{};
  base.mode = 1;
  base.fan = 2;
  base.vent = 0;
  base.power = 1;
  base.target_temp = 21.0f;
  std::vector<std::function<void(SendUnit &)>> commands;
  const auto state = [&](const std::function<void(TccState &)> &change) {
    commands.push_back([base, change](SendUnit &unit) {
      unit.tcc_state = base;
      TccState next = base;
      change(next);
      assert(unit.send_new_state(&next) == 1);
    });
  };
  state([](TccState &s) { s.power = 0; });
  state([](TccState &s) { s.mode = 2; });
  state([](TccState &s) { s.fan = 3; });
  state([](TccState &s) { s.target_temp = 23.0f; });
#ifdef USE_TOSHIBA_AB_FUNCTIONS
  for (uint8_t index = 0; index < 3; ++index)
    commands.push_back([index](SendUnit &unit) { unit.function_set_(index, true); });
#endif
  // A broadcast louvre command: the indoor unit acknowledges it.
  commands.push_back([](SendUnit &unit) {
    unit.send_command(classic_frame(hex_bytes("40:F0:11:05:00:4C:21:0B:72:B0")));
  });
  for (const auto &queue : commands) {
    for (const bool hm_ack : {true, false}) {
      SendUnit unit;
      unit.set_hm_transmit_framing(true);
      uint8_t opcode2 = 0;
      send_one_hm(unit, [&]() {
        queue(unit);
        opcode2 = unit.write_queue_.front().data[1];
      });
      assert(unit.last_unconfirmed_command_.has_value());
      char text[64];
      std::snprintf(text, sizeof(text), "00:40:18:04:80:A1:00:%02X", opcode2);
      const auto ack = hm_ack ? registration_hm(text) : classic_reply(text);
      assert(ack.is_hm_wrapped() == hm_ack && unit.receive_data_frame(&ack));
      assert(!unit.last_unconfirmed_command_.has_value());
      unit.transmit();
      assert(unit.uart.writes.size() == 1);  // First attempt: nothing is re-sent.
    }
    // No ACK: the retry is the same HM frame.
    SendUnit unit;
    unit.set_hm_transmit_framing(true);
    const auto first = send_one_hm(unit, [&]() { queue(unit); });
    unit.last_unconfirmed_command_sent_ms_ = millis() - 5000;
    unit.transmit();
    assert(unit.uart.writes.size() == 2 && unit.uart.writes[1] == first);
  }
}

static void hm_query_checks() {
  // Status question: its ACK, in either framing, does not register the board.
  for (const bool hm_ack : {true, false}) {
    SendUnit unit;
    unit.set_hm_transmit_framing(true);
    unit.announce_ack_received_ = false;
    unit.announce_attempt_ = 6;  // Between two announce rounds.
    unit.announce_ms_ = unit.announce_round_ms_ = millis();
    const auto wire = send_one_hm(unit, [&]() { unit.send_ping(); });
    assert(wire == hex_bytes(WIRED_REMOTE_PAIRS[1].hm));
    const char *ack = "00:40:18:08:80:0C:84:03:00:00:48:00";
    const auto reply = hm_ack ? registration_hm(ack) : classic_reply(ack);
    assert(unit.receive_data_frame(&reply) && !unit.announce_ack_received_);
  }
  // Monitor codes, those only seen answered in classic included.
  for (const uint8_t id : {0x02, 0x06, 0x07, 0xCF, 0xE1, 0xE2, 0xED, 0xFB}) {
    for (const bool hm_reply : {true, false}) {
      SendUnit unit;
      unit.set_hm_transmit_framing(true);
      sensor::Sensor value;
      unit.add_polled_sensor(id, 1.0f, 60000, &value);
      const auto wire = send_one_hm(unit, [&]() { unit.send_sensor_query(id); });
      assert(wire.size() == 21 && wire[17] == id);
      const auto reply = hm_reply
                             ? hm_wire_frame(hm_wrap(hex_bytes("A0 00 1A 0D 00 08 00 00 40 00 EF 00 80 00 2C 00 45")))
                             : classic_reply("00 40 1A 07 80 EF 80 00 2C 00 45");
      assert(reply.is_hm_wrapped() == hm_reply);
      assert(unit.receive_data_frame(&reply));
      assert(!unit.sensor_query_outstanding_ && unit.last_sensor_query_id_ == 0xFF);
    }
  }
  // An E8 number, as a sensors: entry.
  for (const bool hm_reply : {true, false}) {
    SendUnit unit;
    unit.set_hm_transmit_framing(true);
    sensor::Sensor level;
    unit.add_polled_sensor(0x94, 1.0f, 0, &level, 0, ReadSource::E8);
    const auto wire = send_one_hm(unit, [&]() { unit.send_sensor_query(0x94, ReadSource::E8); });
    assert(wire == hex_bytes(WIRED_REMOTE_PAIRS[2].hm));
    const char *answer = "00:40:18:06:80:E8:00:01:00:05";
    const auto reply = hm_reply ? registration_hm(answer) : classic_reply(answer);
    assert(unit.receive_data_frame(&reply) && level.state == 5);
  }
  // The rest: sent once in HM, echo recognized.
  SendUnit unit;
  unit.set_hm_transmit_framing(true);
  unit.target_temperature = 21.0f;
  send_one_hm(unit, [&]() { unit.send_regular_remote_temperature_(); });
  send_one_hm(unit, [&]() { unit.send_read_block(0xE8, 0x0001, 0x009E); });
  unit.tcc_state.power = 1;
  unit.tcc_state.vent = 0;
  unit.tcc_state.mode = 1;
  unit.tcc_state.fan = 2;
  unit.tcc_state.target_temp = 21.0f;
  send_one_hm(unit, [&]() { unit.control_vent(true); });
}

static void hm_unconverted_checks() {
  SendUnit unit;
  unit.set_hm_transmit_framing(true);
  // The external sensor's report, never seen in HM.
  unit.send_remote_temp(21.5f);
  const auto report = unit.write_queue_.front();
  unit.transmit();
  assert(unit.uart.writes.back() == std::vector<uint8_t>(report.raw, report.raw + report.size()));
  // Raw frames go as written, HM or classic.
  for (const char *raw : {"A0:00:15:09:00:00:40:08:00:00:07:00:C2:F3:DC", "40:00:15:07:08:0C:81:00:00:48:00:9F"}) {
    unit.last_unconfirmed_command_.reset();
    assert(unit.send_raw_frame_from_text(raw));
    unit.transmit();
    assert(unit.uart.writes.back() == hex_bytes(raw));
  }
}

static void hm_transmit_checks() {
  hm_pair_checks();
  classic_session_checks();
  hm_tracked_command_checks();
  hm_query_checks();
  hm_unconverted_checks();
  std::cout << "HM transmit framing checks passed\n";
}
#endif
