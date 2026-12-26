// Function switches, the night operation re-send and the setpoint limit
// correction during scans. Included by test_estia_telemetry.cpp after
// test_memory_scan.h.
#pragma once

namespace bus_sim {

enum class Send { SWITCH, NIGHT, LIMIT };
enum class During { MONITOR, SNAPSHOT, MEMORY, BREAK };

// The board with a night operation switch and a 25 °C heating limit.
struct Commands {
  Board board;
  ToshibaAbFunctionSwitch night{&board, 0};
  Commands() {
    board.set_function_switch(0, &night);
    board.set_night_operation_resend_interval(3600000);
    board.set_setpoint_limits(NAN, NAN, NAN, 25.0f);
    board.set_enforce_setpoint_limits_on_status(true);
  }
  // Makes one of the three due, the way it comes about, and queued.
  void cause(Send what) {
    if (what == Send::SWITCH) {
      board.write_function(0, true);
    } else if (what == Send::NIGHT) {
      board.function_on_[0] = board.function_known_[0] = true;
      board.night_on_ms_ = g_sim_ms - 3600000;
    } else {
      board.tcc_state.power = 1;
      board.tcc_state.mode = MODE_HEAT;
      board.tcc_state.target_temp = 28.0f;  // as another remote set it, over 10 s ago
      board.limits_seen_ = true;
      board.limits_seen_power_ = 1;
      board.limits_seen_mode_ = MODE_HEAT;
      board.limits_seen_target_ = 28.0f;
      board.limits_seen_ms_ = g_sim_ms - 10000;
    }
    // The timer's turn right away: the question is whether it is queued now.
    board.functions_tick_(g_sim_ms);
    board.limits_tick_(g_sim_ms);
  }
  static uint8_t opcode2(Send what) { return what == Send::LIMIT ? 0x4C : 0x54; }
  size_t sent(Send what) const {
    size_t n = 0;
    for (const auto &s : board.sent) n += s.wire[2] == 0x11 && s.wire[5] == opcode2(what);
    return n;
  }
  // One step, with the component's 1 s timer.
  void step() {
    board.step();
    if ((g_sim_ms - board.start_ms) % 1000 == 0) {
      board.functions_tick_(g_sim_ms);
      board.limits_tick_(g_sim_ms);
      // The unit's status then shows the corrected setpoint.
      if (board.tcc_state.target_temp == 28.0f && sent(Send::LIMIT) != 0) board.tcc_state.target_temp = 25.0f;
    }
  }
  void run(uint32_t ms) {
    for (const uint32_t end = g_sim_ms + ms; int32_t(end - g_sim_ms) > 0;) step();
  }
};

// `slow`: the unit takes 2 s over the scan's answers, so the ACK arrives while
// a question is out.
static void command_during(Send what, During during, bool slow) {
  Commands c;
  Board &board = c.board;
  MemoryUnit unit(board);
  const auto list = numbers(ReadSource::MONITOR, 0x0E, 4) + numbers(ReadSource::E8, 0x90, 8) +
                    numbers(ReadSource::OUTDOOR_E8, 0x05, 8);
  SnapshotSetup snapshot(board, list, 250);
  board.set_monitor_scan_quiet_time(250);
  if (slow) {
    board.behaviour = [](const Question &, unsigned) {
      Answer a;
      a.delay = 2000;
      return a;
    };
    unit.special = [&unit](const MemoryRead &r, unsigned) {
      unit.answer(r, 2000);
      return true;
    };
  }
  board.run(1000);
  if (during == During::MONITOR || during == During::BREAK) {
    board.set_monitor_scan_range(0x00, during == During::BREAK ? 0xFE : 0x1F);
    if (during == During::BREAK) board.set_monitor_scan_max_pause(60000);
    board.start_monitor_scan();
  } else if (during == During::SNAPSHOT) {
    board.start_snapshot();
  } else {
    assert(board.start_memory_scan(false, 0x0000, 0x01FF));
  }
  c.run(5000);
  if (during == During::BREAK)
    while (!board.scan_.paused) c.step();
  // With slow answers: while one is out.
  if (slow && during != During::BREAK)
    while (!board.scan_.awaiting) c.step();
  assert(board.scan_.active && c.sent(what) == 0);
  const size_t before = board.sent.size();
  c.cause(what);
  while (c.sent(what) == 0 && board.scan_.active) c.step();
  // It goes while the scan runs, ahead of the next question.
  assert(c.sent(what) == 1 && board.scan_.active);
  for (size_t i = before; i < board.sent.size() && board.sent[i].wire[2] != 0x11; ++i)
    assert(!question_of(board.sent[i].wire) && !memory_read_of(board.sent[i].wire));
  while (board.scan_.active) c.step();
  c.run(10000);
  // Sent once and acknowledged.
  assert(c.sent(what) == 1 && !board.last_unconfirmed_command_.has_value() && board.collisions == 0);
  if (what != Send::LIMIT) assert(board.function_confirmed_known_[0] && board.function_confirmed_on_[0]);
  // Every answer of the scan under its own number.
  assert(board.scan_.end == 1);
  if (during == During::MONITOR || during == During::BREAK) {
    const unsigned last = during == During::BREAK ? 0xFE : 0x1F;
    for (unsigned n = 0; n <= last; ++n) {
      char line[64];
      std::snprintf(line, sizeof(line), "SCAN code=0x%02X result=ok raw=0x01%02X ", n, n);
      assert(board.has(line));
    }
  } else if (during == During::SNAPSHOT) {
    for (const auto &q : list) assert(board.lines(value_line(q)) == 1);
    assert(board.has(end_line(20, 20, 0, 0, 0, "complete")));
  } else {
    for (uint16_t at = 0; at < 0x0200; at += 32) assert(board.lines(memory_value_line(unit, false, at, 32)) == 1);
    assert(board.has("end scan 0C: asked 16, value 16, not available 0, busy 0, no answer 0, complete;"));
  }
}

static void scan_command_checks() {
  for (const Send what : {Send::SWITCH, Send::NIGHT, Send::LIMIT})
    for (const During during : {During::MONITOR, During::SNAPSHOT, During::MEMORY, During::BREAK})
      for (const bool slow : {false, true}) command_during(what, during, slow);
  // Setting mode and read-only still refuse all three.
  for (const bool read_only : {false, true})
    for (const Send what : {Send::SWITCH, Send::NIGHT, Send::LIMIT}) {
      Commands c;
      c.board.run(1000);
      c.board.start_e8_scan(ReadSource::E8);
      c.run(3000);
      if (read_only) {
        c.board.set_read_only(true);
      } else {
        c.board.set_setting_mode_guard(true);
        c.board.transmit(hex_bytes("A0 00 10 08 00 00 40 00 FE 00 61 00 10 FC"));
      }
      c.run(500);
      c.cause(what);
      c.run(5000);
      assert(c.sent(what) == 0);
    }
  std::cout << "Commands during scans checks passed\n";
}

}  // namespace bus_sim
