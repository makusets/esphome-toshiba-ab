// memory_scan: the 0C reads on the simulated bus. Included by
// test_estia_telemetry.cpp after test_scan_pause.h; the simulated memory is in
// test_bus_sim.h.
#pragma once

namespace bus_sim {

static std::string memory_line(bool outdoor, uint16_t at, uint8_t bytes, const std::string &what) {
  char text[40];
  std::snprintf(text, sizeof(text), "[e8_scan] %s0C %04X size %02X ", outdoor ? "out " : "", at, 0x80 + bytes - 1);
  return text + what;
}
static std::string memory_value_line(const MemoryUnit &unit, bool outdoor, uint16_t at, uint8_t bytes) {
  std::string what = "value";
  char one[4];
  for (const uint8_t b : unit.bytes(outdoor, at, bytes)) {
    std::snprintf(one, sizeof(one), " %02X", b);
    what += one;
  }
  return memory_line(outdoor, at, bytes, what);
}

static void run_memory(Board &board, bool outdoor, uint16_t first, uint16_t last) {
  board.run(100);
  assert(board.start_memory_scan(outdoor, first, last));
  while (board.scan_.active) board.step();
}

// The scan's own reads, without the size check's.
static std::vector<MemoryRead> scan_reads(const MemoryUnit &unit, size_t check) {
  return {unit.reads.begin() + check, unit.reads.end()};
}

// Every address from first to last is read once, `size` bytes at a time, and
// logged with what it holds.
static void check_range(bool outdoor, uint16_t first, uint16_t last, uint8_t size = 16) {
  Board board;
  board.set_monitor_scan_quiet_time(250);
  MemoryUnit unit(board);
  unit.most = size;
  run_memory(board, outdoor, first, last);
  const uint32_t addresses = uint32_t(last) - first + 1, count = (addresses + size - 1) / size;
  // The size check: the start, then an end and the block per size tried.
  size_t tried = 1;
  for (const uint8_t n : {16, 8, 4}) {
    if (n == size) break;
    ++tried;
  }
  const size_t check = size == 2 ? 7 : 1 + 2 * tried;
  const auto reads = scan_reads(unit, check);
  assert(reads.size() == count && board.collisions == 0 && board.sensor_query_timeouts_ == 0);
  uint32_t at = first;
  for (const auto &r : reads) {
    const uint8_t n = std::min<uint32_t>(size, last - at + 1);
    assert(r.outdoor == outdoor && r.at == at && r.bytes == n);
    assert(board.lines(memory_value_line(unit, outdoor, at, n)) == 1);
    at += n;
  }
  assert(at == uint32_t(last) + 1);
  char end[160];
  std::snprintf(end, sizeof(end), "end scan %s0C: asked %u, value %u, not available 0, busy 0, no answer 0, complete;",
                outdoor ? "out " : "", unsigned(count), unsigned(count));
  assert(board.has(end) && board.scan_.end == 1);
}

static void memory_range_checks() {
  for (const bool outdoor : {false, true}) {
    check_range(outdoor, 0x0000, 0x00FF);
    check_range(outdoor, 0x0000, 0x0FFF);
    check_range(outdoor, 0x0042, 0x0049);  // inside one block
    check_range(outdoor, 0x0048, 0x0048);  // one address
    check_range(outdoor, 0x0000, 0x0021);  // not a multiple of the size
    check_range(outdoor, 0x0105, 0x0180, 8);
    check_range(outdoor, 0xFF00, 0xFFFF);
    check_range(outdoor, 0xFFF1, 0xFFFF);
    check_range(outdoor, 0xFFFF, 0xFFFF);
    check_range(outdoor, 0xFFF0, 0xFFFE, 2);
  }
  {
    Board board;
    MemoryUnit unit(board);
    text_sensor::TextSensor progress;
    std::vector<std::string> states;
    progress.add_on_state_callback([&](const std::string &s) { states.push_back(s); });
    board.set_monitor_scan_progress(&progress);
    board.run(100);
    assert(!board.start_memory_scan(false, 0x0100, 0x00FF));
    assert(!board.scan_.active && board.has("scan 0C not started: start is above end\n"));
    board.run(100);
    assert(states.back() == "refused: start is above end");
    assert(board.start_memory_scan(true, 0x0000, 0x005F));
    assert(board.has("[e8_scan] start scan out 0C: 0000 to 005F, about "));
    assert(!board.start_memory_scan(false, 0, 1) && board.has("scan 0C not started: a scan is already running\n"));
    while (board.scan_.active) board.step();
    board.run(100);
    assert(states.front() == "refused: start is above end" && states.back() == "done: 6 answered");
    assert(std::find(states.begin(), states.end(), "out 0C 0020/005F") != states.end());
    assert(states[1].rfind("out 0C about ", 0) == 0);
    assert(board.lines("[e8_scan] out 0C size check: 16 bytes ok") == 1);
  }
  std::cout << "Memory range checks passed\n";
}

static void memory_size_checks() {
  for (const bool outdoor : {false, true})
    for (const uint8_t most : {32, 24, 16, 8, 4, 2})
      for (const auto longer : {MemoryUnit::REFUSE, MemoryUnit::SHORT, MemoryUnit::WRONG, MemoryUnit::SILENT}) {
        Board board;
        board.set_monitor_scan_quiet_time(250);
        MemoryUnit unit(board);
        unit.most = most;
        unit.longer = longer;
        run_memory(board, outdoor, 0x0200, 0x022F);
        const uint8_t size = std::min<uint8_t>(most, 16);
        const std::string prefix = outdoor ? "[e8_scan] out " : "[e8_scan] ";
        assert(board.has(prefix + (size == 2 ? "0C size check: using 2 bytes, about "
                                             : "0C size check: " + std::to_string(size) + " bytes ok")));
        assert(board.scan_.end == 1 && board.scan_.memory_size == size);
        assert(board.scan_.answered == (0x30 + size - 1) / size && board.scan_.timeouts == 0);
        assert(unit.reads.back().bytes <= size);
        assert(board.lines(memory_value_line(unit, outdoor, 0x0200, size)) == 1);
      }
  // The size is not remembered for the next scan.
  {
    Board board;
    MemoryUnit unit(board);
    unit.most = 8;
    run_memory(board, false, 0x0000, 0x003F);
    assert(board.scan_.memory_size == 8);
    unit.most = 16;
    run_memory(board, false, 0x0000, 0x003F);
    assert(board.scan_.memory_size == 16);
  }
  // Not even the first two bytes: 2 at a time.
  {
    Board board;
    MemoryUnit unit(board);
    unit.special = [&](const MemoryRead &r, unsigned) { return r.at == 0x0040 && r.bytes == 2; };
    run_memory(board, false, 0x0000, 0x0007);
    assert(board.scan_.memory_size == 2 && board.scan_.answered == 4 && board.scan_.end == 1);
  }
  std::cout << "Memory size checks passed\n";
}

static void memory_answer_checks() {
  // 16 bytes a read from 0100: lost once and twice, late, busy once and twice,
  // refused, another address's answer first, and the wired remote's.
  for (const bool outdoor : {false, true})
    for (const uint32_t quiet : {250u, 0u}) {
      Board board;
      board.set_monitor_scan_quiet_time(quiet);
      MemoryUnit unit(board);
      unit.most = 16;
      unit.special = [&](const MemoryRead &r, unsigned n) {
        const auto other = [&](uint16_t at, uint8_t bytes, uint8_t to) {
          board.transmit(memory_answer_frame(r.outdoor, at, std::vector<uint8_t>(bytes, 0x77), to), 60);
        };
        switch (r.at) {
          case 0x0110: return n == 1;                                             // lost once
          case 0x0120: return true;                                               // lost
          case 0x0130: if (n == 2) unit.answer(r, 60); return true;               // the first's answer, late
          case 0x0140: if (n == 1) unit.refuse(r, 0xA3); return n == 1;           // busy once
          case 0x0150: unit.refuse(r, 0xA3); return true;                         // busy
          case 0x0160: unit.refuse(r, 0xA2); return true;                         // refused
          case 0x0170: other(0x0180, 16, board.board_address); return false;      // another address first
          case 0x0180: other(0x0180, 8, board.board_address); return false;       // another length first
          case 0x0190: other(0x0190, 16, 0x42); return false;                     // the wired remote's first
          case 0x01A0: other(0x01A0, 16, 0x42); return true;                      // only the wired remote's
          case 0x01B0: if (n == 2) unit.refuse(r, 0xA2, 60); return true;         // the first's refusal, late
          default: return false;
        }
      };
      run_memory(board, outdoor, 0x0100, 0x01CF);
      assert(board.scan_.end == 1 && !board.has("77 77"));
      const auto value = [&](uint16_t at) { return board.lines(memory_value_line(unit, outdoor, at, 16)); };
      for (const uint16_t at : {0x0100, 0x0110, 0x0130, 0x0140, 0x0170, 0x0180, 0x0190, 0x01C0}) assert(value(at) == 1);
      assert(board.lines(memory_line(outdoor, 0x0120, 16, "no answer")) == 1);
      assert(board.lines(memory_line(outdoor, 0x0150, 16, "busy")) == 1);
      assert(board.lines(memory_line(outdoor, 0x0160, 16, "not available")) == 1);
      assert(board.lines(memory_line(outdoor, 0x01A0, 16, "no answer")) == 1);
      // The late refusal of 01B0 counts for its own retry and no other address.
      assert(board.lines(memory_line(outdoor, 0x01B0, 16, "not available")) == 1);
      assert(board.has("asked 13, value 8, not available 2, busy 1, no answer 2, complete;"));
      const auto times = [&](uint16_t at) { return unit.times[{outdoor * 65536 + at, 16}]; };
      for (const uint16_t at : {0x0110, 0x0120, 0x0130, 0x0140, 0x0150, 0x01A0, 0x01B0}) assert(times(at) == 2);
      for (const uint16_t at : {0x0100, 0x0160, 0x0170, 0x0180, 0x0190, 0x01C0}) assert(times(at) == 1);
    }
  // 256 refused addresses in a row end it; 255 don't.
  for (const uint32_t refused : {255u, 256u, 257u}) {
    Board board;
    board.set_monitor_scan_quiet_time(250);
    MemoryUnit unit(board);
    unit.most = 2;
    unit.refused = [refused](uint32_t at) { return at >= 0x1000 && at < 0x1000 + refused; };
    // From one below, so that 255 and 257 are possible with 2-byte reads.
    run_memory(board, false, 0x1000, refused == 255 ? 0x10FE : 0x1200);
    if (refused == 255) {
      assert(board.scan_.end == 1 && board.has("asked 128, value 0, not available 128, busy 0, no answer 0, complete;"));
    } else {
      assert(board.scan_.end == 2 && board.has("stopped: 256 addresses in a row not available;"));
      assert(unit.reads.back().at == 0x10FE && board.scan_.a2 == 128);
    }
  }
  // 254 refused, an answer, then refused again: the row starts over.
  {
    Board board;
    board.set_monitor_scan_quiet_time(250);
    MemoryUnit unit(board);
    unit.most = 2;
    unit.refused = [](uint32_t at) { return at >= 0x1000 && at < 0x1200 && at != 0x10FE; };
    run_memory(board, false, 0x1000, 0x11FD);
    assert(board.scan_.end == 1 && board.scan_.a2 == 254 && board.scan_.answered == 1);
  }
  // A block of zeros is data.
  {
    Board board;
    board.set_monitor_scan_quiet_time(250);
    MemoryUnit unit(board);
    unit.content = [](bool, uint32_t at) { return uint8_t(at >= 0x0100 && at < 0x0400 ? 0 : at * 7 + 5); };
    run_memory(board, false, 0x0000, 0x04FF);
    assert(board.scan_.end == 1 && board.scan_.answered == 80);
    assert(board.lines(memory_value_line(unit, false, 0x0200, 16)) == 1);
  }
  // Five reads in a row without an answer end it.
  for (const unsigned silent : {4u, 5u}) {
    Board board;
    board.set_monitor_scan_quiet_time(250);
    MemoryUnit unit(board);
    unit.special = [silent](const MemoryRead &r, unsigned) {
      return r.bytes == 16 && r.at >= 0x0100 && r.at < 0x0100 + silent * 16;
    };
    run_memory(board, false, 0x0100, 0x01FF);
    if (silent == 5)
      assert(board.scan_.end == 2 && board.has("stopped: no answer 5 times in a row;") && board.scan_.timeouts == 5);
    else
      assert(board.scan_.end == 1 && board.scan_.timeouts == 4 && board.scan_.answered == 12);
  }
  std::cout << "Memory answer checks passed\n";
}

// The messages of the protocol notes, byte for byte, the questions through the
// board's own conversion to HM.
static void memory_wire_checks() {
  for (const bool outdoor : {false, true}) {
    Board board;
    board.set_hm_transmit_framing(true);
    board.run(100);
    board.scan_.memory_check = ToshibaAbClimate::MEMORY_SCANNING;
    board.scan_.source = outdoor ? ReadSource::OUTDOOR_E8 : ReadSource::E8;
    board.scan_.memory_at = outdoor ? 0x0000 : 0x0048;
    board.scan_.memory_want = 2;
    board.send_memory_query_();
    board.run(2000);
    assert(!board.sent.empty());
    const auto sent = board.sent.back().wire;
    if (outdoor) {
      assert(sent == hex_bytes("A0 00 17 10 00 00 41 08 00 00 80 00 EF 00 0C 81 00 00 00 00 4C FE"));
    } else {
      const auto classic_question = hex_bytes("41 00 15 07 08 0C 81 00 00 48 00 9E");
      DataFrame d{};
      std::memcpy(d.raw, classic_question.data(), classic_question.size());
      assert(sent == board.hm_wire_from_classic_(d));
    }
  }
  // Classic, as the notes have them.
  struct Case {
    bool outdoor;
    uint16_t at;
    uint8_t bytes;
    const char *wire;
  };
  for (const Case &c : {Case{false, 0x0048, 2, "41 00 15 07 08 0C 81 00 00 48 00 9E"},
                        Case{false, 0x0040, 16, "41 00 15 07 08 0C 8F 00 00 40 00 98"},
                        Case{false, 0x0140, 16, "41 00 15 07 08 0C 8F 00 01 40 00 99"},
                        Case{true, 0x0000, 2, "41 00 17 0A 08 80 EF 00 0C 81 00 00 00 00 B6"}}) {
    Board board;
    board.run(100);
    board.scan_.source = c.outdoor ? ReadSource::OUTDOOR_E8 : ReadSource::E8;
    board.scan_.memory_at = c.at;
    board.scan_.memory_want = c.bytes;
    board.send_memory_query_();
    board.run(2000);
    assert(board.sent.back().wire == hex_bytes(c.wire));
  }
  // The real answers: 84 03 at indoor 0048, E2 02 at outdoor 0000.
  for (const bool outdoor : {false, true}) {
    Board board;
    board.run(100);
    board.on_other = [&](const std::vector<uint8_t> &w) {
      const auto r = memory_read_of(w);
      if (!r) return;
      // Only the scan's own read of the real address is answered for real.
      board.transmit(hex_bytes(outdoor ? "A0 00 1A 11 00 08 00 00 41 00 EF 00 80 00 0C E2 02 00 00 00 00 B1 2F"
                                       : "00 41 18 08 80 0C 84 03 00 00 48 00 12"),
                     ANSWER_DELAY_MS);
    };
    // The size check's own reads are not these addresses: skip it.
    assert(board.start_memory_scan(outdoor, outdoor ? 0x0000 : 0x0048, outdoor ? 0x0001 : 0x0049));
    board.scan_.memory_check = ToshibaAbClimate::MEMORY_SCANNING;
    board.scan_.memory_size = 2;
    board.memory_load_();
    board.run(5000);
    assert(board.scan_.end == 1);
    assert(board.lines(outdoor ? "[e8_scan] out 0C 0000 size 81 value E2 02" : "[e8_scan] 0C 0048 size 81 value 84 03")
           == 1);
  }
  std::cout << "Memory message checks passed\n";
}

static void memory_pause_checks() {
  for (const bool outdoor : {false, true}) {
    Loaded l;
    MemoryUnit unit(l.board);
    unit.most = 2;
    l.run(200000);
    assert(l.board.start_memory_scan(outdoor, 0x0000, 0x0FFF));
    while (l.board.scan_.active) l.step();
    l.run(100000);
    assert(l.board.scan_.end == 1 && l.breaks.size() > 5 && l.board.sensor_query_timeouts_ == 0);
    uint32_t longest = 0;
    for (const auto &when : l.answered)
      for (size_t i = 1; i < when.size(); ++i) longest = std::max(longest, when[i] - when[i - 1]);
    assert(longest < 180000);
    // Each address once.
    std::map<uint16_t, unsigned> seen;
    for (size_t i = 7; i < unit.reads.size(); ++i) ++seen[unit.reads[i].at];
    assert(seen.size() == 2048 && unit.reads.size() == 2048 + 7);
    assert(l.board.has("asked 2048, value 2048, not available 0, busy 0, no answer 0, complete;"));
    std::cout << (outdoor ? "Outdoor" : "Indoor") << " memory with breaks: " << l.breaks.size()
              << " breaks, longest gap of a sensor " << longest / 1000.0 << " s" << std::endl;
  }
  std::cout << "Memory pause checks passed\n";
}

static void memory_time_checks() {
  struct Case {
    bool outdoor;
    uint16_t last;
    uint8_t size;
    double limit;  // s, about 10 % above what it takes
  };
  const Case cases[] = {
      {false, 0x00FF, 16, 13.4}, {false, 0x00FF, 2, 91}, {false, 0x0FFF, 16, 267}, {false, 0x0FFF, 2, 2198},
      {true, 0x00FF, 16, 13.5},  {true, 0x00FF, 2, 92},  {true, 0x0FFF, 16, 268},  {true, 0x0FFF, 2, 2204},
  };
  for (const auto &c : cases) {
    Board board;
    board.set_monitor_scan_quiet_time(250);
    board.set_monitor_scan_max_pause(100000);
    MemoryUnit unit(board);
    unit.most = c.size;
    board.run(1000);
    const uint32_t from = board.elapsed();
    assert(board.start_memory_scan(c.outdoor, 0, c.last));
    while (board.scan_.active) board.step();
    assert(board.scan_.end == 1);
    const double seconds = (board.elapsed() - from) / 1000.0;
    const size_t at = board.log.find(c.size == 2 ? "using 2 bytes, about " : ", about ");
    std::cout << "Time: " << (c.outdoor ? "outdoor" : "indoor") << " memory 0000-" << (c.last == 0xFF ? "00FF" : "0FFF")
              << " at " << int(c.size) << " bytes: " << seconds << " s (said"
              << board.log.substr(board.log.find("about ", at) + 5, 6) << ")" << std::endl;
    assert(seconds <= c.limit);
  }
}

// Whatever a unit could give or does with a long read, none over 16 bytes is
// asked, the size check's included.
static void memory_limit_checks() {
  for (const bool outdoor : {false, true})
    for (const uint8_t most : {2, 8, 16, 32, 64})
      for (const auto longer : {MemoryUnit::REFUSE, MemoryUnit::SHORT, MemoryUnit::WRONG, MemoryUnit::SILENT}) {
        Board board;
        board.set_monitor_scan_quiet_time(250);
        MemoryUnit unit(board);
        unit.most = most;
        unit.longer = longer;
        run_memory(board, outdoor, 0x0000, 0x00FF);
        assert(board.scan_.end == 1 && !unit.reads.empty());
        for (const auto &r : unit.reads) assert(r.bytes <= 16);
      }
  std::cout << "Memory read limit checks passed\n";
}

// What a full scan run from YAML needs: did it start, is one running, and how
// the last one ended.
static void scan_result_checks() {
  Board board;
  MemoryUnit unit(board);
  SnapshotSetup snapshot(board, SHORT_LIST);
  const auto is = [&](ScanEnd end, const std::string &why = "") {
    assert(board.scan_end() == end && board.scan_end_reason() == why && board.scan_running() == (end == ScanEnd::RUNNING));
  };
  board.run(1000);
  is(ScanEnd::NONE);
  board.set_monitor_scan_range(0, 3);
  for (int which = 0; which < 5; ++which) {
    const auto begin = [&]() {
      return which == 0   ? board.start_monitor_scan()
             : which == 1 ? board.start_e8_scan(ReadSource::E8)
             : which == 2 ? board.start_e8_scan(ReadSource::OUTDOOR_E8)
             : which == 3 ? board.start_memory_scan(false, 0, 0x3F)
                          : board.start_snapshot();
    };
    assert(begin());
    is(ScanEnd::RUNNING);
    // A second start is refused and leaves the running one's state.
    assert(!begin());
    is(ScanEnd::RUNNING);
    while (board.scan_running()) board.step();
    is(ScanEnd::COMPLETE);
    assert(begin());
    board.run(1000);
    board.stop_monitor_scan();
    is(ScanEnd::STOPPED);
    board.run(5000);
    board.set_read_only(true);
    assert(!begin());
    is(ScanEnd::REFUSED, "read-only mode is on");
    board.set_read_only(false);
    board.run(5000);
    assert(begin());
    board.run(1000);
    board.set_read_only(true);
    board.run(100);
    is(ScanEnd::ENDED_EARLY, "read-only mode");
    board.set_read_only(false);
    board.run(5000);
  }
  assert(!board.start_memory_scan(false, 2, 1));
  is(ScanEnd::REFUSED, "start is above end");
  std::cout << "Scan result checks passed\n";
}

static void memory_checks() {
  scan_result_checks();
  memory_wire_checks();
  memory_range_checks();
  memory_size_checks();
  memory_limit_checks();
  memory_answer_checks();
  memory_pause_checks();
  memory_time_checks();
}

}  // namespace bus_sim
