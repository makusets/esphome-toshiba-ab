// monitor_scan's quiet_time and max_pause on the simulated bus. Included by
// test_estia_telemetry.cpp after test_watch_snapshot.h.
#pragma once

namespace bus_sim {

enum class Which { MONITOR, E8, OUTDOOR, MEMORY };

static void start(Board &board, Which which) {
  if (which == Which::MONITOR)
    board.start_monitor_scan();
  else if (which == Which::MEMORY)
    board.start_memory_scan(false, 0x0000, 0x0FFF);
  else
    board.start_e8_scan(which == Which::E8 ? ReadSource::E8 : ReadSource::OUTDOOR_E8);
}
static ReadSource source_of(Which which) {
  return which == Which::MONITOR ? ReadSource::MONITOR : which == Which::E8 ? ReadSource::E8 : ReadSource::OUTDOOR_E8;
}

static void scan_quiet_checks() {
  for (const Which which : {Which::MONITOR, Which::E8, Which::OUTDOOR}) {
    for (const uint32_t quiet : {250u, 500u}) {
      Board board;
      board.set_monitor_scan_range(0x00, 0x3F);
      board.set_monitor_scan_quiet_time(quiet);
      board.run(1000);
      start(board, which);
      while (board.scan_.active) board.step();
      assert(board.scan_.end == 1 && board.collisions == 0 && board.sensor_query_timeouts_ == 0);
      uint32_t least = UINT32_MAX, most = 0, previous = 0, closest = UINT32_MAX;
      for (const auto &s : board.sent) {
        if (!question_of(s.wire)) continue;
        least = std::min(least, s.quiet);
        if (s.quiet < 600) most = std::max(most, s.quiet);
        if (previous != 0) closest = std::min(closest, s.start - previous);
        previous = s.start;
      }
      // Quiet time, plus at random up to 50 ms, plus the loop interval; no 1 s spacing.
      assert(least >= quiet && most <= quiet + 50 + 2 * LOOP_MS && most >= least + 20 && closest < 900);
    }
  }
  // A late answer is not taken for the next monitor code.
  {
    Board board;
    board.set_monitor_scan_range(0x10, 0x14);
    board.set_monitor_scan_quiet_time(250);
    board.behaviour = [](const Question &q, unsigned) {
      Answer a;
      if (q.number == 0x11) a.delay = 6000;  // 1 s after it was given up
      return a;
    };
    board.start_monitor_scan();
    board.run(30000);
    assert(board.has("SCAN code=0x11 result=timeout"));
    assert(board.has("SCAN code=0x12 result=ok raw=0x0112 "));
    assert(board.has("SCAN done answered=4 a2=0 a3=0 timeout=1 other=0"));
  }
  std::cout << "Scan quiet time checks passed\n";
}

// 18 sensor questions a minute (a third each monitor, E8, outdoor) and 12
// watched numbers, with a scan running.
struct Loaded {
  Board board;
  std::unique_ptr<WatchSetup> watch;
  std::vector<std::vector<uint32_t>> answered;  // per sensor, when
  std::vector<std::string> states;
  std::vector<std::pair<uint32_t, uint32_t>> breaks;
  text_sensor::TextSensor progress;
  static std::vector<Question> watched() {
    return numbers(ReadSource::MONITOR, 0x50, 3) + numbers(ReadSource::E8, 0x90, 6) +
           numbers(ReadSource::OUTDOOR_E8, 0x1B, 3);
  }
  Loaded() {
    watch = std::make_unique<WatchSetup>(board, watched());
    flip(watch->sw, true);
    answered.resize(18);
    for (uint8_t i = 0; i < 18; ++i) {
      const ReadSource source = i % 3 == 0 ? ReadSource::MONITOR : i % 3 == 1 ? ReadSource::E8 : ReadSource::OUTDOOR_E8;
      board.sensor(source, 0x20 + i, 60000, 500 + i * 3300);
      auto *when = &answered[i];
      board.polled.back()->sensor->add_on_state_callback([when](float) { when->push_back(g_sim_ms); });
    }
    progress.add_on_state_callback([this](const std::string &s) { states.push_back(s); });
    board.set_monitor_scan_progress(&progress);
    board.set_monitor_scan_quiet_time(250);
    board.set_monitor_scan_max_pause(100000);
  }
  // One step, noting when breaks start and end.
  void step() {
    const bool was = board.scan_.paused;
    board.step();
    if (board.scan_.paused && !was) breaks.push_back({g_sim_ms - board.start_ms, 0});
    if (!board.scan_.paused && was) breaks.back().second = g_sim_ms - board.start_ms;
  }
  void run(uint32_t ms) {
    for (const uint32_t end = g_sim_ms + ms; int32_t(end - g_sim_ms) > 0;) step();
  }
};

// The questions of one scan: its source, and numbers no sensor or watch uses.
static void check_each_once(const Board &board, Which which, unsigned first, unsigned last) {
  for (unsigned n = first; n <= last; ++n) {
    bool other = n >= 0x20 && n < 0x32;
    for (const auto &q : Loaded::watched()) other = other || (q.source == source_of(which) && q.number == n);
    if (!other) assert(board.count(source_of(which), n) == 1);
  }
}

static void scan_pause_checks() {
  for (const uint32_t quiet : {250u, 0u})
  for (const Which which : {Which::MONITOR, Which::E8, Which::OUTDOOR}) {
    Loaded l;
    l.board.set_monitor_scan_quiet_time(quiet);
    l.run(200000);
    const uint32_t from = l.board.elapsed();
    start(l.board, which);
    while (l.board.scan_.active) l.step();
    const uint32_t took = l.board.elapsed() - from;
    l.run(200000);
    assert(l.board.scan_.end == 1 && l.board.sensor_query_timeouts_ == 0);
    assert(!l.breaks.empty() && l.board.collisions == 0);
    for (const auto &b : l.breaks) assert(b.second - b.first >= 60000 && b.second - b.first < 62000);
    assert(l.breaks[0].first - from >= 100000 && l.breaks[0].first - from < 103000);
    for (size_t i = 1; i < l.breaks.size(); ++i) {
      const uint32_t ran = l.breaks[i].first - l.breaks[i - 1].second;
      assert(ran >= 100000 && ran < 103000);
    }
    // In every break each sensor and each watched number is asked.
    for (const auto &b : l.breaks) {
      for (const auto &q : Loaded::watched()) {
        bool seen = false;
        for (const auto &a : l.board.asked())
          seen = seen || (a.q.source == q.source && a.q.number == q.number && a.at >= b.first && a.at <= b.second);
        assert(seen);
      }
      for (const auto &p : l.board.polled) {
        bool seen = false;
        for (const auto &a : l.board.asked())
          seen = seen || (a.q.source == p->q.source && a.q.number == p->q.number && a.at >= b.first && a.at <= b.second);
        assert(seen);
      }
    }
    // No sensor goes 3 minutes without an answer, before, during or after.
    uint32_t longest = 0;
    for (const auto &when : l.answered) {
      assert(!when.empty());
      for (size_t i = 1; i < when.size(); ++i) longest = std::max(longest, when[i] - when[i - 1]);
      assert(g_sim_ms - when.back() < 180000);
    }
    assert(longest < 180000);
    // Nothing of the scan lost or asked twice.
    check_each_once(l.board, which, 0x00, 0xFE);
    if (which == Which::MONITOR)
      assert(l.board.has("SCAN done answered=255 a2=0 a3=0 timeout=0 other=0"));
    else
      assert(l.board.has("asked 255, value 255, not available 0, busy 0, no answer 0, complete;"));
    const std::string name = which == Which::MONITOR ? "scan monitor" : which == Which::E8 ? "scan E8" : "scan outdoor E8";
    const std::string tag = which == Which::MONITOR ? "" : "[e8_scan] ";
    assert(l.board.lines(tag + name + ": waiting 60 s for normal polling") == l.breaks.size());
    size_t carried = 0;
    for (size_t pos = 0; (pos = l.board.log.find(tag + name + ": carrying on after 6", pos)) != std::string::npos; ++pos)
      ++carried;
    assert(carried == l.breaks.size());
    assert(std::count(l.states.begin(), l.states.end(), "waiting") == long(l.breaks.size()));
    std::cout << "With quiet_time " << quiet << " ms, max_pause 100s, 18 sensors and 12 watched: " << name << " " << took / 1000.0
              << " s, " << l.breaks.size() << " breaks, longest gap of a sensor " << longest / 1000.0 << " s"
              << std::endl;
  }
  // No break when fewer than 10 questions are left.
  for (const unsigned count : {9u, 10u}) {
    Board board;
    board.set_monitor_scan_range(0x00, 99 + count);
    board.set_monitor_scan_max_pause(100000);
    board.run(1000);
    board.start_monitor_scan();  // 1 s spacing: 100 questions take 100 s and a little
    while (board.scan_.active && board.scan_.code < 100) {
      board.scan_.running_ms = g_scan_clock_ms;  // not due before 100 codes are done
      board.step();
    }
    board.scan_.running_ms -= 100000;  // due now
    while (board.scan_.active) board.step();
    assert(board.scan_.end == 1);
    assert(board.has("waiting 60 s") == (count == 10));
  }
  std::cout << "Scan pause checks passed\n";
}

// Stop, a command, a fault code and setting mode during a break.
static void scan_pause_event_checks() {
  std::unique_ptr<MemoryUnit> unit;  // for the memory scan's reads
  const auto begin = [&unit](Loaded &l, Which which) {
    unit = std::make_unique<MemoryUnit>(l.board);
    unit->most = 2;
    l.run(5000);
    start(l.board, which);
    while (!l.board.scan_.paused) l.step();
    l.run(10000);
    assert(l.board.scan_.active);
  };
  for (const Which which : {Which::MONITOR, Which::E8, Which::MEMORY}) {
    // Stop: ends it, and polling goes on.
    {
      Loaded l;
      begin(l, which);
      l.board.stop_monitor_scan();
      assert(!l.board.scan_.active && !l.board.scan_.paused && l.board.scan_.end == 2);
      const size_t before = l.board.asked().size();
      l.run(120000);
      assert(l.board.asked().size() >= before + 50 && l.board.sensor_query_timeouts_ == 0);
    }
    // A command and the temperature report go out; the scan carries on.
    {
      Loaded l;
      l.board.set_always_report_temperature(true);
      begin(l, which);
      const size_t before = l.board.sent.size();
      auto call = l.board.make_call();
      call.set_target_temperature(24.0f);
      call.perform();
      l.board.send_regular_remote_temperature_();
      l.run(2000);
      size_t commands = 0, reports = 0;
      for (size_t i = before; i < l.board.sent.size(); ++i) {
        commands += l.board.sent[i].wire[2] == 0x11;
        reports += l.board.sent[i].wire[2] == 0x55;
      }
      assert(commands == 1 && reports >= 1 && l.board.scan_.paused);
      while (l.board.scan_.active) l.step();
      assert(l.board.scan_.end == 1);
    }
    // A fault code stops an E8 scan and not a monitor scan, as ever.
    {
      Loaded l;
      begin(l, which);
      l.board.hm_check_code_ = 0x43;
      l.run(500);
      assert(l.board.scan_.active == (which == Which::MONITOR));
      if (which != Which::MONITOR) assert(l.board.has("stopped: a fault code is showing;"));
    }
    // Setting mode stops either.
    {
      Loaded l;
      begin(l, which);
      l.board.set_setting_mode_guard(true);
      l.board.transmit(hex_bytes("A0 00 10 08 00 00 40 00 FE 00 61 00 10 FC"));
      l.run(500);
      assert(!l.board.scan_.active && l.board.scan_.end == 2 && std::string(l.board.scan_.abort_reason) == "setting mode");
    }
  }
  // Raw frames are held through a break, as in the rest of the scan.
  {
    Loaded l;
    begin(l, Which::E8);
    assert(!l.board.send_raw_frame_from_text("40:00:15:02:00:0D:5A"));
  }
  std::cout << "Scan pause event checks passed\n";
}

// The full scans' times with nothing else on the bus.
static void scan_time_checks() {
  for (const Which which : {Which::MONITOR, Which::E8, Which::OUTDOOR}) {
    Board board;
    board.set_monitor_scan_quiet_time(250);
    board.set_monitor_scan_max_pause(100000);
    board.run(1000);
    const uint32_t from = board.elapsed();
    start(board, which);
    while (board.scan_.active) board.step();
    assert(board.scan_.end == 1);
    const double seconds = (board.elapsed() - from) / 1000.0;
    std::cout << "Time: " << (which == Which::MONITOR ? "monitor" : which == Which::E8 ? "E8" : "outdoor E8")
              << " 00-FE, quiet_time 250ms, max_pause 100s: " << seconds << " s" << std::endl;
    // About 10 % above 205, 201 and 217 s.
    assert(seconds <= (which == Which::MONITOR ? 225 : which == Which::E8 ? 221 : 238));
  }
}

static void scan_pause_all_checks() {
  scan_quiet_checks();
  scan_pause_checks();
  scan_pause_event_checks();
  scan_time_checks();
}

}  // namespace bus_sim

namespace bus_sim {

static std::string raw_text(const std::vector<uint8_t> &bytes) {
  std::string out;
  char one[4];
  for (const uint8_t b : bytes) {
    std::snprintf(one, sizeof(one), out.empty() ? "%02X" : ":%02X", b);
    out += one;
  }
  return out;
}

// A DN read as YAML sends it (send_raw_frame); the simulated unit leaves it.
static std::vector<uint8_t> dn_question(uint8_t n) { return classic(0x40, 0x00, 0x15, {0x08, 0xDD, n}); }

static size_t written(const Board &board, const std::vector<uint8_t> &frame) {
  size_t n = 0;
  for (const auto &s : board.sent) n += s.wire == frame;
  return n;
}

static void dn_scan_checks() {
  const std::string started = "[e8_scan] start snapshot scan: heap 0 free, 0 largest block";
  const std::string waiting = "[e8_scan] snapshot every hour: waiting, raw frames are being sent; trying every minute";
  // 210 DN questions 2 s apart, with the hourly snapshot due in the middle.
  {
    Board board(0x00, 0x40);
    SnapshotSetup snapshot(board, SHORT_LIST);
    for (unsigned n = 0; n < 210; ++n)
      board.at(1000 + n * 2000, [&board, n]() { assert(board.send_raw_frame_from_text(raw_text(dn_question(n)))); });
    board.at(200000, [&snapshot]() { flip(snapshot.sw, true); });
    board.run(420000);
    for (unsigned n = 0; n < 210; ++n) assert(written(board, dn_question(n)) == 1);
    assert(board.lines(started) == 0 && board.lines(waiting) == 1 && !board.has("turn skipped"));
    // It starts within a minute of the last question, once 10 s have passed.
    board.run(71000);
    assert(board.lines(started) == 1 && board.lines(waiting) == 1);
    board.run(30000);
    assert(board.scan_.end == 1 && board.has(end_line(10, 10, 0, 0, 0, "complete")));
    // The next turn is an hour after that one.
    board.run(3400000);
    assert(board.lines(started) == 1);
    board.run(200000);
    assert(board.lines(started) == 2);
  }
  // A turn that falls due during a scan waits for it too.
  {
    Board board;
    SnapshotSetup snapshot(board, SHORT_LIST);
    board.start_e8_scan(ReadSource::E8);
    flip(snapshot.sw, true);
    board.run(200000);
    assert(board.scan_.active && board.lines(started) == 0);
    assert(board.lines("[e8_scan] snapshot every hour: waiting, a scan is running; trying every minute") == 1);
    board.run(300000);
    assert(board.lines(started) == 1);
  }
  // A DN question during a snapshot is dropped and says so; the board's own
  // announce does not hold a scan up.
  {
    Board board(0x00, 0x40);
    SnapshotSetup snapshot(board, SHORT_LIST);
    text_sensor::TextSensor progress;
    std::vector<std::string> states;
    progress.add_on_state_callback([&](const std::string &s) { states.push_back(s); });
    board.set_monitor_scan_progress(&progress);
    board.run(1000);
    board.remote_announce();
    board.start_snapshot();
    assert(board.scan_.active);
    board.run(1000);
    assert(!board.send_raw_frame_from_text(raw_text(dn_question(1))));
    assert(board.has("Raw frame dropped, a scan is running: " + raw_text(dn_question(1)) + "\n"));
    board.run(8000);
    assert(!board.scan_.active && board.scan_.end == 1 && written(board, dn_question(1)) == 0);
    // Within 10 s of it, a button press is refused: it may be a DN scan.
    for (const Which which : {Which::MONITOR, Which::E8}) {
      start(board, which);
      assert(!board.scan_.active && board.scan_.end == 3);
    }
    board.start_snapshot();
    assert(!board.scan_.active && board.has("snapshot scan not started: raw frame sent under 10 s ago\n"));
    assert(board.has("SCAN refused: raw frame sent under 10 s ago"));
    board.run(100);
    assert(states.back() == "refused: raw frame sent under 10 s ago");
    board.run(5000);
    board.start_snapshot();
    assert(board.scan_.active);
  }
  std::cout << "DN scan checks passed\n";
}

}  // namespace bus_sim
