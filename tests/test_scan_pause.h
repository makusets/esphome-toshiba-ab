// monitor_scan's quiet_time and max_pause on the simulated bus. Included by
// test_estia_telemetry.cpp after test_watch_snapshot.h.
#pragma once

namespace bus_sim {

enum class Which { MONITOR, E8, OUTDOOR };

static void start(Board &board, Which which) {
  if (which == Which::MONITOR)
    board.start_monitor_scan();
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
  const auto begin = [](Loaded &l, Which which) {
    l.run(5000);
    start(l.board, which);
    while (!l.board.scan_.paused) l.step();
    l.run(10000);
    assert(l.board.scan_.active);
  };
  for (const Which which : {Which::MONITOR, Which::E8}) {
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
    std::cout << "Time: " << (which == Which::MONITOR ? "monitor" : which == Which::E8 ? "E8" : "outdoor E8")
              << " 00-FE, quiet_time 250ms, max_pause 100s: " << (board.elapsed() - from) / 1000.0 << " s" << std::endl;
  }
}

static void scan_pause_all_checks() {
  scan_quiet_checks();
  scan_pause_checks();
  scan_pause_event_checks();
  scan_time_checks();
}

}  // namespace bus_sim
