// A board on a simulated bus, in simulated time: millis() and random_uint32() are
// replaced (the runner links with --wrap), bytes take their time at 2400 baud, the board's
// own writes block and echo, and the unit answers what it is asked. Included by
// test_estia_telemetry.cpp after test_e8_reads.h.
#pragma once

static bool g_sim_on = false;  // simulated time: millis(), millis_64() (the scheduler's)
static uint32_t g_sim_ms = 0;
extern "C" uint32_t __real__ZN7esphome6millisEv();
extern "C" uint32_t __wrap__ZN7esphome6millisEv() { return g_sim_on ? g_sim_ms : __real__ZN7esphome6millisEv(); }
extern "C" uint64_t __real__ZN7esphome9millis_64Ev();
extern "C" uint64_t __wrap__ZN7esphome9millis_64Ev() { return g_sim_on ? g_sim_ms : __real__ZN7esphome9millis_64Ev(); }
// random_uint32() too: the scans' send jitter and the scheduler's first delays.
// Seeded once per process with a fixed value, so a run can be repeated;
// SIM_SEED overrides it. The checks don't depend on the value.
static uint32_t g_sim_seed = 0x2545F491;
static uint32_t g_sim_random = 0;
static char g_sim_seed_line[64];
// A failed assert: say which seed, then die as before. Only async-signal-safe calls.
extern "C" void print_sim_seed(int signal_number) {
  const ssize_t written = write(2, g_sim_seed_line, strlen(g_sim_seed_line));
  (void) written;
  signal(signal_number, SIG_DFL);
  raise(signal_number);
}
static void setup_sim_seed() {
  if (const char *text = getenv("SIM_SEED")) {
    char *end = nullptr;
    g_sim_seed = static_cast<uint32_t>(strtoul(text, &end, 0));
    // xorshift never leaves zero.
    if (end == text || *end != '\0' || g_sim_seed == 0) {
      std::cerr << "SIM_SEED must be a number other than 0, got \"" << text << "\"" << std::endl;
      std::exit(2);
    }
  }
  g_sim_random = g_sim_seed;  // one sequence through the whole run
  snprintf(g_sim_seed_line, sizeof(g_sim_seed_line), "Simulator seed: SIM_SEED=0x%08X\n", g_sim_seed);
  signal(SIGABRT, print_sim_seed);
  signal(SIGSEGV, print_sim_seed);
}
extern "C" uint32_t __real__ZN7esphome13random_uint32Ev();
extern "C" uint32_t __wrap__ZN7esphome13random_uint32Ev() {
  if (!g_sim_on) return __real__ZN7esphome13random_uint32Ev();
  g_sim_random ^= g_sim_random << 13;  // xorshift32
  g_sim_random ^= g_sim_random >> 17;
  g_sim_random ^= g_sim_random << 5;
  return g_sim_random;
}

namespace bus_sim {

constexpr uint32_t BYTE_US = 4583;       // 11 bits at 2400 baud
constexpr uint32_t LOOP_MS = 16;         // ESPHome's loop interval
constexpr uint32_t ANSWER_DELAY_MS = 120;

struct Clock {
  Clock() {
    g_sim_on = true;
    g_sim_ms = 10000000;
    g_scan_clock_ms = g_sim_ms;
  }
  ~Clock() { g_sim_on = false; }
};

struct Question {
  ReadSource source;
  uint8_t number;
};

struct Answer {
  enum Kind { VALUE, A2, A3, NONE };
  Kind kind{VALUE};
  std::vector<uint8_t> value;
  uint32_t delay{ANSWER_DELAY_MS};
};

// A different value for every number of every source, so a mix-up shows.
static std::vector<uint8_t> value_of(const Question &q) {
  if (q.source == ReadSource::MONITOR)
    return {0x01, q.number};
  if (q.source == ReadSource::E8)
    return {uint8_t(q.number ^ 0x5A)};
  return {0xAB, q.number};
}

static std::vector<uint8_t> classic(uint8_t src, uint8_t dst, uint8_t opcode, const std::vector<uint8_t> &data) {
  std::vector<uint8_t> f{src, dst, opcode, uint8_t(data.size())};
  f.insert(f.end(), data.begin(), data.end());
  uint8_t x = 0;
  for (const uint8_t b : f) x ^= b;
  f.push_back(x);
  return f;
}

static std::vector<uint8_t> answer_frame(uint8_t unit, uint8_t to, const Question &q, const Answer &a) {
  const uint8_t status = a.kind == Answer::A2 ? 0xA2 : 0xA3;
  std::vector<uint8_t> d;
  if (q.source == ReadSource::E8) {
    if (a.kind == Answer::VALUE)
      d = {0x80, 0xE8, 0x00, 0x01, 0x00};
    else
      d = {0x80, status, 0x00, 0xE8};
  } else {
    d = {0x80, 0xEF, 0x80, 0x00};
    if (a.kind != Answer::VALUE)
      d.insert(d.end(), {status, 0x00, uint8_t(q.source == ReadSource::MONITOR ? 0x2C : 0xE8)});
    else if (q.source == ReadSource::MONITOR)
      d.push_back(0x2C);
    else
      d.insert(d.end(), {0xE8, 0x00, 0x00, 0x00});
  }
  if (a.kind == Answer::VALUE)
    d.insert(d.end(), a.value.begin(), a.value.end());
  return classic(unit, to, q.source == ReadSource::E8 ? 0x18 : 0x1A, d);
}

// The question in a classic-layout frame a remote sent, if it is one.
static std::optional<Question> question_of(const std::vector<uint8_t> &w) {
  if (w.size() < 6)
    return {};
  if (w[2] == 0x17 && w[3] == 8 && w[8] == 0x2C)
    return Question{ReadSource::MONITOR, w[11]};
  if (w[2] == 0x17 && w[3] == 9 && w[8] == 0xE8)
    return Question{ReadSource::OUTDOOR_E8, w[12]};
  if (w[2] == 0x15 && w[3] == 6 && w[5] == 0xE8 && w[7] == 0x01)
    return Question{ReadSource::E8, w[9]};
  return {};
}

struct Uart : RecordingUart {
  std::function<void(const std::vector<uint8_t> &)> on_write;
  void write_array(const uint8_t *data, size_t len) override {
    RecordingUart::write_array(data, len);
    if (on_write) on_write(this->writes.back());
  }
};

struct Sent {
  uint32_t start, end;
  uint32_t quiet;  // since the last byte on the bus
  std::vector<uint8_t> wire;
};

struct Board : Clock, TestEstia {
  Uart uart;
  uint8_t unit_address, board_address;
  uint32_t start_ms;
  std::multimap<uint64_t, uint8_t> wire;  // bytes on their way, by arrival in µs
  uint32_t last_byte_ms{0};               // the last byte that was on the bus
  std::multimap<uint32_t, std::function<void()>> events;
  std::vector<Sent> sent;  // everything the board wrote
  std::string log;         // captured scan, snapshot and watch lines
  std::function<Answer(const Question &, unsigned attempt)> behaviour;
  std::map<std::pair<int, int>, unsigned> attempts;
  std::function<void(const std::vector<uint8_t> &)> on_other;  // any other frame the board sent
  bool pings{true};
  bool echo{true};
  bool scheduled{false};  // setup()'s timers, run by ESPHome's scheduler, not by step()
  size_t deepest_queue{0};
  unsigned collisions{0};
  struct Polled {
    Question q;
    uint32_t interval, next;
    std::unique_ptr<sensor::Sensor> sensor;
    std::vector<float> values;
  };
  std::vector<std::unique_ptr<Polled>> polled;

  explicit Board(uint8_t unit = 0x00, uint8_t remote = 0x41, FrameFormat format = FrameFormat::HM)
      : unit_address(unit), board_address(remote) {
    set_uart_parent(&uart);
    set_frame_format(format);
    set_master_address(unit);
    set_remote_address(remote);
    set_autonomous(false);
    boot_millis_ = g_sim_ms - 3600000u;
    announce_ack_received_ = true;
    master_address_confirmed_ = true;
    read_only_ = false;
    can_read_packet = true;
    set_restore_power_after_setting_mode(false);
    set_monitor_temperature_unit(uint8_t(MonitorUnit::FAHRENHEIT));
    mode = climate::CLIMATE_MODE_HEAT;
    target_temperature = 18.0f;
    current_temperature = 23.5f;
    start_ms = g_sim_ms;
    g_scan_log_capture = &log;
    uart.on_write = [this](const std::vector<uint8_t> &w) { this->written(w); };
  }
  ~Board() { g_scan_log_capture = nullptr; }

  uint32_t elapsed() const { return g_sim_ms - start_ms; }
  // Through the real setup(), then registered and past the listen window like
  // any other Board. step() leaves the ticking to the scheduler.
  void start_scheduled() {
    scheduled = true;
    setup();
    boot_millis_ = g_sim_ms - 3600000u;
    announce_ack_received_ = true;
    mode = climate::CLIMATE_MODE_HEAT;  // whatever setup() restored
    target_temperature = 18.0f;
  }
  void booting() {
    boot_millis_ = g_sim_ms;
    announce_ack_received_ = false;
  }

  // Another participant's frame, starting after `delay` ms. Participants don't
  // talk over each other: it takes the first gap from then on that it fits in.
  void transmit(const std::vector<uint8_t> &frame, uint32_t delay = 0) {
    uint64_t begin = uint64_t(g_sim_ms + delay) * 1000;
    for (;;) {
      // Strictly later than 20 ms back, so each turn moves on.
      const auto next = begin > 20000 ? wire.upper_bound(begin - 20000) : wire.begin();
      if (next == wire.end() || next->first > begin + frame.size() * BYTE_US + 20000) break;
      begin = next->first + 20000;
    }
    for (size_t i = 0; i < frame.size(); ++i) wire.insert({begin + (i + 1) * BYTE_US, frame[i]});
  }
  void trickle_us(const std::vector<uint8_t> &frame, uint64_t begin, uint32_t gap) {
    for (size_t i = 0; i < frame.size(); ++i) wire.insert({begin + (i + 1) * gap, frame[i]});
  }
  // The same bytes `gap_ms` apart.
  void trickle(const std::vector<uint8_t> &frame, uint32_t delay, uint32_t gap_ms) {
    for (size_t i = 0; i < frame.size(); ++i) wire.insert({uint64_t(g_sim_ms + delay + i * gap_ms) * 1000, frame[i]});
  }
  void at(uint32_t ms, std::function<void()> f) { events.insert({start_ms + ms, std::move(f)}); }

  void written(const std::vector<uint8_t> &w) {
    const uint32_t begin = g_sim_ms;
    const uint32_t quiet = begin - last_byte_ms;
    // Something was still coming in when the board began to write.
    if (!wire.empty() && wire.begin()->first < uint64_t(begin) * 1000 + 2 * BYTE_US) ++collisions;
    if (echo) trickle_us(w, uint64_t(begin) * 1000, BYTE_US);
    g_sim_ms += (w.size() * BYTE_US + 999) / 1000;
    g_scan_clock_ms = g_sim_ms;
    sent.push_back({begin, g_sim_ms, quiet, w});
    if (const auto q = question_of(w)) {
      const unsigned attempt = ++attempts[{int(q->source), q->number}];
      Answer a = behaviour ? behaviour(*q, attempt) : Answer{};
      if (a.kind == Answer::NONE) return;
      if (a.kind == Answer::VALUE && a.value.empty()) a.value = value_of(*q);
      transmit(answer_frame(unit_address, board_address, *q, a), a.delay);
    } else if (w[2] == 0x55) {
      transmit(classic(unit_address, board_address, 0x18, {0x80, 0xA1, 0x00, 0x55}), ANSWER_DELAY_MS);
    } else if (w[2] == 0x11) {
      transmit(classic(unit_address, board_address, 0x18, {0x80, 0xA1, 0x00, w[5]}), ANSWER_DELAY_MS);
    } else if (on_other) {
      on_other(w);
    }
  }

  void sensor(ReadSource source, uint8_t number, uint32_t interval, uint32_t first) {
    auto p = std::make_unique<Polled>();
    p->q = {source, number};
    p->interval = interval;
    p->next = start_ms + first;
    p->sensor = std::make_unique<sensor::Sensor>();
    Polled *raw = p.get();
    p->sensor->add_on_state_callback([raw](float v) { raw->values.push_back(v); });
    add_polled_sensor(number, 1.0f, 0, p->sensor.get(), uint8_t(MonitorScale::RAW), source, 0, 0);
    polled.push_back(std::move(p));
  }

  void run(uint32_t ms) {
    for (const uint32_t end = g_sim_ms + ms; int32_t(end - g_sim_ms) > 0;) step();
  }
  void step() {
    ++g_sim_ms;
    g_scan_clock_ms = g_sim_ms;
    const uint32_t t = g_sim_ms - start_ms;
    while (!events.empty() && int32_t(g_sim_ms - events.begin()->first) >= 0) {
      const auto f = events.begin()->second;
      events.erase(events.begin());
      f();
    }
    if (!scheduled) {
      if (t % 1000 == 0) sensor_query_timeout_tick_();
      if (t % 2000 == 0) registration_tick_();
      if (t % 30000 == 10000) send_regular_remote_temperature_();
    }
    for (auto &p : polled) {
      if (int32_t(g_sim_ms - p->next) >= 0) {
        enqueue_sensor_query_(p->q.number, p->q.source);
        p->next += p->interval;
      }
    }
    while (!wire.empty() && wire.begin()->first <= uint64_t(g_sim_ms) * 1000) {
      uart.rx.push_back(wire.begin()->second);
      last_byte_ms = uint32_t(wire.begin()->first / 1000);
      wire.erase(wire.begin());
    }
    if (t % LOOP_MS == 0) {
      if (scheduled) App.scheduler.call(millis());
      loop();
    }
    // After loop(): if the board started to send in this millisecond, the ping waits.
    if (pings && t % 5000 == 0) transmit(classic(unit_address, 0xFE, 0x10, {0x80, 0x8A}));
    deepest_queue = std::max<size_t>(deepest_queue, pending_count_);
  }

  // The questions the board sent, with when.
  struct Asked {
    uint32_t at;
    Question q;
  };
  std::vector<Asked> asked() const {
    std::vector<Asked> out;
    for (const auto &s : sent)
      if (const auto q = question_of(s.wire)) out.push_back({s.start - start_ms, *q});
    return out;
  }
  size_t count(ReadSource source, uint8_t number) const {
    size_t n = 0;
    for (const auto &a : asked()) n += a.q.source == source && a.q.number == number;
    return n;
  }
  size_t lines(const std::string &text) const {
    size_t n = 0;
    for (size_t pos = 0; (pos = log.find(text + "\n", pos)) != std::string::npos; ++pos) ++n;
    return n;
  }
  bool has(const std::string &text) const { return log.find(text) != std::string::npos; }
};

// Questions queued while the board is not yet registered stay queued.
static void first_question_checks() {
  for (const bool acknowledged : {true, false}) {
    for (const auto format : {FrameFormat::HM, FrameFormat::NORMAL}) {
      Board board(0x00, 0x40, format);
      board.booting();
      const Question questions[] = {{ReadSource::MONITOR, 0x02}, {ReadSource::E8, 0x94},
                                    {ReadSource::MONITOR, 0x68}, {ReadSource::OUTDOOR_E8, 0x47}};
      for (const auto &q : questions) board.sensor(q.source, q.number, 1000000, 15000);
      const uint32_t registered = acknowledged ? 45000 : 80000;
      if (acknowledged)
        board.at(45000, [&]() { board.transmit(classic(0x00, 0x40, 0x18, {0x80, 0x0D})); });
      board.run(100000);
      assert(board.announce_ack_received_ == acknowledged);
      const auto asked = board.asked();
      assert(asked.size() == 4 && board.sensor_query_timeouts_ == 0 && board.pending_count_ == 0);
      assert(asked.front().at >= registered && asked.front().at < registered + 3000);
      for (const auto &q : questions) assert(board.count(q.source, q.number) == 1);
      for (const auto &p : board.polled) assert(p->values.size() == 1);
    }
  }
  std::cout << "First question checks passed\n";
}

// ---- the unit's memory (0C) --------------------------------------------------

struct MemoryRead {
  bool outdoor;
  uint16_t at;
  uint8_t bytes;
  uint32_t when;
};

// A read the board sent, in the classic layout it keeps.
static std::optional<MemoryRead> memory_read_of(const std::vector<uint8_t> &w) {
  if (w.size() == 12 && w[2] == 0x15 && w[3] == 7 && w[5] == 0x0C && w[7] == 0 && w[10] == 0)
    return MemoryRead{false, uint16_t(w[8] << 8 | w[9]), uint8_t(w[6] - 0x7F), 0};
  if (w.size() == 15 && w[2] == 0x17 && w[3] == 10 && w[8] == 0x0C && w[10] == 0 && w[13] == 0)
    return MemoryRead{true, uint16_t(w[11] << 8 | w[12]), uint8_t(w[9] - 0x7F), 0};
  return {};
}

// A unit's frame in HM, from the data its classic form carries.
static std::vector<uint8_t> hm_from_unit(uint8_t unit, uint8_t to, uint8_t opcode, const std::vector<uint8_t> &data) {
  std::vector<uint8_t> f{0xA0, 0x00, opcode, 0, 0x00, uint8_t(data[0] >> 4), unit, uint8_t(data[0] & 0x0F), to, 0x00};
  for (size_t i = 1; i < data.size(); ++i) {
    f.push_back(data[i]);
    if (opcode == 0x1A && i == 1) f.push_back(0x00);
  }
  f[3] = uint8_t(f.size() - 4);
  uint16_t x = 0xFFFF;  // CRC-16/MCRF4XX
  for (const uint8_t b : f) {
    x ^= b;
    for (int i = 0; i < 8; ++i) x = (x & 1) ? (x >> 1) ^ 0x8408 : x >> 1;
  }
  f.push_back(x >> 8);
  f.push_back(x & 0xFF);
  return f;
}

static std::vector<uint8_t> memory_answer_frame(bool outdoor, uint16_t at, const std::vector<uint8_t> &bytes,
                                                uint8_t to, uint8_t refusal = 0) {
  std::vector<uint8_t> d = outdoor ? std::vector<uint8_t>{0x80, 0xEF, 0x80, 0x00} : std::vector<uint8_t>{0x80};
  if (refusal != 0) {
    d.insert(d.end(), {refusal, 0x00, 0x0C});
  } else {
    d.push_back(0x0C);
    d.insert(d.end(), bytes.begin(), bytes.end());
    d.insert(d.end(), {0x00, uint8_t(at >> 8), uint8_t(at & 0xFF), 0x00});
  }
  return hm_from_unit(0x00, to, outdoor ? 0x1A : 0x18, d);
}

struct MemoryUnit {
  enum Longer { REFUSE, SHORT, WRONG, SILENT };
  Board &board;
  uint8_t most{16};  // bytes it gives in one read
  Longer longer{REFUSE};
  std::function<uint8_t(bool, uint32_t)> content = [](bool outdoor, uint32_t at) {
    return uint8_t(at * 7 + (at >> 8) * 3 + (outdoor ? 0x91 : 0x05));
  };
  std::function<bool(uint32_t)> refused;  // a read that starts there is refused
  // Instead of the usual answer to a read, on its nth time: true when done.
  std::function<bool(const MemoryRead &, unsigned)> special;
  std::vector<MemoryRead> reads;
  std::map<std::pair<int, int>, unsigned> times;

  explicit MemoryUnit(Board &b) : board(b) {
    b.on_other = [this](const std::vector<uint8_t> &w) { this->heard(w); };
  }
  std::vector<uint8_t> bytes(bool outdoor, uint16_t at, uint8_t n) const {
    std::vector<uint8_t> out;
    for (uint32_t i = 0; i < n; ++i) out.push_back(content(outdoor, at + i));
    return out;
  }
  void answer(const MemoryRead &r, uint32_t delay = ANSWER_DELAY_MS) {
    board.transmit(memory_answer_frame(r.outdoor, r.at, bytes(r.outdoor, r.at, r.bytes), board.board_address), delay);
  }
  void refuse(const MemoryRead &r, uint8_t how, uint32_t delay = ANSWER_DELAY_MS) {
    board.transmit(memory_answer_frame(r.outdoor, r.at, {}, board.board_address, how), delay);
  }
  void heard(const std::vector<uint8_t> &w) {
    auto r = memory_read_of(w);
    if (!r) return;
    r->when = g_sim_ms - board.start_ms;
    reads.push_back(*r);
    const unsigned n = ++times[{r->outdoor * 65536 + r->at, r->bytes}];
    if (special && special(*r, n)) return;
    if (refused && refused(r->at)) return refuse(*r, 0xA2);
    if (r->bytes <= most) return answer(*r);
    auto data = bytes(r->outdoor, r->at, r->bytes);
    if (longer == REFUSE) return refuse(*r, 0xA2);
    if (longer == SILENT) return;
    if (longer == SHORT)
      data.resize(most);
    else
      std::fill(data.begin() + most, data.end(), 0xEE);
    board.transmit(memory_answer_frame(r->outdoor, r->at, data, board.board_address), ANSWER_DELAY_MS);
  }
};

}  // namespace bus_sim
