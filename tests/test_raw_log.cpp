// Build with ESPHome's generated host headers; see tests/README.md.
#include "components/toshiba_ab/toshiba_ab.h"
#include <algorithm>
#include <cassert>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

// The raw-log hooks exist only in VERBOSE builds; see tests/README.md.
static_assert(TOSHIBA_AB_RAW_LOG, "build with -DESPHOME_LOG_LEVEL=6");

namespace esphome {
static uint32_t now_ms = 0;
uint32_t millis() { return now_ms; }
// Other VERBOSE log lines are not under test; discard them.
void esp_log_printf_(int, const char *, int, const char *, ...) {}
void esp_log_str_(int, const char *, int, const char *) {}  // ESPHome 2026.12, for a line with no format
}  // namespace esphome

using esphome::toshiba_ab::DataFrameReader;
using esphome::toshiba_ab::format_raw_log_line;
using esphome::toshiba_ab::FrameFormat;
using esphome::toshiba_ab::RAW_LOG_LINE_SIZE;
using esphome::toshiba_ab::RawCrc;
using esphome::toshiba_ab::RawLogEvent;
using esphome::toshiba_ab::RawLogQueue;
using Bytes = std::vector<uint8_t>;

static const Bytes AH_58{0xA0, 0x00, 0x58, 0x21, 0x00, 0x08, 0x00, 0x00, 0xFE, 0x00, 0x81, 0x35, 0x44,
                         0x00, 0x00, 0x6A, 0x72, 0xE9, 0x00, 0x55, 0x55, 0x40, 0x00, 0x00, 0x00, 0x76,
                         0x6E, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x53, 0xB1};
static const char AH_58_HEX[] =
    "A0 00 58 21 00 08 00 00 FE 00 81 35 44 00 00 6A 72 E9 00 55 55 40 00 00 00 76 6E 55 00 00 00 00 00 01 00 00 00 "
    "53 B1";
static const Bytes AH_PING{0xA0, 0x00, 0x10, 0x07, 0x00, 0x08, 0x00, 0x00, 0xFE, 0x00, 0x8A, 0x75, 0x05};

// Logger line prefix "[V][tcc_link.raw:NNNN]: " plus colour codes, and the
// default logger tx_buffer_size.
static constexpr size_t LOGGER_OVERHEAD = 40;
static constexpr size_t LOGGER_TX_BUFFER_SIZE = 512;

static std::string format(const RawLogEvent &event, uint32_t gap, size_t size = RAW_LOG_LINE_SIZE) {
  std::vector<char> out(size + 1, '#');
  const size_t len = format_raw_log_line(out.data(), size, event, gap);
  assert(len < size || size == 0);
  if (size > 0) {
    assert(out[len] == '\0');
    assert(std::strlen(out.data()) == len);
  }
  assert(out[size] == '#');  // Never writes past out_size.
  return size > 0 ? std::string(out.data()) : std::string();
}

static RawLogEvent event(FrameFormat fmt, const Bytes &bytes, RawCrc crc = RawCrc::NA, const char *reason = nullptr,
                         bool tx = false) {
  RawLogQueue queue;
  assert(queue.record(fmt, tx, reason, crc, 0, nullptr, 0, bytes.data(), bytes.size()));
  return *queue.front();
}

static size_t count_of(const std::string &s, const std::string &needle) {
  size_t n = 0;
  for (size_t pos = s.find(needle); pos != std::string::npos; pos = s.find(needle, pos + needle.size()))
    ++n;
  return n;
}

// Drain the reader's queue into formatted lines, as flush_raw_log_() does.
static std::vector<std::string> drain(DataFrameReader &reader) {
  std::vector<std::string> lines;
  auto &queue = *reader.raw_queue();
  while (const RawLogEvent *e = queue.front()) {
    lines.push_back(format(*e, 0));
    queue.pop();
  }
  return lines;
}

static RawLogQueue test_queue;

static DataFrameReader logged_reader(FrameFormat format) {
  DataFrameReader reader;
  reader.set_frame_format(format);
  test_queue.clear();
  reader.set_raw_queue(&test_queue);
  return reader;
}

static unsigned feed(DataFrameReader &reader, const Bytes &bytes) {
  unsigned completed = 0;
  for (uint8_t b : bytes) {
    if (reader.put(b)) {
      ++completed;
      reader.reset(false);
    }
  }
  return completed;
}

int main() {
  // ── Formatter ──
  assert(format(event(FrameFormat::HM, AH_58, RawCrc::OK), 812) ==
         std::string("RX hm     n=39 crc=ok  gap=812ms ") + AH_58_HEX);
  assert(format(event(FrameFormat::NORMAL, {0x00, 0xFE, 0x10, 0x02, 0x80, 0x8A, 0xE6}, RawCrc::BAD), 5) ==
         "RX normal n=7 crc=bad gap=5ms 00 FE 10 02 80 8A E6");
  assert(format(event(FrameFormat::HM, {0x00, 0x40, 0x1A}), 0) == "RX hm     n=3 crc=n/a gap=0ms 00 40 1A");
  RawLogEvent echo = event(FrameFormat::NORMAL, {0x40, 0x00, 0x11}, RawCrc::OK);
  echo.echo = true;
  assert(format(echo, 61) == "RX normal n=3 crc=ok  echo gap=61ms 40 00 11");
  assert(format(event(FrameFormat::HM, {0x05}, RawCrc::NA, "idle"), 230) == "RX hm     discard(idle) n=1 gap=230ms 05");
  assert(format(event(FrameFormat::HM, {}, RawCrc::NA, "idle"), 230) == "RX hm     discard(idle) n=0 gap=230ms");
  const Bytes tx{0x40, 0x03, 0x17, 0x08, 0x08, 0x80, 0xEF, 0x00, 0x2C, 0x08, 0x00, 0x02, 0x1D};
  assert(format(event(FrameFormat::NORMAL, tx, RawCrc::NA, nullptr, true), 640) ==
         "TX normal n=13 gap=640ms 40 03 17 08 08 80 EF 00 2C 08 00 02 1D");

  // All 40 kept bytes fit in the line buffer even with the longest headers,
  // and the line fits the logger's default buffer.
  const Bytes forty(RawLogEvent::MAX_BYTES, 0xAB);
  RawLogEvent worst = event(FrameFormat::NORMAL, forty, RawCrc::BAD);
  worst.echo = true;
  worst.total = 131;  // Largest wire frame; only 40 bytes are kept.
  std::string line = format(worst, 4294967295u);
  assert(count_of(line, " AB") == 40);
  assert(line.find(" ..+91") != std::string::npos);
  RawLogEvent worst_discard = event(FrameFormat::NORMAL, forty, RawCrc::NA, "overrun");
  worst_discard.total = 131;
  line = format(worst_discard, 4294967295u);
  assert(count_of(line, " AB") == 40);
  assert(line.find(" ..+91") != std::string::npos);
  assert(line.size() + LOGGER_OVERHEAD < LOGGER_TX_BUFFER_SIZE);

  // Tiny buffers stay NUL-terminated and in bounds.
  const RawLogEvent full = event(FrameFormat::HM, AH_58, RawCrc::OK);
  assert(format(full, 1, 0).empty());
  assert(format(full, 1, 1).empty());
  assert(format(full, 1, 12) == "RX hm     n");
  assert(format(full, 1, 48).rfind(" ..+") != std::string::npos);

  // ── Queue ──
  {
    RawLogQueue queue;
    const Bytes one{0x01};
    // Frames larger than MAX_BYTES keep the count and the first bytes.
    const Bytes big(100, 0x22);
    assert(queue.record(FrameFormat::HM, false, nullptr, RawCrc::OK, 1, nullptr, 0, big.data(), big.size()));
    assert(queue.front()->total == 100 && queue.front()->stored == RawLogEvent::MAX_BYTES);
    // Consecutive discards with the same reason merge; others do not.
    for (int i = 0; i < 50; ++i)
      assert(queue.record(FrameFormat::HM, false, "source", RawCrc::NA, 2, nullptr, 0, one.data(), 1));
    assert(queue.record(FrameFormat::HM, true, nullptr, RawCrc::NA, 3, nullptr, 0, one.data(), 1));
    assert(queue.record(FrameFormat::HM, false, "header", RawCrc::NA, 4, nullptr, 0, one.data(), 1));
    assert(queue.count == RawLogQueue::CAPACITY);
    // Full: new events are counted, not stored, and nothing is overwritten...
    assert(!queue.record(FrameFormat::HM, false, nullptr, RawCrc::OK, 5, nullptr, 0, one.data(), 1));
    assert(!queue.record(FrameFormat::HM, false, "idle", RawCrc::NA, 6, nullptr, 0, one.data(), 1));
    assert(queue.dropped == 2);
    // ...but a discard matching the last entry still merges into it.
    assert(queue.record(FrameFormat::HM, false, "header", RawCrc::NA, 7, nullptr, 0, one.data(), 1));
    std::vector<std::string> lines;
    while (const RawLogEvent *e = queue.front()) {
      lines.push_back(format(*e, 0));
      queue.pop();
    }
    assert(lines.size() == 4);
    assert(lines[0].find("RX hm     n=100 crc=ok ") == 0 && lines[0].find(" ..+60") != std::string::npos);
    assert(lines[1].find("RX hm     discard(source) n=50 ") == 0 && lines[1].find(" ..+10") != std::string::npos);
    assert(lines[2] == "TX hm     n=1 gap=0ms 01");
    assert(lines[3] == "RX hm     discard(header) n=2 gap=0ms 01 01");
    assert(queue.front() == nullptr);
    // Space frees up after popping.
    assert(queue.record(FrameFormat::HM, false, nullptr, RawCrc::OK, 8, nullptr, 0, one.data(), 1));
  }

  // ── Through the reader: wire bytes before canonicalisation ──
  {
    auto reader = logged_reader(FrameFormat::HM);
    esphome::now_ms = 1234;
    assert(feed(reader, AH_58) == 1);
    assert(reader.raw_queue()->front()->ms == 1234);
    const auto lines = drain(reader);
    assert(lines.size() == 1);
    assert(lines[0] == std::string("RX hm     n=39 crc=ok  gap=0ms ") + AH_58_HEX);
    assert(reader.frame.raw[0] != 0xA0);  // The processed frame is still canonicalised.
    esphome::now_ms = 0;
  }
  {
    auto reader = logged_reader(FrameFormat::HM);
    Bytes bad = AH_58;
    bad[19] ^= 0x01;
    assert(feed(reader, bad) == 1);
    const auto lines = drain(reader);
    assert(lines.size() == 1 && lines[0].find("n=39 crc=bad") != std::string::npos);
  }
  {
    // Out-of-range bytes (merged), an equal-address header, a classic frame on
    // the HM bus (XOR checked) and an idle discard of a partial frame.
    auto reader = logged_reader(FrameFormat::HM);
    const Bytes stream{0xC9, 0xC9, 0x40, 0x40, 0xFE, 0x10, 0x02, 0x80, 0x8A, 0xA6};
    assert(feed(reader, stream) == 1);
    auto lines = drain(reader);
    feed(reader, Bytes(AH_PING.begin(), AH_PING.end() - 1));
    reader.report_pending_discard("idle");
    const auto idle = drain(reader);
    lines.insert(lines.end(), idle.begin(), idle.end());
    assert(lines.size() == 4);
    assert(lines[0] == "RX hm     discard(source) n=2 gap=0ms C9 C9");
    assert(lines[1] == "RX hm     discard(header) n=1 gap=0ms 40");
    assert(lines[2] == "RX hm     n=7 crc=ok  gap=0ms 40 FE 10 02 80 8A A6");
    assert(lines[3] == "RX hm     discard(idle) n=12 gap=0ms A0 00 10 07 00 08 00 00 FE 00 8A 75");
  }
  {
    // A classic frame with a bad XOR on the HM bus is reported as such.
    auto reader = logged_reader(FrameFormat::HM);
    assert(feed(reader, {0x40, 0xFE, 0x10, 0x02, 0x80, 0x8A, 0xE7}) == 1);
    const auto lines = drain(reader);
    assert(lines.size() == 1 && lines[0] == "RX hm     n=7 crc=bad gap=0ms 40 FE 10 02 80 8A E7");
  }
  {
    auto reader = logged_reader(FrameFormat::HM);
    feed(reader, {0x00, 0xFE, 0x10, 0x01});
    const auto lines = drain(reader);
    assert(lines.size() == 1 && lines[0] == "RX hm     discard(length) n=4 gap=0ms 00 FE 10 01");
  }
  {
    // Echo marking applies to the frame just completed, and not to an older
    // frame when the new one was dropped from a full queue.
    auto reader = logged_reader(FrameFormat::NORMAL);
    const Bytes ping{0x00, 0xFE, 0x10, 0x02, 0x80, 0x8A, 0xE6};
    assert(feed(reader, ping) == 1);
    reader.mark_raw_echo();
    auto lines = drain(reader);
    assert(lines.size() == 1 && lines[0] == "RX normal n=7 crc=ok  echo gap=0ms 00 FE 10 02 80 8A E6");
    for (unsigned i = 0; i < RawLogQueue::CAPACITY; ++i)
      assert(feed(reader, ping) == 1);
    assert(feed(reader, ping) == 1);  // Dropped: queue full.
    assert(reader.raw_queue()->dropped == 1);
    reader.mark_raw_echo();
    lines = drain(reader);
    assert(lines.size() == RawLogQueue::CAPACITY);
    for (const auto &l : lines)
      assert(l.find(" echo") == std::string::npos);
  }
  {
    // A0 strips the A0 00 prefix from its buffer; the log restores it.
    auto reader = logged_reader(FrameFormat::A0);
    assert(feed(reader, Bytes{0x55}) == 0);
    assert(feed(reader, AH_PING) == 1);
    const auto lines = drain(reader);
    assert(lines.size() == 2);
    assert(lines[0] == "RX a0     discard(sync) n=1 gap=0ms 55");
    assert(lines[1] == "RX a0     n=13 crc=ok  gap=0ms A0 00 10 07 00 08 00 00 FE 00 8A 75 05");
  }
  for (auto format : {FrameFormat::TU2C, FrameFormat::ESTIA}) {
    // TU2C strips F0 F0 and the trailing A0; the log restores them.
    auto reader = logged_reader(format);
    const Bytes tu2c{0xF0, 0xF0, 0x0A, 0x90, 0xFF, 0xFF, 0x00, 0x3A, 0xD2, 0xA0};
    assert(feed(reader, tu2c) == 1);
    Bytes corrupt = tu2c;
    corrupt[8] ^= 1;
    assert(feed(reader, corrupt) == 1);
    Bytes no_end = tu2c;
    no_end.back() = 0x00;
    assert(feed(reader, no_end) == 0);
    const auto lines = drain(reader);
    const std::string name = format == FrameFormat::TU2C ? "tu2c " : "estia";
    assert(lines.size() == 3);
    assert(lines[0] == "RX " + name + "  n=10 crc=ok  gap=0ms F0 F0 0A 90 FF FF 00 3A D2 A0");
    assert(lines[1] == "RX " + name + "  n=10 crc=bad gap=0ms F0 F0 0A 90 FF FF 00 3A D3 A0");
    assert(lines[2] == "RX " + name + "  discard(end) n=10 gap=0ms F0 F0 0A 90 FF FF 00 3A D2 00");
  }

  // Disabled (the default, no queue attached): nothing is recorded.
  {
    DataFrameReader plain;
    plain.set_frame_format(FrameFormat::HM);
    test_queue.clear();
    assert(plain.raw_queue() == nullptr);
    assert(feed(plain, AH_58) == 1);
    assert(test_queue.front() == nullptr && test_queue.dropped == 0);
  }

  std::cout << "Raw frame log checks passed\n";
}
