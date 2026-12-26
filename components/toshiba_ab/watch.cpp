// The log lines of single reads (the recorder's format), and watch: numbers
// asked through the read queue while a switch is on, whose answers go only to
// the log. Watched numbers are kept as bytes: no sensor and no back-off record.
#include "toshiba_ab.h"
#include "esphome/core/log.h"

#ifdef TOSHIBA_AB_READ_LINES

#include <cstdio>

namespace esphome {
namespace toshiba_ab {

#ifdef TOSHIBA_AB_SCAN_TEST_CLOCK
std::string *g_scan_log_capture = nullptr;
#endif

// One line for one answer: "E8 90 value F0", "out E8 1B value 00 00 14 EC",
// "mon E1 value 00 14", "E8 84 not available". Kept out of line, so the buffer
// is on the stack only while a line is written.
__attribute__((noinline)) void log_read_line(const char *tag, ReadSource source, uint16_t number, ReadStatus status,
                                             const uint8_t *bytes, uint8_t len) {
  const char *kind = source == ReadSource::E8 ? "E8" : source == ReadSource::OUTDOOR_E8 ? "out E8" : "mon";
  const char *what = status == ReadStatus::VALUE           ? "value"
                     : status == ReadStatus::NOT_AVAILABLE ? "not available"
                     : status == ReadStatus::BUSY          ? "busy"
                                                           : "no answer";
  char hex[DATA_MAX_SIZE * 3 + 1];
  size_t n = 0;
  if (status == ReadStatus::VALUE) {
    for (uint8_t i = 0; i < len && i < DATA_MAX_SIZE; i++)
      n += snprintf(hex + n, sizeof(hex) - n, " %02X", bytes[i]);
  }
  hex[n] = '\0';
  ESP_LOGI(tag, "%s %02X %s%s", kind, number, what, hex);
#ifdef TOSHIBA_AB_SCAN_TEST_CLOCK
  if (g_scan_log_capture != nullptr) {
    char line[DATA_MAX_SIZE * 3 + 40];
    snprintf(line, sizeof(line), "[%s] %s %02X %s%s\n", tag, kind, number, what, hex);
    g_scan_log_capture->append(line);
  }
#endif
}

#ifdef USE_TOSHIBA_AB_WATCH

static const char *const WATCH_TAG = "e8_watch";

// From loop(). The numbers take turns, spread evenly over the interval.
__attribute__((noinline)) void ToshibaAbClimate::watch_tick_(uint32_t now) {
  const bool on = this->watch_switch_ != nullptr && this->watch_switch_->state && !this->read_only_;
  if (!on) {
    if (this->watch_on_) {
      for (auto &w : this->watched_) w.due = false;
      this->watch_on_ = false;
    }
    return;
  }
  if (!this->watch_on_) {
    this->watch_on_ = true;
    this->watch_index_ = 0;
    this->watch_next_ms_ = now;
  }
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  if (this->scan_holds_queue_()) {  // the queue is paused: carry on where it stopped
    this->watch_next_ms_ = now;
    return;
  }
#endif
  const FrameFormat format = this->data_reader.frame_format();
  if (this->watched_.empty() || (format != FrameFormat::NORMAL && format != FrameFormat::HM) ||
      static_cast<int32_t>(now - this->watch_next_ms_) < 0)
    return;
  Watched &w = this->watched_[this->watch_index_];
  // Already waiting (a sensors: entry, say): that one question answers both.
  w.due = this->push_sensor_query_(w.number, w.source) || this->query_waiting_(w.number, w.source);
  this->watch_index_ = (this->watch_index_ + 1) % this->watched_.size();
  const uint32_t slot = this->watch_interval_ms_ / this->watched_.size();
  this->watch_next_ms_ += slot;
  if (static_cast<int32_t>(now - this->watch_next_ms_) >= 0)
    this->watch_next_ms_ = now + slot;  // fell behind: no burst to catch up
}

// An answer (or the lack of one) to a question: logged if a watch turn is
// waiting for it.
void ToshibaAbClimate::watch_answer_(ReadSource source, uint8_t number, ReadStatus status, const uint8_t *bytes,
                                     uint8_t len) {
  for (auto &w : this->watched_) {
    if (w.number != number || w.source != source || !w.due)
      continue;
    w.due = false;
    log_read_line(WATCH_TAG, source, number, status, bytes, len);
    return;
  }
}

// A 1A from the master while a monitor code is out: 80 EF 80 00 2C <bytes>,
// or A2 / A3 in place of 2C.
__attribute__((noinline)) void ToshibaAbClimate::watch_monitor_answer_(const DataFrame *frame) {
  const uint8_t *d = frame->data;
  if (!this->sensor_query_outstanding_ || this->last_sensor_query_source_ != ReadSource::MONITOR ||
      frame->source != this->master_address_ || frame->dest != this->remote_address_ || this->is_dn_reply_(frame) ||
      this->setting_guard_active_() || frame->data_length < 5 || d[0] != this->command_mode_write_ || d[1] != 0xEF ||
      d[2] != this->command_mode_write_ || d[3] != 0x00)
    return;
  const uint8_t number = this->last_sensor_query_id_;
  if (d[4] == 0xA2)
    this->watch_answer_(ReadSource::MONITOR, number, ReadStatus::NOT_AVAILABLE, nullptr, 0);
  else if (d[4] == 0xA3 && !this->restore_in_flight_)
    this->watch_answer_(ReadSource::MONITOR, number, ReadStatus::BUSY, nullptr, 0);
  else if (d[4] == 0x2C && frame->data_length >= 7)
    this->watch_answer_(ReadSource::MONITOR, number, ReadStatus::VALUE, d + 5, frame->data_length - 5);
}

#endif  // USE_TOSHIBA_AB_WATCH

}  // namespace toshiba_ab
}  // namespace esphome

#endif  // TOSHIBA_AB_READ_LINES
