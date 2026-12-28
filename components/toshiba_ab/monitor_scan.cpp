// The scan engine: asks a run of numbers one at a time and logs one line per
// answer. Normal/HM only. It serves
//  - monitor_scan: every monitor code of a range (tag tcc_link.scan), or every
//    indoor or outdoor E8 number (tag e8_scan), and
//  - snapshot: the listed monitor, E8 and outdoor E8 numbers, as fast as the
//    bus allows (tag e8_scan).
// Regular polling is paused while it runs; commands (function switches and the
// setpoint limit correction included) and the board's 0x55 temperature report
// (without which a head raises E03) still go out, ahead of the next question.
// Their replies are 1C/58 status and 18 ACK frames (80 A1 ..); an 18 is only
// taken when it names E8 or 0C. Raw frames are held. Replies do not echo the
// number, so a reply is credited to the number in flight only while a question
// is outstanding; a late one is dropped.
#include "toshiba_ab.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#ifdef USE_TOSHIBA_AB_MONITOR_SCAN

#include <cinttypes>
#include <cstdio>
#include <cstring>

#ifdef USE_ESP8266
#include <Esp.h>
#elif defined(USE_ESP32)
#include <esp_heap_caps.h>
#endif

namespace esphome {
namespace toshiba_ab {

static const char *const TAG = "tcc_link.climate";
static const char *const SCAN_TAG = "tcc_link.scan";
static const char *const LIST_TAG = "e8_scan";

#ifdef TOSHIBA_AB_SCAN_TEST_CLOCK
uint32_t g_scan_clock_ms = 0;
#define SCAN_CAPTURE(...) \
  do { \
    if (g_scan_log_capture != nullptr) { \
      char capture_[200]; \
      snprintf(capture_, sizeof(capture_), __VA_ARGS__); \
      g_scan_log_capture->append(capture_).append("\n"); \
    } \
  } while (0)
#else
#define SCAN_CAPTURE(...) ((void) 0)
#endif
#define SCAN_LOGI(...) \
  do { \
    ESP_LOGI(SCAN_TAG, __VA_ARGS__); \
    SCAN_CAPTURE(__VA_ARGS__); \
  } while (0)
#define SCAN_LOGW(...) \
  do { \
    ESP_LOGW(SCAN_TAG, __VA_ARGS__); \
    SCAN_CAPTURE(__VA_ARGS__); \
  } while (0)

// The lines of list scans, which also reach the host tests' capture.
#ifdef TOSHIBA_AB_SCAN_TEST_CLOCK
#define LIST_CAPTURE(...) \
  do { \
    if (g_scan_log_capture != nullptr) { \
      char capture_[200]; \
      snprintf(capture_, sizeof(capture_), __VA_ARGS__); \
      g_scan_log_capture->append("[e8_scan] ").append(capture_).append("\n"); \
    } \
  } while (0)
#else
#define LIST_CAPTURE(...) ((void) 0)
#endif
#define LIST_LOGI(...) \
  do { \
    ESP_LOGI(LIST_TAG, __VA_ARGS__); \
    LIST_CAPTURE(__VA_ARGS__); \
  } while (0)

// A late indoor answer must not be taken for the next number: after a question
// that got none, the next one waits this long (outdoor: the indoor unit relays,
// and a shorter wait is enough). A snapshot's question is given up after the
// reply timeout and asked once more after the retry delay.
static constexpr uint32_t SNAPSHOT_REPLY_TIMEOUT_MS = 2500;
static constexpr uint32_t SNAPSHOT_RETRY_MS = 1000;
static constexpr uint32_t LATE_ANSWER_INDOOR_MS = 2500;
static constexpr uint32_t LATE_ANSWER_OUTDOOR_MS = 1000;
// When a retry was answered, that may have been the first attempt's answer, with
// the retry's own still to come: longer than the 3.5 s between the two.
static constexpr uint32_t SECOND_ANSWER_MS = 4000;
static constexpr uint8_t SNAPSHOT_MAX_SILENT = 5;
static constexpr uint8_t SNAPSHOT_JITTER_MS = 50;
#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
// The read sizes the size check tries, and where it reads: known content.
// Never over 16: indoor units give no more, and after a 32-byte read the outdoor
// unit left questions unanswered for about a minute.
static constexpr uint8_t MEMORY_SIZES[] = {16, 8, 4};
static constexpr uint8_t MEMORY_FALLBACK_SIZE = 2;
static constexpr uint16_t MEMORY_CHECK_INDOOR = 0x0040;
static constexpr uint16_t MEMORY_CHECK_OUTDOOR = 0x0000;
static constexpr uint16_t MEMORY_MAX_REFUSED = 256;
#endif

static const char *scan_name(ScanKind kind, ReadSource source) {
  if (kind == ScanKind::MEMORY)
    return source == ReadSource::E8 ? "scan 0C" : "scan out 0C";
  return kind == ScanKind::SNAPSHOT ? "snapshot scan" : kind == ScanKind::E8 ? "scan E8" : "scan outdoor E8";
}

// The scan's name in its break lines.
const char *ToshibaAbClimate::scan_title_() const {
  return this->scan_.kind == ScanKind::MONITOR ? "scan monitor" : scan_name(this->scan_.kind, this->scan_.source);
}

// How many questions are still to be asked.
uint16_t ToshibaAbClimate::scan_left_() const {
  const MonitorScan &s = this->scan_;
  if (s.kind == ScanKind::MONITOR)
    return s.last - s.code + 1;
  return s.total - s.index;
}

static void heap_now(unsigned &free_bytes, unsigned &largest) {
#ifdef USE_ESP8266
  free_bytes = ESP.getFreeHeap();
  largest = ESP.getMaxFreeBlockSize();
#elif defined(USE_ESP32)
  free_bytes = heap_caps_get_free_size(MALLOC_CAP_8BIT);
  largest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
#else
  free_bytes = largest = 0;
#endif
}

enum class ScanResult : uint8_t { OK, A2, A3, OTHER };

// A scan reply decoded without publishing anything.
struct ScanReply {
  ScanResult result;
  uint16_t raw;
};

static ScanReply decode_scan_reply(const DataFrame *frame, uint8_t write_mode) {
  const uint8_t *d = frame->data;
  const uint8_t len = frame->data_length;
  // 80 EF 80 00 <st> [hi lo ...], classic and converted HM alike.
  if (len < 5 || d[0] != write_mode || d[1] != 0xEF || d[2] != write_mode || d[3] != 0x00)
    return {ScanResult::OTHER, 0};
  const uint8_t status = d[4];
  if ((status == 0xA2 || status == 0xA3) && len >= 7 && d[6] != MARKER_MONITOR)
    return {ScanResult::OTHER, 0};
  if (status == 0xA2)
    return {ScanResult::A2, 0};
  if (status == 0xA3)
    return {ScanResult::A3, 0};
  if (status == 0x2C && len == 7)
    return {ScanResult::OK, static_cast<uint16_t>((static_cast<uint16_t>(d[5]) << 8) | d[6])};
  return {ScanResult::OTHER, 0};
}

// Kept out of line so only the rare "other" reply pays for the hex buffer.
__attribute__((noinline)) static void log_scan_other(uint8_t code, uint32_t ms, const DataFrame *frame, bool wrapped,
                                                     bool retried) {
  static constexpr uint8_t MAX_BYTES = 16;
  char hex[MAX_BYTES * 3 + 1];
  size_t n = 0;
  for (uint8_t i = 0; i < frame->data_length && i < MAX_BYTES + 1; i++) {
    if (wrapped && i == 0)
      continue;  // the converted mode byte: HM lines start at EF, as before
    if (n / 3 >= MAX_BYTES)
      break;
    n += snprintf(hex + n, sizeof(hex) - n, n == 0 ? "%02X" : ":%02X", frame->data[i]);
  }
  hex[n] = '\0';
  if (retried)
    SCAN_LOGI("SCAN code=0x%02X result=other ms=%" PRIu32 " retried=1 frame=%s", code, ms, hex);
  else
    SCAN_LOGI("SCAN code=0x%02X result=other ms=%" PRIu32 " frame=%s", code, ms, hex);
}

void ToshibaAbClimate::raw_frame_from_yaml_(bool queued, const char *frame) {
  this->raw_frame_ms_ = scan_millis();
  this->raw_frame_seen_ = true;
  if (queued || !this->scan_.active)
    return;
  ESP_LOGW(TAG, "Raw frame dropped, a scan is running: %s", frame);
  SCAN_CAPTURE("Raw frame dropped, a scan is running: %s", frame);
}

bool ToshibaAbClimate::raw_frame_recent_() {
  if (this->raw_frame_seen_ && scan_millis() - this->raw_frame_ms_ >= SCAN_AFTER_RAW_MS)
    this->raw_frame_seen_ = false;  // so that the clock coming round does not count
  return this->raw_frame_seen_;
}

bool ToshibaAbClimate::scan_fault_() const {
  return this->hm_check_code_ > 0 || this->remote_error_active_.value_or(false);
}

bool ToshibaAbClimate::scan_not_registered_() const {
  return this->is_initial_frame_send_block_active_(millis()) || !this->remote_address_available_ ||
         this->awaiting_registration_();
}

// Why a scan cannot start now, or nullptr. A list scan waits for a command or a
// power restore instead of refusing, but not for a fault.
const char *ToshibaAbClimate::scan_refusal_(ScanKind kind) {
  const FrameFormat format = this->data_reader.frame_format();
  if (this->scan_.active)
    return "a scan is already running";
  if (this->raw_frame_recent_())
    return "raw frame sent under 10 s ago";
  if (this->read_only_)
    return "read-only mode is on";
  if (format != FrameFormat::NORMAL && format != FrameFormat::HM)
    return "needs a Normal or HM bus";
  if (this->setting_guard_active_())
    return "setting mode is active";
  if (kind != ScanKind::MONITOR) {
    if (this->scan_fault_())
      return "a fault code is showing";
  } else {
    if (this->restore_in_flight_ || this->restore_pending_)
      return "a power restore is pending";
    if (!this->write_queue_.empty() || !this->raw_write_queue_.empty() || this->last_unconfirmed_command_.has_value())
      return "a command is still being sent";
  }
  if (this->is_initial_frame_send_block_active_(millis()) || !this->remote_address_available_)
    return "the board has not got a remote address yet";
  if (this->awaiting_registration_())
    return "the board is not registered yet";
  return nullptr;
}

// The next number of a list scan; false after the last one.
bool ToshibaAbClimate::scan_load_(uint16_t index) {
  MonitorScan &s = this->scan_;
  s.index = index;
#ifdef USE_TOSHIBA_AB_SNAPSHOT
  if (s.kind == ScanKind::SNAPSHOT) {
    // The monitor codes, then E8, then outdoor E8: ReadSource's order.
    for (uint8_t source = 0; source < 3; source++) {
      const auto &list = this->snapshot_lists_[source];
      if (index < list.size()) {
        s.source = static_cast<ReadSource>(source);
        s.code = list[index];
        return true;
      }
      index -= list.size();
    }
    return false;
  }
#endif
  if (index >= s.total)
    return false;
  s.code = index;
  return true;
}

bool ToshibaAbClimate::start_scan_(ScanKind kind) {
  MonitorScan &s = this->scan_;
  const char *why = this->scan_refusal_(kind);
  if (why != nullptr) {
    if (kind == ScanKind::MONITOR)
      SCAN_LOGW("SCAN refused: %s", why);
    else
      LIST_LOGI("%s not started: %s", scan_name(kind, this->scan_.source), why);
    if (!s.active) {
      s.end = 3;
      s.abort_reason = why;
      s.dirty = true;
    }
    return false;
  }
  const uint32_t now = scan_millis();
  s.ta_age_ms = this->intake_air_age_ms_();  // before s.active: the real age
  s.kind = kind;
  s.active = true;
  s.awaiting = false;
  s.retried = false;
  s.missed = false;
  s.silent = 0;
  s.end = 0;
  s.abort_reason = nullptr;
  s.answered = s.a2 = s.a3 = s.timeouts = s.other = 0;
  s.started_ms = now;
  s.dirty = true;
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
  s.paused = false;
  s.running_ms = now;
#endif
  if (kind == ScanKind::MONITOR) {
    s.source = ReadSource::MONITOR;
    s.code = s.first;
    s.index = 0;
    s.total = s.last - s.first + 1;
    s.next_ms = now + (this->scan_quiet_() != 0 ? 0 : s.spacing_ms);
    // Regular polling is paused until the scan ends: drop what it had queued.
    this->pending_head_ = 0;
    this->pending_count_ = 0;
    SCAN_LOGI("SCAN start first=0x%02X last=0x%02X reply_timeout=%" PRIu32 "ms spacing=%" PRIu32 "ms", s.first,
              s.last, s.reply_timeout_ms, s.spacing_ms);
    return true;
  }
  // A list scan leaves the queue as it is, and starts once a question that is
  // already out has been answered or given up.
  s.next_ms = now;
  s.total = 0xFF;  // 00 to FE
  if (kind != ScanKind::MEMORY)  // start_memory_scan() has set it
    s.source = kind == ScanKind::OUTDOOR_E8 ? ReadSource::OUTDOOR_E8 : ReadSource::E8;
#ifdef USE_TOSHIBA_AB_SNAPSHOT
  if (kind == ScanKind::SNAPSHOT) {
    s.total = 0;
    for (const auto &list : this->snapshot_lists_) s.total += list.size();
  }
#endif
  s.mode = this->mode;
  s.setpoint = this->target_temperature;
  if (kind != ScanKind::MEMORY)
    this->scan_load_(0);
  unsigned free_bytes, largest;
  heap_now(free_bytes, largest);
  #ifdef USE_TOSHIBA_AB_MEMORY_SCAN
  if (kind == ScanKind::MEMORY)
    this->memory_begin_();
  else
#endif
    LIST_LOGI("start %s: heap %u free, %u largest block", scan_name(kind, s.source), free_bytes, largest);
  this->scan_log_state_("start");
  return true;
}

__attribute__((noinline)) void ToshibaAbClimate::scan_log_state_(const char *when) {
  LIST_LOGI("%s state: mode %s, setpoint %.1f C, room %.1f C", when,
            LOG_STR_ARG(climate::climate_mode_to_string(this->mode)), this->target_temperature,
            this->current_temperature);
}

bool ToshibaAbClimate::start_monitor_scan() { return this->start_scan_(ScanKind::MONITOR); }

bool ToshibaAbClimate::start_e8_scan(ReadSource source) {
  return this->start_scan_(source == ReadSource::OUTDOOR_E8 ? ScanKind::OUTDOOR_E8 : ScanKind::E8);
}

#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
bool ToshibaAbClimate::start_memory_scan(bool outdoor, uint16_t first, uint16_t last) {
  MonitorScan &s = this->scan_;
  const ReadSource source = outdoor ? ReadSource::OUTDOOR_E8 : ReadSource::E8;
  const char *why = s.active ? "a scan is already running" : first > last ? "start is above end" : nullptr;
  if (why != nullptr) {
    LIST_LOGI("%s not started: %s", scan_name(ScanKind::MEMORY, source), why);
    if (!s.active) {
      s.end = 3;
      s.abort_reason = why;
      s.dirty = true;
    }
    return false;
  }
  s.source = source;
  s.memory_first = first;
  s.memory_last = last;
  return this->start_scan_(ScanKind::MEMORY);
}

// From start_scan_(): the size is found before the first address is read.
void ToshibaAbClimate::memory_begin_() {
  MonitorScan &s = this->scan_;
  s.memory_check = 0;
  s.memory_try = 0;
  s.memory_size = MEMORY_SIZES[0];  // for the expected time until it is known
  s.memory_next = s.memory_first;
  s.refused_run = 0;
  s.index = 0;
  s.total = (s.memory_last - s.memory_first) / s.memory_size + 1;
  this->memory_load_();
  unsigned free_bytes, largest;
  heap_now(free_bytes, largest);
  LIST_LOGI("start %s: %04X to %04X, about %" PRIu32 " s; heap %u free, %u largest block",
            scan_name(s.kind, s.source), s.memory_first, s.memory_last, this->memory_estimate_s_(), free_bytes, largest);
}

// How long the reads still to come are expected to take, breaks included.
uint32_t ToshibaAbClimate::memory_estimate_s_() const {
  const MonitorScan &s = this->scan_;
  // Question and answer at 2400 baud, the unit's delay, then the wait.
  const uint32_t quiet = this->scan_quiet_();
  const uint32_t per = (32 + s.memory_size) * 46 / 10 + 180 + (quiet != 0 ? quiet + SNAPSHOT_JITTER_MS / 2 : s.spacing_ms);
  uint32_t ms = (s.total - s.index) * per;
  if (s.memory_check == 0)
    ms += 3 * per;  // the size check of a unit that gives 16
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
  if (this->scan_max_pause_ms_ != 0 && s.total - s.index >= SCAN_BREAK_MIN_LEFT)
    ms += ms / this->scan_max_pause_ms_ * SCAN_BREAK_MS;
#endif
  return (ms + 500) / 1000;
}

// The next question: the size check's, or the next read. The last read stops at
// the end address.
void ToshibaAbClimate::memory_load_() {
  MonitorScan &s = this->scan_;
  const uint16_t base = s.source == ReadSource::E8 ? MEMORY_CHECK_INDOOR : MEMORY_CHECK_OUTDOOR;
  switch (s.memory_check) {
    case 0:  // the first two bytes of the block
      s.memory_at = base;
      s.memory_want = 2;
      break;
    case 1:  // and its last two
      s.memory_at = base + MEMORY_SIZES[s.memory_try] - 2;
      s.memory_want = 2;
      break;
    case 2:  // then all of it at once
      s.memory_at = base;
      s.memory_want = MEMORY_SIZES[s.memory_try];
      break;
    default:
      s.memory_at = s.memory_next;
      s.memory_want = std::min<uint32_t>(s.memory_size, s.memory_last - s.memory_next + 1);
  }
}

// A size passes when the block comes complete and both its ends match what two
// short reads got.
__attribute__((noinline)) void ToshibaAbClimate::memory_size_check_(ReadStatus status, const uint8_t *bytes) {
  MonitorScan &s = this->scan_;
  const bool value = status == ReadStatus::VALUE;
  uint8_t found = 0;
  if (s.memory_check == 0) {
    if (value) {
      std::memcpy(s.start_bytes, bytes, 2);
      s.memory_check = 1;
    } else {
      found = MEMORY_FALLBACK_SIZE;
    }
  } else if (s.memory_check == 1 && value) {
    std::memcpy(s.end_bytes, bytes, 2);
    s.memory_check = 2;
  } else if (s.memory_check == 2 && value && std::memcmp(bytes, s.start_bytes, 2) == 0 &&
             std::memcmp(bytes + s.memory_want - 2, s.end_bytes, 2) == 0) {
    found = s.memory_want;
  } else if (++s.memory_try < sizeof(MEMORY_SIZES)) {
    s.memory_check = 1;
  } else {
    found = MEMORY_FALLBACK_SIZE;
  }
  if (found == 0)
    return;
  s.memory_check = MEMORY_SCANNING;
  s.memory_size = found;
  s.total = (s.memory_last - s.memory_first) / found + 1;
  const char *prefix = s.source == ReadSource::E8 ? "" : "out ";
  if (found == MEMORY_SIZES[0])
    LIST_LOGI("%s0C size check: %u bytes ok", prefix, found);
  else if (found != MEMORY_FALLBACK_SIZE)
    LIST_LOGI("%s0C size check: %u bytes ok, about %" PRIu32 " s", prefix, found, this->memory_estimate_s_());
  else
    LIST_LOGI("%s0C size check: using %u bytes, about %" PRIu32 " s", prefix, found, this->memory_estimate_s_());
}

// One line per read. The longest is 16 bytes: kept off the stack.
static __attribute__((noinline)) void log_memory_line(ReadSource source, uint16_t at, uint8_t want, ReadStatus status,
                                                      const uint8_t *bytes) {
  static char hex[MEMORY_SIZES[0] * 3 + 1];
  size_t n = 0;
  if (status == ReadStatus::VALUE) {
    for (uint8_t i = 0; i < want && i < MEMORY_SIZES[0]; i++)
      n += snprintf(hex + n, sizeof(hex) - n, " %02X", bytes[i]);
  }
  hex[n] = '\0';
  LIST_LOGI("%s0C %04X size %02X %s%s", source == ReadSource::E8 ? "" : "out ", at, 0x80 + want - 1,
            status == ReadStatus::VALUE           ? "value"
            : status == ReadStatus::NOT_AVAILABLE ? "not available"
            : status == ReadStatus::BUSY          ? "busy"
                                                  : "no answer",
            hex);
}

// The question in flight is answered or given up, its one retry included.
__attribute__((noinline)) void ToshibaAbClimate::memory_result_(ReadStatus status, const uint8_t *bytes) {
  MonitorScan &s = this->scan_;
  const uint32_t now = scan_millis();
  s.awaiting = false;
  if ((status == ReadStatus::BUSY || status == ReadStatus::NO_ANSWER) && !s.retried) {
    s.retried = true;
    s.next_ms = now + (status == ReadStatus::BUSY ? MONITOR_SCAN_A3_RETRY_MS : SNAPSHOT_RETRY_MS);
    return;
  }
  // After a miss, a late answer may still be coming: a refusal names no address.
  uint32_t wait = this->scan_quiet_() != 0 ? 0 : s.spacing_ms;
  if (s.missed)
    wait = std::max(wait, status != ReadStatus::NO_ANSWER       ? SECOND_ANSWER_MS
                          : s.source == ReadSource::OUTDOOR_E8 ? LATE_ANSWER_OUTDOOR_MS
                                                               : LATE_ANSWER_INDOOR_MS);
  s.missed = false;
  s.retried = false;
  s.next_ms = now + wait;
  s.dirty = true;
  if (s.memory_check != MEMORY_SCANNING) {
    this->memory_size_check_(status, bytes);
    this->memory_load_();
    return;
  }
  log_memory_line(s.source, s.memory_at, s.memory_want, status, bytes);
  if (status == ReadStatus::VALUE)
    s.answered++;
  else if (status == ReadStatus::NOT_AVAILABLE)
    s.a2++;
  else if (status == ReadStatus::BUSY)
    s.a3++;
  else
    s.timeouts++;
  s.refused_run = status == ReadStatus::NOT_AVAILABLE ? s.refused_run + s.memory_want : 0;
  s.silent = status == ReadStatus::NO_ANSWER ? s.silent + 1 : 0;
  s.index++;
  s.memory_next += s.memory_want;
  if (s.memory_next > s.memory_last) {
    this->scan_close_(1, nullptr);
    this->scan_finish_list_(nullptr);
  } else if (s.refused_run >= MEMORY_MAX_REFUSED) {
    this->monitor_scan_abort_("256 addresses in a row not available");
  } else if (s.silent >= SNAPSHOT_MAX_SILENT) {
    this->monitor_scan_abort_("no answer 5 times in a row");
  } else {
    this->memory_load_();
  }
}
#endif

ScanEnd ToshibaAbClimate::scan_end() const {
  const MonitorScan &s = this->scan_;
  if (s.active)
    return ScanEnd::RUNNING;
  switch (s.end) {
    case 1:
      return ScanEnd::COMPLETE;
    case 2:
      return std::strcmp(s.abort_reason, "stopped") == 0 ? ScanEnd::STOPPED : ScanEnd::ENDED_EARLY;
    case 3:
      return ScanEnd::REFUSED;
    default:
      return ScanEnd::NONE;
  }
}

const char *ToshibaAbClimate::scan_end_reason() const {
  const ScanEnd end = this->scan_end();
  return end == ScanEnd::REFUSED || end == ScanEnd::ENDED_EARLY ? this->scan_.abort_reason : "";
}

void ToshibaAbClimate::stop_monitor_scan() {
  if (!this->scan_.active) {
    ESP_LOGI(SCAN_TAG, "No scan is running");
    return;
  }
  this->monitor_scan_abort_("stopped");
}

// The end of a list scan: `why` is nullptr when it ran to the last number.
__attribute__((noinline)) void ToshibaAbClimate::scan_finish_list_(const char *why) {
  MonitorScan &s = this->scan_;
  const unsigned asked = s.answered + s.a2 + s.a3 + s.timeouts;
  unsigned free_bytes, largest;
  heap_now(free_bytes, largest);
  LIST_LOGI("end %s: asked %u, value %u, not available %u, busy %u, no answer %u, %s%s; %" PRIu32
            " s; heap %u free, %u largest block",
            scan_name(s.kind, s.source), asked, s.answered, s.a2, s.a3, s.timeouts, why == nullptr ? "complete" : "stopped: ",
            why == nullptr ? "" : why, (scan_millis() - s.started_ms + 500) / 1000, free_bytes, largest);
  this->scan_log_state_("end");
}

// The scan is over (s.end says how): polling resumes.
void ToshibaAbClimate::scan_close_(uint8_t end, const char *why) {
  MonitorScan &s = this->scan_;
  if (this->scan_holds_queue_())  // a break leaves TA to the normal polling
    this->intake_air_good_ms_ = millis() - s.ta_age_ms;
  s.active = false;
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
  s.paused = false;
#endif
  if (s.awaiting) {
    s.awaiting = false;
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_ = 0xFF;
  }
  s.end = end;
  s.abort_reason = why;
  s.dirty = true;
}

void ToshibaAbClimate::monitor_scan_abort_(const char *reason) {
  MonitorScan &s = this->scan_;
  if (!s.active)
    return;
  const uint32_t now = scan_millis();
  this->scan_close_(2, reason);
  if (s.kind != ScanKind::MONITOR) {
    this->scan_finish_list_(reason);
    return;
  }
  SCAN_LOGW("SCAN aborted reason=\"%s\" code=0x%02X answered=%u a2=%u a3=%u timeout=%u other=%u elapsed=%" PRIu32 "s",
            reason, s.code, s.answered, s.a2, s.a3, s.timeouts, s.other, (now - s.started_ms) / 1000);
}

// A number is finished (its line logged): move to the next or end the scan.
void ToshibaAbClimate::monitor_scan_finish_code_(uint32_t now, bool busy, bool answered) {
  MonitorScan &s = this->scan_;
  s.awaiting = false;
  s.retried = false;
  this->sensor_query_outstanding_ = false;
  this->last_sensor_query_id_ = 0xFF;
  if (s.kind == ScanKind::MONITOR) {
    if (s.code == s.last) {
      this->scan_close_(1, nullptr);
      SCAN_LOGI("SCAN done answered=%u a2=%u a3=%u timeout=%u other=%u elapsed=%" PRIu32 "s", s.answered, s.a2, s.a3,
                s.timeouts, s.other, (now - s.started_ms) / 1000);
      return;
    }
    s.index++;
    s.code++;
    uint32_t wait = this->scan_quiet_() != 0 ? 0 : s.spacing_ms;
    if (s.missed)  // only set with quiet_time or max_pause
      wait = std::max(wait, LATE_ANSWER_INDOOR_MS);
    s.missed = false;
    s.next_ms = now + wait;
    return;
  }
  uint32_t gap = s.kind != ScanKind::SNAPSHOT ? (this->scan_quiet_() != 0 ? 0 : s.spacing_ms)
                 : busy                       ? SNAPSHOT_RETRY_MS
                                              : 0;
  if (s.missed)
    gap = std::max(gap, answered ? SECOND_ANSWER_MS
                        : s.source == ReadSource::OUTDOOR_E8 ? LATE_ANSWER_OUTDOOR_MS
                                                             : LATE_ANSWER_INDOOR_MS);
  s.missed = false;
  s.next_ms = now + gap;
  if (!this->scan_load_(s.index + 1)) {
    this->scan_close_(1, nullptr);
    this->scan_finish_list_(nullptr);
  }
}

// An answer to the list scan's question, already checked to be one.
__attribute__((noinline)) void ToshibaAbClimate::scan_answer_(ReadStatus status, const uint8_t *bytes, uint8_t len) {
  MonitorScan &s = this->scan_;
  const uint32_t now = scan_millis();
  s.awaiting = false;
  this->sensor_query_outstanding_ = false;
  this->last_sensor_query_id_ = 0xFF;
  if (status == ReadStatus::BUSY && !s.retried) {
    s.retried = true;
    s.next_ms = now + (s.kind == ScanKind::SNAPSHOT ? SNAPSHOT_RETRY_MS : MONITOR_SCAN_A3_RETRY_MS);
    return;
  }
  log_read_line(LIST_TAG, s.source, s.code, status, bytes, len);
  if (status == ReadStatus::VALUE)
    s.answered++;
  else if (status == ReadStatus::NOT_AVAILABLE)
    s.a2++;
  else
    s.a3++;
  s.silent = 0;
  this->monitor_scan_finish_code_(now, status == ReadStatus::BUSY, true);
}

__attribute__((noinline)) void ToshibaAbClimate::scan_no_answer_(uint32_t now) {
  MonitorScan &s = this->scan_;
  if (s.kind == ScanKind::MONITOR) {
    s.timeouts++;
    // With no spacing, or a break next, a late answer needs its own wait.
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
    s.missed = this->scan_quiet_() != 0 || this->scan_max_pause_ms_ != 0;
#else
    s.missed = this->scan_quiet_() != 0;
#endif
    if (s.retried)
      SCAN_LOGI("SCAN code=0x%02X result=timeout ms=%" PRIu32 " retried=1", s.code, now - s.query_ms);
    else
      SCAN_LOGI("SCAN code=0x%02X result=timeout ms=%" PRIu32, s.code, now - s.query_ms);
    this->monitor_scan_finish_code_(now);
    return;
  }
  s.missed = true;
#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
  if (s.kind == ScanKind::MEMORY) {
    this->memory_result_(ReadStatus::NO_ANSWER, nullptr);
    return;
  }
#endif
  if (s.kind == ScanKind::SNAPSHOT && !s.retried) {
    s.retried = true;
    s.awaiting = false;
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_ = 0xFF;
    s.next_ms = now + SNAPSHOT_RETRY_MS;
    return;
  }
  log_read_line(LIST_TAG, s.source, s.code, ReadStatus::NO_ANSWER, nullptr, 0);
  s.timeouts++;
  s.silent++;
  this->monitor_scan_finish_code_(now);
  if (s.active && s.kind == ScanKind::SNAPSHOT && s.silent >= SNAPSHOT_MAX_SILENT)
    this->monitor_scan_abort_("no answer 5 times in a row");
}

// A 0x1A reply while a scan runs. The scan consumes every 0x1A, so nothing
// reaches the regular monitor (no publish, no A2 back-off, no A3 pause),
// except the answer to a question that was already out when a list scan began.
__attribute__((noinline)) void ToshibaAbClimate::monitor_scan_reply_(const DataFrame *frame) {
  MonitorScan &s = this->scan_;
  if (frame == nullptr)
    return;
  if (!s.awaiting && this->sensor_query_outstanding_) {
    this->process_sensor_answer_(frame);
    return;
  }
  if (frame->source != this->master_address_ || frame->dest != this->remote_address_) {
    ESP_LOGV(SCAN_TAG, "0x1A not for this board ignored during scan");
    return;
  }
  if (this->is_dn_reply_(frame)) {
    ESP_LOGV(SCAN_TAG, "0x1A DN read reply ignored during scan");
    return;
  }
  if (!s.awaiting) {
    ESP_LOGV(SCAN_TAG, "Late or unsolicited 0x1A reply dropped (next query is 0x%02X)", s.code);
    return;
  }
#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
  if (s.kind == ScanKind::MEMORY) {
    this->memory_answer_(frame);
    return;
  }
#endif
  if (s.source != ReadSource::MONITOR) {
    this->take_e8_answer_(frame);
    return;
  }
  const uint32_t now = scan_millis();
  const uint32_t ms = now - s.query_ms;
  const bool wrapped = frame->is_hm_wrapped();
  const ScanReply reply = decode_scan_reply(frame, this->command_mode_write_);
  if (s.kind != ScanKind::MONITOR) {
    // Anything that is no monitor answer leaves the question waiting.
    const uint8_t *d = frame->data;
    if (reply.result == ScanResult::A2)
      this->scan_answer_(ReadStatus::NOT_AVAILABLE, nullptr, 0);
    else if (reply.result == ScanResult::A3)
      this->scan_answer_(ReadStatus::BUSY, nullptr, 0);
    else if (frame->data_length >= 7 && d[0] == this->command_mode_write_ && d[1] == 0xEF &&
             d[2] == this->command_mode_write_ && d[3] == 0x00 && d[4] == MARKER_MONITOR)
      this->scan_answer_(ReadStatus::VALUE, d + 5, frame->data_length - 5);
    return;
  }
  switch (reply.result) {
    case ScanResult::A3:
      if (!s.retried) {
        // Busy: wait and ask this code once more.
        s.retried = true;
        s.awaiting = false;
        s.next_ms = now + MONITOR_SCAN_A3_RETRY_MS;
        this->sensor_query_outstanding_ = false;
        this->last_sensor_query_id_ = 0xFF;
        ESP_LOGD(SCAN_TAG, "Code 0x%02X busy (A3); retrying in %us", s.code,
                 static_cast<unsigned>(MONITOR_SCAN_A3_RETRY_MS / 1000));
        return;
      }
      s.a3++;
      SCAN_LOGI("SCAN code=0x%02X result=a3 ms=%" PRIu32 " retried=1", s.code, ms);
      break;
    case ScanResult::A2:
      s.a2++;
      if (s.retried)
        SCAN_LOGI("SCAN code=0x%02X result=a2 ms=%" PRIu32 " retried=1", s.code, ms);
      else
        SCAN_LOGI("SCAN code=0x%02X result=a2 ms=%" PRIu32, s.code, ms);
      break;
    case ScanResult::OK:
      s.answered++;
      if (s.retried)
        SCAN_LOGI("SCAN code=0x%02X result=ok raw=0x%04X ms=%" PRIu32 " retried=1", s.code, reply.raw, ms);
      else
        SCAN_LOGI("SCAN code=0x%02X result=ok raw=0x%04X ms=%" PRIu32, s.code, reply.raw, ms);
      break;
    default:
      s.other++;
      log_scan_other(s.code, ms, frame, wrapped, s.retried);
      break;
  }
  this->monitor_scan_finish_code_(now);
}

__attribute__((noinline)) void ToshibaAbClimate::monitor_scan_publish_progress_() {
  if (this->scan_progress_ == nullptr)
    return;
  const MonitorScan &s = this->scan_;
  char text[48];
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
  if (s.active && s.paused) {
    this->scan_progress_->publish_state("waiting");
    return;
  }
#endif
  if (!s.active) {
    if (s.end == 1)
      snprintf(text, sizeof(text), "done: %u answered", s.answered);
    else if (s.end == 3)
      snprintf(text, sizeof(text), "refused: %s", s.abort_reason);
    else
      snprintf(text, sizeof(text), "aborted: %s", s.abort_reason != nullptr ? s.abort_reason : "unknown");
#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
  } else if (s.kind == ScanKind::MEMORY) {
    const char *prefix = s.source == ReadSource::E8 ? "" : "out ";
    if (s.memory_check != MEMORY_SCANNING)
      snprintf(text, sizeof(text), "%s0C about %" PRIu32 " s", prefix, this->memory_estimate_s_());
    else
      snprintf(text, sizeof(text), "%s0C %04X/%04X", prefix, s.memory_at, s.memory_last);
#endif
  } else if (s.kind == ScanKind::MONITOR) {
    snprintf(text, sizeof(text), "0x%02X/0x%02X", s.awaiting ? s.code : s.first, s.last);
  } else {
    snprintf(text, sizeof(text), "%s %u/%u", s.kind == ScanKind::SNAPSHOT ? "snapshot" : scan_name(s.kind, s.source) + 5,
             s.index + 1u, s.total);
  }
  this->scan_progress_->publish_state(text);
}

#ifdef TOSHIBA_AB_QUIET_SEND
// May a question with its own quiet time go now? Quiet is counted from the last byte heard,
// not the last complete frame, and a little at random is added for each
// question, so two boards don't keep starting together.
bool ToshibaAbClimate::quiet_bus_free_(bool rx_pending) const {
  const uint32_t now = millis();
  if (rx_pending || this->data_reader.half_received() || this->is_initial_frame_send_block_active_(now) ||
      this->is_master_keepalive_silence_active_(now))
    return false;
  const uint32_t quiet = this->scan_quiet_() + this->scan_.jitter_ms;
  return now - this->last_rx_byte_ms_ >= quiet && now - this->last_sent_frame_millis_ >= quiet;
}
#endif

#ifdef USE_TOSHIBA_AB_SNAPSHOT
// From loop(): the switch's turns, the first not before 2 minutes after boot.
__attribute__((noinline)) void ToshibaAbClimate::snapshot_tick_(uint32_t now) {
  if (this->snapshot_switch_ == nullptr || !this->snapshot_switch_->state) {
    this->hourly_on_ = false;
    return;
  }
  if (!this->hourly_on_) {
    this->hourly_on_ = true;
    this->hourly_first_ = true;
    this->hourly_held_ = false;
  }
  if (this->hourly_first_ ? now - this->boot_millis_ < SNAPSHOT_FIRST_AFTER_BOOT_MS
                            : now - this->snapshot_turn_ms_ <
                                  (this->hourly_held_ ? SNAPSHOT_HELD_RETRY_MS : this->snapshot_interval_ms_))
    return;
  this->hourly_first_ = false;
  this->snapshot_turn_ms_ = now;
  // A scan, here or a DN scan from YAML, only puts the turn off.
  if (this->scan_.active || this->raw_frame_recent_()) {
    if (!this->hourly_held_)
      LIST_LOGI("snapshot every hour: waiting, %s; trying every minute",
                this->scan_.active ? "a scan is running" : "raw frames are being sent");
    this->hourly_held_ = true;
    return;
  }
  this->hourly_held_ = false;
  const char *why = this->scan_refusal_(ScanKind::SNAPSHOT);
  if (why != nullptr) {
    LIST_LOGI("snapshot every hour: turn skipped, %s", why);
    return;
  }
  this->start_snapshot();
}

bool ToshibaAbClimate::start_snapshot() { return this->start_scan_(ScanKind::SNAPSHOT); }
#endif

#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
// max_pause: the queue runs normally until a break is over, then the scan goes
// on where it was. True while the break lasts.
__attribute__((noinline)) bool ToshibaAbClimate::scan_break_tick_(uint32_t now) {
  MonitorScan &s = this->scan_;
  const uint32_t so_far = now - s.paused_ms;
  if (so_far < SCAN_BREAK_MS ||
      ((this->pending_count_ != 0 || this->sensor_query_outstanding_) && so_far < SCAN_BREAK_LIMIT_MS))
    return true;
  s.ta_age_ms = this->intake_air_age_ms_();  // before the queue is held: the real age
  s.paused = false;
  s.running_ms = now;
  s.next_ms = now;
  s.dirty = true;
  if (s.kind == ScanKind::MONITOR)
    SCAN_LOGI("%s: carrying on after %" PRIu32 " s", this->scan_title_(), (so_far + 500) / 1000);
  else
    LIST_LOGI("%s: carrying on after %" PRIu32 " s", this->scan_title_(), (so_far + 500) / 1000);
  return false;
}

__attribute__((noinline)) void ToshibaAbClimate::scan_break_begin_(uint32_t now) {
  MonitorScan &s = this->scan_;
  this->intake_air_good_ms_ = millis() - s.ta_age_ms;
  s.paused = true;
  s.paused_ms = now;
  if (s.kind == ScanKind::MONITOR)
    SCAN_LOGI("%s: waiting %" PRIu32 " s for normal polling", this->scan_title_(), SCAN_BREAK_MS / 1000);
  else
    LIST_LOGI("%s: waiting %" PRIu32 " s for normal polling", this->scan_title_(), SCAN_BREAK_MS / 1000);
  this->monitor_scan_publish_progress_();
}
#endif

// From loop(), every iteration. Aborts, times the reply out, sends the next
// question when it is due and the bus is free, and publishes the progress text
// (never from the receive path). True when a snapshot's question is queued that
// loop() is to write now, without the usual quiet time.
__attribute__((noinline)) bool ToshibaAbClimate::monitor_scan_tick_(uint32_t now, bool bus_can_send, bool rx_pending) {
  MonitorScan &s = this->scan_;
  if (!s.active) {
    if (s.dirty) {
      s.dirty = false;
      this->monitor_scan_publish_progress_();
    }
    return false;
  }
  const FrameFormat format = this->data_reader.frame_format();
  const char *why = this->setting_guard_active_()                                   ? "setting mode"
                    : this->read_only_                                             ? "read-only mode"
                    : format != FrameFormat::NORMAL && format != FrameFormat::HM ? "frame format changed"
                    : s.kind == ScanKind::MONITOR                                  ? nullptr
                    : this->scan_fault_()                                          ? "a fault code is showing"
                    : this->scan_not_registered_()                                 ? "the board is not registered"
                                                                                   : nullptr;
  if (why != nullptr) {
    this->monitor_scan_abort_(why);
    return false;
  }
  if (s.kind != ScanKind::MONITOR &&
      (s.mode != this->mode || (s.setpoint != this->target_temperature &&
                                !(std::isnan(s.setpoint) && std::isnan(this->target_temperature))))) {
    LIST_LOGI("change: mode %s -> %s, setpoint %.1f -> %.1f C",
              LOG_STR_ARG(climate::climate_mode_to_string(s.mode)),
              LOG_STR_ARG(climate::climate_mode_to_string(this->mode)), s.setpoint, this->target_temperature);
    s.mode = this->mode;
    s.setpoint = this->target_temperature;
  }
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
  if (s.paused && this->scan_break_tick_(now))
    return false;
#endif
  if (s.awaiting) {
    const uint32_t timeout = s.kind == ScanKind::SNAPSHOT ? SNAPSHOT_REPLY_TIMEOUT_MS : s.reply_timeout_ms;
    if (now - s.query_ms >= timeout)
      this->scan_no_answer_(now);
    return false;
  }
  if (s.dirty) {
    s.dirty = false;
    this->monitor_scan_publish_progress_();
  }
  // A question that was out when a list scan began: the 1 s timer gives it up.
  if (this->sensor_query_outstanding_ || static_cast<int32_t>(now - s.next_ms) < 0)
    return false;
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
  if (this->scan_max_pause_ms_ != 0 && s.kind != ScanKind::SNAPSHOT && now - s.running_ms >= this->scan_max_pause_ms_ &&
      this->scan_left_() >= SCAN_BREAK_MIN_LEFT) {
    this->scan_break_begin_(now);
    return false;
  }
#endif
  if (s.kind == ScanKind::MONITOR && s.code == MONITOR_CODE_CLEAR_CHECK_CODE) {
    // Selecting 0xFF clears the outdoor unit's check code: it is a command,
    // so it is never sent, even when last_code asks for it.
    SCAN_LOGI("SCAN code=0xFF result=skipped");
    this->monitor_scan_finish_code_(now);
    return false;
  }
  if (!this->write_queue_.empty() || !this->raw_write_queue_.empty() || this->last_unconfirmed_command_.has_value() ||
      this->restore_in_flight_)
    return false;  // commands and the temperature report go first
#ifdef TOSHIBA_AB_QUIET_SEND
  if (this->scan_quiet_() != 0) {
    if (!this->quiet_bus_free_(rx_pending))
      return false;
    s.jitter_ms = random_uint32() % (SNAPSHOT_JITTER_MS + 1);  // for the next one
  } else
#endif
      if (!bus_can_send) {
    return false;
  }
#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
  if (s.kind == ScanKind::MEMORY)
    this->send_memory_query_();
  else
#endif
    this->send_sensor_query(s.code, s.source);
  s.awaiting = true;
  s.query_ms = now;
  this->monitor_scan_publish_progress_();
  return this->scan_quiet_() != 0;
}

#ifdef TOSHIBA_AB_QUIET_SEND
// The engine's part of loop() with a quiet time, out of line to keep that frame
// small. True when loop() is to write now: the bus is free by the usual rules,
// or a question is waiting that has its own, shorter, quiet time.
__attribute__((noinline)) bool ToshibaAbClimate::scan_step_(bool bus_can_send, bool rx_pending) {
#ifdef USE_TOSHIBA_AB_SNAPSHOT
  this->snapshot_tick_(millis());
#endif
  const bool question = this->monitor_scan_tick_(scan_millis(), bus_can_send, rx_pending);
  return question || bus_can_send;
}
#endif

}  // namespace toshiba_ab
}  // namespace esphome

#endif  // USE_TOSHIBA_AB_MONITOR_SCAN
