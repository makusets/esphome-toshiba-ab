#include "toshiba_ab.h"
#include "climate_compat.h"
#include "esphome.h"
#ifdef USE_CONTROLLER_REGISTRY
#include "esphome/core/controller_registry.h"
#endif
#ifdef USE_NETWORK
#include "esphome/components/network/util.h"
#endif
#ifdef USE_LOGGER
#include "esphome/components/logger/logger.h"
#endif
#include <inttypes.h>
#include <cstring>
#include <cstdlib>
#ifdef USE_ESP8266
#include <HardwareSerial.h>
#endif


namespace esphome {
namespace toshiba_ab {



static const char *const TAG = "tcc_link.climate";
#if TOSHIBA_AB_RAW_LOG
static const char *const RAW_TAG = "tcc_link.raw";
#endif

static uint16_t estia_crc16(const uint8_t *data, size_t len);

static uint8_t command_opcode_for_ack_log(const DataFrame &frame) {
  if (frame.is_tu2c()) {
    // TU2C and first-generation Estia frames are stored as
    // LEN:SRC:DST:MARKER:CLASS:OPCODE:... after stripping the F0:F0 prefix,
    // so the normal-protocol opcode1 union member aliases DST.
    return frame.size() > 5 ? frame.raw[5] : frame.opcode1;
  }

  if (frame.is_estia()) {
    // A0-protocol frames are stored after the A0:00 prefix; raw[0] is the
    // command/type byte. The normal opcode1 member aliases another header byte.
    return frame.estia_size() > 0 ? frame.raw[0] : frame.opcode1;
  }

  return frame.opcode1;
}

#ifdef USE_ESP8266
// Optional hardware UART0 instance, used for RX only when GPIO13 RX is
// auto-detected on ESP8266 (or hardware_uart_rx_pin is configured). ESPHome
// disables the Arduino global `Serial`, so we own this instance. Only begun when
// enabled.
static HardwareSerial s_bus_serial(UART0);
#endif


const LogString *opcode_to_string(uint8_t opcode) {
  switch (opcode) {
    case OPCODE_PING:
      return LOG_STR("OPCODE_PING");
    case OPCODE_PARAMETER:
      return LOG_STR("OPCODE_PARAMETER");
    case OPCODE_ERROR_HISTORY:
      return LOG_STR("OPCODE_ERROR_HISTORY");
    case OPCODE_SENSOR_QUERY:
      return LOG_STR("OPCODE_SENSOR_QUERY");
    case OPCODE_ACK:
      return LOG_STR("OPCODE_ACK");
    case OPCODE_SENSOR_VALUE:
      return LOG_STR("OPCODE_SENSOR_VALUE");
    case OPCODE_STATUS:
      return LOG_STR("OPCODE_STATUS");
    case OPCODE_TEMPERATURE:
      return LOG_STR("OPCODE_TEMPERATURE");
    case OPCODE_EXTENDED_STATUS:
      return LOG_STR("OPCODE_EXTENDED_STATUS");
    default:
      // return LOG_STR(str_sprintf("UNKNOWN OPCODE 1: 0x%02x", opcode));
      return LOG_STR("UNKNOWN");
  }
}

uint8_t temp_celcius_to_payload(float t) {
  // raw = round( (t + offset) * ratio )
  // Guard NaN: lround(NaN) is impl-defined and cast-to-uint8 was producing
  // 0xFF, which the AC decodes as 92.5°C and the wall remote displays as 92.
  // Substitute 22°C as a safe fallback before any encoding.
  if (std::isnan(t)) {
    t = 22.0f;
  }
  const float scaled = (t + TEMPERATURE_CONVERSION_OFFSET) * TEMPERATURE_CONVERSION_RATIO;
  int v = static_cast<int>(std::lround(scaled));
  if (v < 0) v = 0;
  if (v > 255) v = 255;
  return static_cast<uint8_t>(v);
}

uint8_t get_heat_cool_bits(uint8_t mode) {
  // TODO: figure the bits out:
  // https://github.com/issalig/toshiba_air_cond/blob/master/air/toshiba_serial.hpp#L285
  switch (mode) {
    case MODE_HEAT:
    case MODE_AUTO:
      return 0x55;  // 0b01010101  // = 0x01 + 0x04 * air->heat + 0x02 * air->cold;
    case MODE_COOL:
    case MODE_DRY:
    case MODE_FAN_ONLY:
      return 0x33;  // 0b00110011  // = 0x01 + 0x04 * air->heat + 0x02 * air->cold;
  }

  return 0;
}

uint8_t get_fan_bit_mask_for_mode(uint8_t mode) {
  switch (mode) {
    case MODE_HEAT:
    case MODE_AUTO:
      return 0b00100000 | 0b00001000;
    case MODE_COOL:
    case MODE_DRY:
    case MODE_FAN_ONLY:
      return 0b00010000 | 0b00001000;
  }

  return 0;
}

uint8_t encode_tu2c_fan(uint8_t fan, bool half) {
  // TU2C uses bits 1-3 for the fan speed and keeps bit 5 set in every
  // climate mode. This differs from the encoding used by TCC-Link and Estia.
  return static_cast<uint8_t>((fan << 1) | 0x20 | (half ? 0x01 : 0x00));
}

// Byte 4 of a TU2C frame (after LEN:SRC:DST) is a constant 0xC0
static constexpr uint8_t TU2C_FRAME_MARKER = 0xC0;

uint8_t calculate_tu2c_crc(const uint8_t *data, size_t size) {
  // Plain 8-bit sum of all frame bytes from LEN up to the last data byte.

  uint16_t sum = 0;
  for (size_t i = 0; i < size; i++) {
    sum += data[i];
  }
  return static_cast<uint8_t>(sum & 0xFF);
}

bool ToshibaAbClimate::same_wire_frame_(const DataFrame &received, const DataFrame &sent) {
  const size_t rx_size = received.is_estia() ? received.estia_size() : received.size();
  const size_t tx_size = sent.is_estia() ? sent.estia_size() : sent.size();
  return received.is_estia() == sent.is_estia() && rx_size > 0 && rx_size == tx_size &&
         std::memcmp(received.raw, sent.raw, rx_size) == 0;
}

bool ToshibaAbClimate::is_own_tx_echo_(const DataFrame *f) const { // used to filter out echo from our last command sent
  if (!this->last_tx_frame_for_echo_.has_value() || f == nullptr) return false;
  if ((millis() - this->last_tx_frame_millis_) > ECHO_MATCH_WINDOW_MS) return false;
  const auto &tx = this->last_tx_frame_for_echo_.value();  // last frame we wrote
  if (same_wire_frame_(*f, tx)) return true;

  // First-generation Estia uses the TU2C reader path. On some adapters the
  // local TX can be echoed back with slightly different wrapper/timing state,
  // so fall back to dropping recent frames that still have our Estia source,
  // current master destination and known local command/query markers.
  // Maybe not needed????
  if (this->data_reader.frame_format() == FrameFormat::ESTIA && f->is_tu2c() && f->size() >= 6 &&
      f->raw[1] == this->remote_address_ && f->raw[2] == this->master_address_ &&
      f->raw[3] == 0xE0 && (f->raw[4] == 0x01 || f->raw[4] == 0x41)) {
    return true;
  }

  return false;
}

void ToshibaAbClimate::remember_tx_frame_for_echo_(const uint8_t *bytes, size_t size, bool tu2c) {
  DataFrame tx{};
  if (!build_echo_frame_(bytes, size, tu2c, tx)) return;
  this->last_tx_frame_for_echo_ = tx;
  this->last_tx_frame_millis_ = millis();
}

// The frame the reader will hand back for bytes we put on the bus.
bool ToshibaAbClimate::build_echo_frame_(const uint8_t *bytes, size_t size, bool tu2c, DataFrame &out) const {
  if (bytes == nullptr || size == 0 || size > DATA_FRAME_MAX_SIZE + 3) {
    return false;
  }

  // In HM mode an A0:00 frame comes back with its wrapper removed.
  if (this->data_reader.frame_format() == FrameFormat::HM && size >= 12 && size <= DATA_FRAME_MAX_SIZE &&
      bytes[0] == 0xA0 && bytes[1] == 0x00) {
    if (size != size_t(bytes[3]) + 6) return false;  // LEN does not match what was written
    std::memcpy(out.raw, bytes, size);
    out.data_length = bytes[3];
    return DataFrameReader::canonicalize_hm_frame(&out, size);
  }

  const uint8_t *payload = bytes;
  size_t payload_size = size;
  bool payload_tu2c = tu2c;

  if (size >= 4 && bytes[0] == 0xF0 && bytes[1] == 0xF0 && bytes[size - 1] == 0xA0) {
    payload = bytes + 2;
    payload_size = size - 3;
    payload_tu2c = true;
  }

  if (payload_size == 0 || payload_size > DATA_FRAME_MAX_SIZE) {
    return false;
  }

  const bool a0 = size >= 4 && bytes[0] == 0xA0 && bytes[1] == 0x00;
  if (a0) {
    payload = bytes + 2;
    payload_size = size - 2;
  }
  std::memcpy(out.raw, payload, payload_size);
  out.set_estia(a0);
  if (a0) out.set_estia_len(payload[1]);
  out.set_tu2c(payload_tu2c);
  const size_t frame_size = a0 ? out.estia_size() : out.size();
  return frame_size != 0 && frame_size == payload_size;
}

void ToshibaAbClimate::track_tx_echo_(const uint8_t *bytes, size_t size) {
  if (this->tx_echo_mismatches_sensor_ == nullptr) return;
  PendingEcho sent{};
  if (!this->build_echo_frame_(bytes, size, this->data_reader.frame_format() == FrameFormat::TU2C, sent.frame)) {
    return;  // not a frame the reader could hand back, so it is not tracked
  }
  sent.sent_ms = millis();
  if (this->pending_echoes_.size() >= MAX_PENDING_ECHOES) {
    this->pending_echoes_.erase(this->pending_echoes_.begin());
    this->tx_echo_mismatches_++;
  }
  this->pending_echoes_.push_back(sent);
}

void ToshibaAbClimate::match_tx_echo_(const DataFrame &received) {
  if (received.hm_crc16_checked() && !received.validate_hm_crc16()) return;
  for (auto it = this->pending_echoes_.begin(); it != this->pending_echoes_.end(); ++it) {
    if (same_wire_frame_(received, it->frame)) {
      this->pending_echoes_.erase(it);  // one received frame answers one send
      return;
    }
  }
}

void ToshibaAbClimate::expire_tx_echoes_() {
  const uint32_t now = millis();
  while (!this->pending_echoes_.empty() && now - this->pending_echoes_.front().sent_ms > ECHO_MATCH_WINDOW_MS) {
    this->pending_echoes_.erase(this->pending_echoes_.begin());
    this->tx_echo_mismatches_++;
  }
}

void ToshibaAbClimate::update_frame_validation_() {
  const bool allow_same = this->autonomous_ && !this->announce_ack_received_;
  this->data_reader.set_allow_same_source_dest(allow_same);
}

void ToshibaAbClimate::confirm_frame_format_(FrameFormat format, const char *reason) {
  if (!this->should_auto_detect_frame_format_()) {
    return;
  }
  this->data_reader.set_frame_format(format);
  this->frame_format_confirmed_ = true;
  this->apply_default_master_address_for_frame_format_();
  const char *fmt = "normal";
  switch (format) {
    case FrameFormat::TU2C: fmt = "tu2c"; break;
    case FrameFormat::A0: fmt = "a0"; break;
    case FrameFormat::HM: fmt = "hm"; break;
    case FrameFormat::ESTIA: fmt = "estia"; break;
    default: fmt = "n"; break;
  }
  ESP_LOGI(TAG, "Auto-detected frame_format=%s (%s)", fmt, reason != nullptr ? reason : "confirmed frame");
}

void ToshibaAbClimate::watch_auto_frame_format_byte_(uint8_t byte) {
  if (!this->should_auto_detect_frame_format_()) {
    return;
  }

  constexpr uint32_t AUTO_A0_BYTE_TIMEOUT_MS = 50;
  if (this->auto_a0_collecting_ && (millis() - this->auto_a0_last_byte_ms_) > AUTO_A0_BYTE_TIMEOUT_MS) {
    this->auto_a0_collecting_ = false;
    this->auto_a0_prefix_match_ = 0;
    this->auto_a0_index_ = 0;
    this->auto_a0_expected_total_ = 0;
  }

  if (!this->auto_a0_collecting_) {
    if (this->auto_a0_prefix_match_ == 1) {
      if (byte == 0x00) {
        this->auto_a0_collecting_ = true;
        this->auto_a0_buffer_[0] = 0xA0;
        this->auto_a0_buffer_[1] = 0x00;
        this->auto_a0_index_ = 2;
        this->auto_a0_expected_total_ = 0;
        this->auto_a0_last_byte_ms_ = millis();
      }
      this->auto_a0_prefix_match_ = 0;
      return;
    }
    if (byte == 0xA0) {
      this->auto_a0_prefix_match_ = 1;
    }
    return;
  }

  this->auto_a0_last_byte_ms_ = millis();
  if (this->auto_a0_index_ >= sizeof(this->auto_a0_buffer_)) {
    this->auto_a0_collecting_ = false;
    this->auto_a0_index_ = 0;
    this->auto_a0_expected_total_ = 0;
    return;
  }

  this->auto_a0_buffer_[this->auto_a0_index_++] = byte;
  if (this->auto_a0_index_ == 4) {
    const uint8_t len = this->auto_a0_buffer_[3];
    this->auto_a0_expected_total_ = len + 6;  // A0:00 prefix + type + len + len-payload + CRC16
    if (this->auto_a0_expected_total_ < 8 || this->auto_a0_expected_total_ > sizeof(this->auto_a0_buffer_)) {
      this->auto_a0_collecting_ = false;
      this->auto_a0_index_ = 0;
      this->auto_a0_expected_total_ = 0;
      return;
    }
  }

  if (this->auto_a0_expected_total_ > 0 && this->auto_a0_index_ >= this->auto_a0_expected_total_) {
    DataFrame candidate{};
    const uint16_t stored = this->auto_a0_expected_total_ - 2;
    for (uint16_t i = 0; i < stored && i < DATA_FRAME_MAX_SIZE; i++) {
      candidate.raw[i] = this->auto_a0_buffer_[i + 2];
    }
    candidate.set_estia(true);
    candidate.set_estia_len(this->auto_a0_buffer_[3]);
    const uint16_t src = (stored > 4) ? ((candidate.raw[3] << 8) | candidate.raw[4]) : 0;
    // An A0:00 frame with a good CRC-16, from anyone: this may be an HM bus, so
    // no classic announce until it is known (see registration_tick_()). Checked
    // here because the reader, still reading classic, stops a byte short.
    if (stored >= 10 && candidate.validate_estia_crc()) this->hm_frame_seen_ = true;
    if (candidate.validate_estia_crc() && src == 0x0800) {
      this->confirm_frame_format_(FrameFormat::A0, "valid A0 frame from master");
    }
    this->auto_a0_collecting_ = false;
    this->auto_a0_index_ = 0;
    this->auto_a0_expected_total_ = 0;
  }
}

bool ToshibaAbClimate::is_hm_wire_frame_from_master_(const DataFrame *frame) const {
  if (frame == nullptr || frame->raw[0] != 0xA0 || frame->raw[1] != 0x00 || frame->data_length < 7) {
    return false;
  }
  const size_t total = frame->size();
  if (total < 12 || frame->raw[4] != 0x00 || frame->raw[9] != 0x00) {
    return false;
  }
  const uint8_t src = frame->raw[6];
  if (src == this->master_address_) {
    return true;
  }
  return this->master_address_auto_ && this->master_address_ == 0x00 && src == 0x00;
}

bool ToshibaAbClimate::maybe_auto_detect_hm_frame_(DataFrame *frame) {
  if (!this->should_auto_detect_frame_format_() || !this->is_hm_wire_frame_from_master_(frame)) {
    return false;
  }
  const uint8_t detected_master = frame->raw[6];
  this->confirm_frame_format_(FrameFormat::HM, "valid HM frame from master");
  if (this->master_address_auto_ && detected_master != this->master_address_) {
    this->master_address_ = detected_master;
  }
  return DataFrameReader::canonicalize_hm_frame(frame, frame->size());
}

bool ToshibaAbClimate::has_bus_quiet_time_elapsed_(uint32_t now) const {
  return (now - this->last_read_millis_) >= FRAME_SEND_MILLIS_FROM_LAST_RECEIVE &&
         (now - this->last_sent_frame_millis_) >= FRAME_SEND_MILLIS_FROM_LAST_SEND;
}

bool ToshibaAbClimate::is_master_keepalive_silence_active_(uint32_t now) const {
  if (!this->last_master_keepalive_ms_.has_value()) return false;
  const uint32_t elapsed = now - *this->last_master_keepalive_ms_;
  // Reserve 4.5-6 seconds after the last observed keep-alive. A new keep-alive
  // resets the phase; a missed one cannot leave transmission blocked forever.
  return elapsed >= ALIVE_MESSAGE_PERIOD_MILLIS - MASTER_KEEPALIVE_SILENCE_MILLIS &&
         elapsed < MASTER_KEEPALIVE_SILENCE_END_MILLIS;
}

bool ToshibaAbClimate::is_initial_frame_send_block_active_(uint32_t now) const {
  return (now - this->boot_millis_) < INITIAL_FRAME_SEND_BLOCK_MILLIS;
}

bool ToshibaAbClimate::has_tu2c_quiet_time_elapsed_(uint32_t now) const {
  return (now - this->last_tu2c_received_frame_millis_) >= TU2C_FRAME_SEND_MILLIS_FROM_LAST_RECEIVE &&
         (now - this->last_tu2c_sent_frame_millis_) >= TU2C_FRAME_SEND_MILLIS_FROM_LAST_SEND;
}


bool ToshibaAbClimate::is_ack_for_pending_command_(const DataFrame *frame) const {
  if (frame == nullptr || !this->last_unconfirmed_command_.has_value()) {
    return false;
  }
  const auto &pending = this->last_unconfirmed_command_.value();

  if (frame->is_tu2c() || pending.is_tu2c()) {
    if (!frame->is_tu2c() || !pending.is_tu2c()) {
      return false;
    }

    if (frame->raw[1] != pending.raw[2] || frame->raw[2] != pending.raw[1]) {
      return false;
    }

    return frame->raw[3] == pending.raw[3] && this->is_tu2c_command_ack_frame_(frame);
  }

  // Broadcast louvre commands are acknowledged by the indoor master.
  const bool is_louvre_command = pending.dest == TOSHIBA_BROADCAST &&
                                 pending.opcode1 == OPCODE_PARAMETER && pending.data_length == 5 &&
                                 pending.data[0] == 0x00 && pending.data[1] == OPCODE2_SET_TEMP_WITH_FAN &&
                                 (pending.data[2] & 0xF8) == 0x20;
  const uint8_t ack_source = is_louvre_command ? this->master_address_ : pending.dest;
  if (frame->source != ack_source || frame->dest != pending.source) {
    return false;
  }

  if (frame->opcode1 != OPCODE_ACK || (frame->data_length != 2 && frame->data_length != 4) ||
      frame->data[0] != this->command_mode_write_ || frame->data[1] != OPCODE2_PARAM_ACK) {
    return false;
  }
  // Some units, e.g. the u-series, ACK with four bytes and echo the command's
  // opcode2 in the last one: 80 A1 00 4C.
  return frame->data_length == 2 || frame->data[3] == pending.data[1];
}

bool ToshibaAbClimate::is_tu2c_command_ack_frame_(const DataFrame *frame) const {
  if (frame == nullptr || !frame->is_tu2c()) {
    return false;
  }

  const size_t size = frame->size();
  if (size < 7) {
    return false;
  }

  return frame->raw[0] == 0x0A && frame->raw[4] == 0x80 && frame->raw[5] == 0xA1;
}

bool ToshibaAbClimate::should_track_tu2c_command_ack_(const DataFrame &frame) const {
  if (!frame.is_tu2c() || frame.size() < 7) {
    return false;
  }

  const bool matches_tu2c_addresses = frame.raw[1] == this->remote_address_ && frame.raw[2] == this->tu2c_master_address_;
  const bool matches_estia_addresses = this->data_reader.frame_format() == FrameFormat::ESTIA &&
                                      frame.raw[1] == this->remote_address_ && frame.raw[2] == this->master_address_;
  if (!matches_tu2c_addresses && !matches_estia_addresses) {
    return false;
  }

  if (frame.raw[4] != 0x01) {
    return false;
  }

  // Track ACKs for TU2C/first-gen Estia write commands.
  return frame.raw[5] == 0x21 || frame.raw[5] == 0x22 || frame.raw[5] == 0x23 || frame.raw[5] == 0x24 ||
         frame.raw[5] == 0x2C || frame.raw[5] == 0x2F;
}

bool ToshibaAbClimate::should_track_command_ack_(const DataFrame &frame) const {
  if (frame.is_tu2c()) {
    return this->should_track_tu2c_command_ack_(frame);
  }

  if (frame.opcode1 != OPCODE_PARAMETER || frame.data_length < 2) {
    return false;
  }

#ifdef USE_TOSHIBA_AB_FUNCTIONS
  if (frame.data[1] == OPCODE2_SAVE)
    return true;  // function switches
#endif
  return frame.data[1] == OPCODE2_SET_POWER || frame.data[1] == OPCODE2_SET_MODE ||
         frame.data[1] == OPCODE2_SET_TEMP_WITH_FAN;
}

void ToshibaAbClimate::handle_pending_command_ack_(const DataFrame *frame) {
  if (!this->last_unconfirmed_command_.has_value()) {
    return;
  }

  if (this->is_ack_for_pending_command_(frame)) {
    if (this->restore_in_flight_)
      this->restore_acked_ = true;
#ifdef USE_TOSHIBA_AB_FUNCTIONS
    this->function_command_acked_(*this->last_unconfirmed_command_);
#endif
    ESP_LOGD(TAG, "Command ACK received for opcode 0x%02X after %u attempt(s)",
             command_opcode_for_ack_log(*this->last_unconfirmed_command_),
             static_cast<unsigned>(this->last_unconfirmed_command_attempts_));
    this->last_unconfirmed_command_.reset();
    this->last_unconfirmed_command_attempts_ = 0;
    this->last_unconfirmed_command_sent_ms_ = 0;
    return;
  }
}

// Mode codes of the AWSU52's commands; nullptr for any other value.
static const char *remote_mode_name(uint8_t mode) {
  return mode == MODE_HEAT       ? "heat"
         : mode == MODE_COOL     ? "cool"
         : mode == MODE_FAN_ONLY ? "fan"
         : mode == MODE_DRY      ? "dry"
         : mode == MODE_AUTO     ? "auto"
                                 : nullptr;
}

RemoteCommandKind describe_remote_command(const DataFrame *frame, char *detail, size_t size) {
  if (size > 0)
    detail[0] = '\0';
  if (frame->opcode1 != OPCODE_PARAMETER || frame->data_length < 3)
    return RemoteCommandKind::OTHER;
  // <mode> <opcode2> <payload ...>, converted HM frames included.
  const uint8_t opcode2 = frame->data[1];
  const uint8_t *p = frame->data + 2;
  const size_t n = frame->data_length - 2;
  if (opcode2 == OPCODE2_SET_TEMP_WITH_FAN && n >= 9 && p[3] == 0x00 &&
      ((p[4] == 0x55 && p[5] == 0x55) || (p[4] == 0x33 && p[5] == 0x33))) {
    // Full state: 4C <b1> <b2> <setpoint> 00 <pair> <x> <x> 55, the pair 55 55
    // or, in fan mode, 33 33. b1: mode in the low three bits, 0x08 setpoint
    // changed, 0x10 fan changed. b2: 0x10 | fan code. The two <x> bytes are
    // leftover buffer bytes of the AWSU52 (from a monitor reply's CRC or a
    // status frame) and mean nothing: they are ignored here, and any frame
    // this component builds in this format must send 00 00.
    const char *mode = remote_mode_name(p[0] & MODE_MASK);
    const uint8_t code = p[1] & 0x0F;
    const char *fan = (p[1] & 0xF0) != 0x10 ? nullptr
                      : code == 2           ? "auto"
                      : code == 3           ? "high"
                      : code == 4           ? "medium"
                      : code == 5           ? "low"
                                            : nullptr;
    char mode_raw[10], fan_raw[10];
    if (mode == nullptr) {
      snprintf(mode_raw, sizeof(mode_raw), "0x%02X", p[0] & MODE_MASK);
      mode = mode_raw;
    }
    if (fan == nullptr) {
      snprintf(fan_raw, sizeof(fan_raw), "0x%02X", p[1]);
      fan = fan_raw;
    }
    snprintf(detail, size, "mode %s, setpoint %.1f °C%s, fan %s%s", mode,
             static_cast<float>(p[2]) / TEMPERATURE_CONVERSION_RATIO - TEMPERATURE_CONVERSION_OFFSET,
             (p[0] & 0x08) ? " (changed)" : "", fan, (p[0] & 0x10) ? " (changed)" : "");
    return RemoteCommandKind::FULL_STATE;
  }
  if (opcode2 == 0x42 && n == 1) {
    const char *mode = remote_mode_name(p[0]);
    if (mode != nullptr)
      snprintf(detail, size, "%s", mode);
    else
      snprintf(detail, size, "0x%02X", p[0]);
    return RemoteCommandKind::MODE;
  }
  if (opcode2 == OPCODE2_SAVE && n >= 2) {
    const char *name = p[0] == 0x04 ? "night operation" : p[0] == 0x01 ? "energy saving"
                       : p[0] == 0x10 ? "soft cooling" : nullptr;
    const uint8_t on_value = p[0] == 0x04 ? 0x20 : p[0] == 0x01 ? 0x01 : 0x80;
    char value[16];
    if (name != nullptr && p[1] == on_value)
      snprintf(value, sizeof(value), "on");
    else if (p[1] == 0x00)
      snprintf(value, sizeof(value), "off");
    else
      snprintf(value, sizeof(value), "value 0x%02X", p[1]);
    if (name != nullptr)
      snprintf(detail, size, "%s %s", name, value);
    else
      snprintf(detail, size, "function 0x%02X %s", p[0], value);
    return RemoteCommandKind::FUNCTION;
  }
  if (opcode2 == 0x07 && n >= 2 && p[0] == 0xC2) {
    snprintf(detail, size, "%u %%", static_cast<unsigned>(p[1]));
    return RemoteCommandKind::ENERGY_SAVING_PERCENT;
  }
  if (opcode2 == 0x41 && n == 1 && (p[0] == 0x02 || p[0] == 0x03))
    return p[0] == 0x03 ? RemoteCommandKind::POWER_ON : RemoteCommandKind::POWER_OFF;
  if (opcode2 == 0x24 && n == 3 && p[0] == 0x03 && p[1] == 0x61 && p[2] == 0x00) {
    snprintf(detail, size, "24 03 61 00");
    return RemoteCommandKind::POWER_RESET;
  }
  return RemoteCommandKind::OTHER;
}

bool is_filter_hours_read(const DataFrame *frame, uint8_t command_mode_read) {
  // <mode> E8 00 01 00 9E.
  if (frame->opcode1 != OPCODE_ERROR_HISTORY || frame->data_length < 6)
    return false;
  return frame->data[0] == command_mode_read && frame->data[1] == 0xE8 && frame->data[3] == 0x01 &&
         frame->data[5] == 0x9E;
}

void log_data_frame(const std::string &msg, const struct DataFrame *frame, size_t length = 0) {
  std::string res;
  char buf[8];

  size_t len = length > 0 ? length : frame->data_length;

  for (size_t i = 0; i < len; i++) {
    if (i > 0) {
      res += ':';
    }

    snprintf(buf, sizeof(buf), "%02X", frame->data[i]);

    if (i == 1) {
      // data[1] in yellow
      res += "\033[33m";
      res += buf;
      res += "\033[0m";
    } else {
      // remaining data bytes in dim grey
      res += "\033[2;37m";
      res += buf;
      res += "\033[0m";
    }
  }

  ESP_LOGD(
    "RX",
    "%s: \033[31m%02X\033[0m:\033[31m%02X\033[0m:\033[32m%02X\033[0m:%02X:%s:%02X",
    msg.c_str(),
    frame->source,
    frame->dest,
    frame->opcode1,
    frame->data_length,
    res.c_str(),
    frame->crc()
  );
}

void log_tu2c_data_frame(const std::string &msg, const struct DataFrame *frame) {
  if (frame == nullptr) return;
  const size_t size = frame->size();
  std::string res;
  res.reserve(size ? (size * 12) : 0);
  char buf[4];
  for (size_t i = 0; i < size; i++) {
    if (i > 0) res += ':';
    std::snprintf(buf, sizeof(buf), "%02X", frame->raw[i]);
    const bool highlight = i == 1 || i == 2 || i == 3 || i == 4 || i == 5;
    if (highlight) {
      res += (i == 1 || i == 2) ? "\033[31m" : "\033[32m";
      res += buf;
      res += "\033[0m";
    } else {
      res += "\033[2;37m";
      res += buf;
      res += "\033[0m";
    }
  }
  ESP_LOGD("RX", "%s: %s", msg.c_str(), res.c_str());
}

void log_raw_data(const std::string& prefix, const uint8_t raw[], size_t size) {
  std::string res;
  res.reserve(size ? (size * 3 - 1) : 0);  // pre-size: "AA:" per byte minus last colon
  char buf[3];
  for (size_t i = 0; i < size; i++) {
    if (i > 0) res += ':';
    std::snprintf(buf, sizeof(buf), "%02X", raw[i]);
    res += buf;
  }
  ESP_LOGV("RX", "%s: %s", prefix.c_str(), res.c_str());
}

std::string frame_to_hex_string(const DataFrame *frame) {
  if (frame == nullptr) {
    return "";
  }

  const size_t size = frame->size();
  std::string payload;
  payload.reserve(size ? (size * 3 - 1) : 0);

  for (size_t i = 0; i < size; i++) {
    if (i > 0) {
      payload += ':';
    }
    char buf[3];
    std::snprintf(buf, sizeof(buf), "%02X", frame->raw[i]);
    payload += buf;
  }

  return payload;
}


void write_set_parameter(struct DataFrame *command, uint8_t remote_address, uint8_t master_address, uint8_t command_mode_read, uint8_t opcode2,
                         uint8_t payload[], size_t payload_size) {
  command->source = remote_address;
  command->dest = master_address;
  command->opcode1 = OPCODE_PARAMETER;
  command->data_length = SET_PARAMETER_PAYLOAD_HEADER_SIZE + payload_size;
  command->data[0] = command_mode_read;
  command->data[1] = opcode2;

  for (size_t i = 0; i < payload_size; i++) {
    command->data[SET_PARAMETER_PAYLOAD_HEADER_SIZE + i] = payload[i];
  }

  command->data[SET_PARAMETER_PAYLOAD_HEADER_SIZE + payload_size] = command->calculate_crc();
}

void write_set_temperature(struct DataFrame *command, uint8_t remote_address, uint8_t master_address, uint8_t command_mode_read, uint8_t opcode2,
                           uint8_t payload[], size_t payload_size) {
  command->source = remote_address;
  command->dest = master_address;
  command->opcode1 = OPCODE_TEMPERATURE;
  command->data_length = SET_PARAMETER_PAYLOAD_HEADER_SIZE + payload_size;
  command->data[0] = command_mode_read;
  command->data[1] = opcode2;

  for (size_t i = 0; i < payload_size; i++) {
    command->data[SET_PARAMETER_PAYLOAD_HEADER_SIZE + i] = payload[i];
  }

  command->data[SET_PARAMETER_PAYLOAD_HEADER_SIZE + payload_size] = command->calculate_crc();
}


void write_set_parameter(struct DataFrame *command, uint8_t remote_address, uint8_t master_address, uint8_t command_mode_read, uint8_t opcode2,
                         uint8_t single_type_payload) {
  uint8_t payload[1] = {single_type_payload};
  write_set_parameter(command, remote_address, master_address, command_mode_read, opcode2, payload, 1);
}

void write_set_parameter_flags(struct DataFrame *command, uint8_t remote_address, uint8_t master_address, uint8_t command_mode_read,
                               const struct TccState *state, uint8_t set_flags, bool hm_variant) {
  // The first six payload bytes are identical in both variants. The HM
  // variant appends three trailing zero bytes that the RBC-ASCU11-E wired
  // remote sends; without them, the AC controller silently rejects the
  // command. Captured form for HM:
  //   4C : <mode|flags> : <fan|mask> : <temp> : 00 : 33 : 33 : 00 : 00 : 00
  if (hm_variant) {
    uint8_t payload[9] = {
        static_cast<uint8_t>(state->mode | set_flags),
        static_cast<uint8_t>(state->fan | get_fan_bit_mask_for_mode(state->mode)),
        temp_celcius_to_payload(state->target_temp),
        EMPTY_DATA,
        get_heat_cool_bits(state->mode),
        get_heat_cool_bits(state->mode),
        EMPTY_DATA,
        EMPTY_DATA,
        EMPTY_DATA,
    };
    write_set_parameter(command, remote_address, master_address, command_mode_read, OPCODE2_SET_TEMP_WITH_FAN, payload, sizeof(payload));
  } else {
    uint8_t payload[6] = {
        static_cast<uint8_t>(state->mode | set_flags),
        static_cast<uint8_t>(state->fan | get_fan_bit_mask_for_mode(state->mode)),
        temp_celcius_to_payload(state->target_temp),
        EMPTY_DATA,
        get_heat_cool_bits(state->mode),
        get_heat_cool_bits(state->mode),
    };
    write_set_parameter(command, remote_address, master_address, command_mode_read, OPCODE2_SET_TEMP_WITH_FAN, payload, sizeof(payload));
  }
}
void write_set_parameter_flags_tu2c(struct DataFrame *command, uint8_t remote_address, uint8_t master_address,
                                       const struct TccState *state, uint8_t set_flags) {
  constexpr uint8_t tu2c_length = 0x10;
  constexpr uint8_t tu2c_header_marker_msb = 0x01;
  constexpr uint8_t tu2c_header_marker_lsb = 0x2C;

  command->set_tu2c(true);
  command->raw[0] = tu2c_length;
  command->raw[1] = remote_address;
  command->raw[2] = master_address;
  command->raw[3] = TU2C_FRAME_MARKER;
  command->raw[4] = tu2c_header_marker_msb;
  command->raw[5] = tu2c_header_marker_lsb;
  command->raw[6] = static_cast<uint8_t>(state->mode | set_flags);
  command->raw[7] = encode_tu2c_fan(state->fan, state->fan_half);
  command->raw[8] = temp_celcius_to_payload(state->target_temp);
  command->raw[9] = EMPTY_DATA;
  command->raw[10] = get_heat_cool_bits(state->mode);
  command->raw[11] = get_heat_cool_bits(state->mode);

  command->raw[12] = calculate_tu2c_crc(command->raw, 12);
}

void write_power_off_tu2c(struct DataFrame *command, uint8_t remote_address, uint8_t master_address) {
  constexpr uint8_t tu2c_length = 0x0B;
  constexpr uint8_t marker_msb = 0x01;
  constexpr uint8_t marker_lsb = 0x21;
  constexpr uint8_t power_off_code = 0x02;

  command->set_tu2c(true);
  command->raw[0] = tu2c_length;
  command->raw[1] = remote_address;
  command->raw[2] = master_address;
  command->raw[3] = TU2C_FRAME_MARKER;
  command->raw[4] = marker_msb;
  command->raw[5] = marker_lsb;
  command->raw[6] = power_off_code;
  command->raw[7] = calculate_tu2c_crc(command->raw, 7);
}
void write_power_on_tu2c(struct DataFrame *command, uint8_t remote_address, uint8_t master_address) {
  // Mirrors the wall remote's power-on frame: 0B:50:90:C0:01:21:03:D0
  constexpr uint8_t tu2c_length = 0x0B;
  constexpr uint8_t marker_msb = 0x01;
  constexpr uint8_t marker_lsb = 0x21;
  constexpr uint8_t power_on_code = 0x03;

  command->set_tu2c(true);
  command->raw[0] = tu2c_length;
  command->raw[1] = remote_address;
  command->raw[2] = master_address;
  command->raw[3] = TU2C_FRAME_MARKER;
  command->raw[4] = marker_msb;
  command->raw[5] = marker_lsb;
  command->raw[6] = power_on_code;
  command->raw[7] = calculate_tu2c_crc(command->raw, 7);
}

void write_set_mode_tu2c(struct DataFrame *command, uint8_t remote_address, uint8_t master_address,
                         const struct TccState *state) {
  // Wall remote mode frames: 0B:50:90:C0:01:22:MM
  // MM = 01 heat, 02 cool, 03 fan_only, 04 dry (matches TccState::mode)
  constexpr uint8_t tu2c_length = 0x0B;
  constexpr uint8_t marker_msb = 0x01;
  constexpr uint8_t marker_lsb = 0x22;

  command->set_tu2c(true);
  command->raw[0] = tu2c_length;
  command->raw[1] = remote_address;
  command->raw[2] = master_address;
  command->raw[3] = TU2C_FRAME_MARKER;
  command->raw[4] = marker_msb;
  command->raw[5] = marker_lsb;
  command->raw[6] = state->mode;
  command->raw[7] = calculate_tu2c_crc(command->raw, 7);
}

void write_set_preset_tu2c(struct DataFrame *command, uint8_t remote_address, uint8_t master_address, uint8_t preset) {
  // Wall remote preset frames: 0B:50:90:C0:01:2F:PP
  // PP = 00 normal, 01 Hi POWER, 03 ECO, 10 QUIET.
  constexpr uint8_t tu2c_length = 0x0B;
  constexpr uint8_t marker_msb = 0x01;
  constexpr uint8_t marker_lsb = 0x2F;

  command->set_tu2c(true);
  command->raw[0] = tu2c_length;
  command->raw[1] = remote_address;
  command->raw[2] = master_address;
  command->raw[3] = TU2C_FRAME_MARKER;
  command->raw[4] = marker_msb;
  command->raw[5] = marker_lsb;
  command->raw[6] = preset;
  command->raw[7] = calculate_tu2c_crc(command->raw, 7);
}

void write_set_parameter_mode(struct DataFrame *command, uint8_t remote_address, uint8_t master_address, uint8_t command_mode_read,
                              const struct TccState *state) {
  write_set_parameter(command, remote_address, master_address, command_mode_read, OPCODE2_SET_MODE, state->mode);
}

void write_set_parameter_power(struct DataFrame *command, uint8_t remote_address, uint8_t master_address, uint8_t command_mode_read,
                               const struct TccState *state) {
  write_set_parameter(command, remote_address, master_address, command_mode_read, OPCODE2_SET_POWER, state->power | 0b0010);
}

void write_set_parameter_vent(struct DataFrame *command, uint8_t remote_address, uint8_t master_address, uint8_t command_mode_read,
                              const struct TccState *state) {
  write_set_parameter(command, remote_address, master_address, command_mode_read, OPCODE2_SET_VENT, state->vent);
}

void write_set_parameter_room_temp(struct DataFrame *command, uint8_t remote_address, uint8_t master_address, uint8_t command_mode_read,
                                   float temperature) {
  // Clamp temperature to a safe range (adjust if needed by protocol)
  float clamped = std::max(0.0f, std::min(temperature, 40.0f));

  // Round to nearest 0.5°C granularity
  float rounded = std::round(clamped * 2.0f) / 2.0f;

  uint8_t room_temp [2] = {0x00, temp_celcius_to_payload(rounded)};

  // Send using existing write_set_temperature
  write_set_temperature(command, remote_address, master_address, command_mode_read, OPCODE2_SENSOR_ROOM_TEMP, room_temp, sizeof(room_temp));
}

void write_read_envelope(DataFrame *cmd, uint8_t remote_address, uint8_t master_address,
                         uint8_t command_mode_read, uint8_t opcode2, const uint8_t payload[], size_t payload_size) {
// Writes a read envelope command
// This is used to read some data from the master unit, but not sensors
// And to send remote PING/KEEP_ALIVE commands
  cmd->source      = remote_address;
  cmd->dest        = master_address;
  cmd->opcode1     = OPCODE_ERROR_HISTORY;             // 0x15
  cmd->data_length = SET_PARAMETER_PAYLOAD_HEADER_SIZE + payload_size;
  cmd->data[0]     = command_mode_read;
  cmd->data[1]     = opcode2;                          // e.g., OPCODE2_PING_PONG (0x0C)

  for (size_t i = 0; i < payload_size; i++)
    cmd->data[SET_PARAMETER_PAYLOAD_HEADER_SIZE + i] = payload[i];

  cmd->data[SET_PARAMETER_PAYLOAD_HEADER_SIZE + payload_size] = cmd->calculate_crc();
}


// Sends room temp to AC unit with the sensor configured in yaml.
// Address 0x42 is reserved by Toshiba for an external room-temperature sensor.
// Keep it independent of the runtime wall-remote address so collision-driven
// remote address changes cannot move temperature reports to another address.
void ToshibaAbClimate::send_remote_temp(float temp_c) {
  // sanity
  if (!std::isfinite(temp_c) || temp_c < -40.0f || temp_c > 80.0f) {
    ESP_LOGW(TAG, "send_remote_temp: invalid temp %.2f°C", temp_c);
    return;
  }

  // Encode raw = (C + OFFSET) * RATIO, mask per protocol
  const uint8_t raw = static_cast<uint8_t>(
      std::lround((temp_c + TEMPERATURE_CONVERSION_OFFSET) * TEMPERATURE_CONVERSION_RATIO));
  const float rounded_temp_c = static_cast<float>(raw) / TEMPERATURE_CONVERSION_RATIO - TEMPERATURE_CONVERSION_OFFSET;
  DataFrame cmd{};
  cmd.source      = TOSHIBA_TEMP_SENSOR;
  cmd.dest        = this->master_address_;  // usually 0x00
  cmd.opcode1     = OPCODE_PARAMETER;       // 0x11
  cmd.data_length = 4;                       // payload: 08 89 <raw> 46

  cmd.data[0] = this->command_mode_read_;
  cmd.data[1] = 0x89;
  cmd.data[2] = raw;   // encoded temperature
  cmd.data[3] = 0x46;


  cmd.data[cmd.data_length] = cmd.calculate_crc();

  ESP_LOGD(TAG, "Sending sensor temperature: %.1f°C", rounded_temp_c);
  this->send_command(cmd);  // enqueue; loop() sends when bus is idle
}



void ToshibaAbClimate::send_ping() { // Sends a PING command to the master unit, command goes into queue, sent when loop() finds it
  // typical: 40:00:15:07:08:0C:81:00:00:48:00:9F
  // where tail = 0x81, 0x00, 0x00, 0x48, 0x00  (matches the reference ping)
  DataFrame cmd{};

  const uint8_t tail[] = { OPCODE2_READ_STATUS, 0x00, 0x00, 0x48, 0x00 };
  write_read_envelope(&cmd, this->remote_address_, this->master_address_, this->command_mode_read_, OPCODE2_PING_PONG, tail, sizeof(tail));
  this->send_command(cmd);
}

void ToshibaAbClimate::send_read_block(uint8_t opcode2, uint16_t start, uint16_t length) {  //used to read a block of data from the master unit
  // 40 00 15 06 08 E8 00 01 00 9E 2C Seems to be sent every 1 min from remote, master answers with some sort of hour counter
  //  this function is also used to construct this frame if in autonomous mode
  DataFrame cmd{};

  // Tail is big-endian: start_hi, start_lo, len_hi, len_lo
  const uint8_t tail[4] = {
    static_cast<uint8_t>((start  >> 8) & 0xFF),
    static_cast<uint8_t>( start        & 0xFF),
    static_cast<uint8_t>((length >> 8) & 0xFF),
    static_cast<uint8_t>( length       & 0xFF),
  };

  write_read_envelope(&cmd, this->remote_address_, this->master_address_, this->command_mode_read_, opcode2, tail, sizeof(tail));
  this->send_command(cmd);  // enqueue; loop() will transmit when bus is idle
}


bool ToshibaAbClimate::is_announce_ack_frame_(const DataFrame *frame) const {
  return frame->size() > 5 && frame->raw[5] == 0x0D;
}

void ToshibaAbClimate::registration_tick_() {
  const FrameFormat format = this->data_reader.frame_format();
  // An HM bus has its own schedule, in hm_announce_step_().
  if (format != FrameFormat::NORMAL &&
      !(format == FrameFormat::TU2C && !this->autonomous_ && this->remote_reannounce_pending_)) {
    return;
  }
  const uint32_t now = millis();
  if (this->remote_reannounce_pending_ &&
      (now - this->remote_reannounce_started_ms_) >= REMOTE_REANNOUNCE_TIMEOUT_MILLIS) {
    this->remote_reannounce_pending_ = false;
    ESP_LOGW(TAG, "Remote address 0x%02X was not registered within %us; stopping re-registration announces",
             this->remote_address_, REMOTE_REANNOUNCE_TIMEOUT_MILLIS / 1000);
  }
  const uint32_t boot_elapsed = now - this->boot_millis_;
  if (this->should_auto_detect_frame_format_() && this->hm_frame_seen_)
    return;  // perhaps an HM bus: nothing classic before it is identified
  if (this->announce_ack_received_ || boot_elapsed < INITIAL_FRAME_SEND_BLOCK_MILLIS ||
      (boot_elapsed >= INITIAL_FRAME_SEND_BLOCK_MILLIS * 2 && !this->remote_reannounce_pending_)) {
    return;
  }
  if (format == FrameFormat::TU2C) {
    this->tu2c_remote_announce();
    return;
  }
  ESP_LOGV(TAG, "Remote announce: sending broadcast announce");
  this->remote_announce();
}

// Our announces still queued, in either framing. With drop, they are removed.
bool __attribute__((noinline)) ToshibaAbClimate::announce_waiting_(bool drop) {
  if (this->raw_write_queue_.empty() && this->write_queue_.empty())
    return false;
  bool found = false;
  const std::vector<uint8_t> hm = this->hm_announce_frame_();
  for (size_t i = this->raw_write_queue_.size(); i > 0; i--) {
    std::vector<uint8_t> raw = std::move(this->raw_write_queue_.front());
    this->raw_write_queue_.pop();
    const bool ours = raw == hm;
    found |= ours;
    if (!ours || !drop) this->raw_write_queue_.push(std::move(raw));
  }
  for (size_t i = this->write_queue_.size(); i > 0; i--) {
    const DataFrame frame = this->write_queue_.front();
    this->write_queue_.pop();
    const bool ours = frame.source == this->remote_address_ && this->is_remote_announce_frame_(&frame);
    found |= ours;
    if (!ours || !drop) this->write_queue_.push(frame);
  }
  return found;
}

void ToshibaAbClimate::restart_announce_rounds_() {
  this->announce_attempt_ = 0;
  this->announcing_ = false;
  this->announce_busy_logged_ = false;
}

// Registration on an HM bus, as a wired remote does it after the unit's power
// returns: up to three HM announces 1 s apart, then three classic ones 0.75 s
// apart for a unit that only knows classic, a 5 s pause, and again until the
// full reply to either arrives; after 80 s a round every 30 s. Called from
// loop(). Spacing counts from when an announce left its queue, so a busy bus
// delays one rather than losing it.
void __attribute__((noinline)) ToshibaAbClimate::hm_announce_step_(uint32_t now) {
  if (this->data_reader.frame_format() != FrameFormat::HM)
    return;
  if (this->announce_ack_received_) {
    if (this->announcing_) {
      this->announce_waiting_(true);
      this->restart_announce_rounds_();
    }
    return;
  }
  if (this->read_only_ || !this->remote_address_available_ || this->is_initial_frame_send_block_active_(now))
    return;
  if (this->announce_waiting_(false)) {
    this->announce_ms_ = now;
    return;
  }
  const uint32_t since = now - this->announce_ms_;
  if (this->announce_attempt_ == 2 * HM_ANNOUNCES_PER_ROUND) {
    const bool early = (now - this->boot_millis_) < INITIAL_FRAME_SEND_BLOCK_MILLIS * 2 ||
                       (this->remote_reannounce_pending_ &&
                        (now - this->remote_reannounce_started_ms_) < REMOTE_REANNOUNCE_TIMEOUT_MILLIS);
    if (early ? since < ANNOUNCE_ROUND_PAUSE_MS : now - this->announce_round_ms_ < ANNOUNCE_SLOW_ROUND_MS)
      return;
    this->announce_attempt_ = 0;
  } else if (this->announce_attempt_ > 0 &&
             since < (this->announce_attempt_ <= HM_ANNOUNCES_PER_ROUND ? HM_ANNOUNCE_SPACING_MS
                                                                       : CLASSIC_ANNOUNCE_SPACING_MS)) {
    return;
  }

  if (this->announce_attempt_ < HM_ANNOUNCES_PER_ROUND) {
    if (!this->enqueue_raw_frame_(this->hm_announce_frame_()))
      return;
  } else {
    const size_t queued = this->write_queue_.size();
    this->send_command(this->classic_announce_frame_());
    if (this->write_queue_.size() == queued)
      return;
  }
  if (this->announce_attempt_ == 0) {
    this->announce_round_ms_ = now;
    this->announce_busy_logged_ = false;
  }
  this->announcing_ = true;
  this->announce_ms_ = now;
  this->announce_attempt_++;
}

// 0x15 from the master. When a registered remote goes silent the u-series
// head probes it (converted HM 03 40 15 02 80 08, three times ~1.2 s apart, then once
// 30 s later) until its queries resume. What a remote answers is unknown,
// so this only logs it.
void __attribute__((noinline)) ToshibaAbClimate::log_master_query_(const DataFrame *frame) {
  if (this->is_presence_probe_(frame)) {
    ESP_LOGD(TAG, "Master presence probe for remote 0x%02X", frame->dest);
    return;
  }
  log_data_frame("MASTER", frame);
}

bool ToshibaAbClimate::is_remote_announce_frame_(const DataFrame *frame) const {
  return frame->opcode1 == OPCODE_ERROR_HISTORY && frame->dest == TOSHIBA_BROADCAST && frame->data_length == 2 &&
         frame->data[1] == 0x0D;
}

void ToshibaAbClimate::handle_remote_address_collision_(uint8_t address, const char *reason) {
  const bool tu2c = this->data_reader.frame_format() == FrameFormat::TU2C;
  const bool estia = this->is_estia_first_gen();
  const bool a0 = this->data_reader.frame_format() == FrameFormat::A0;
  const uint8_t max_address = estia ? TOSHIBA_ESTIA_REMOTE_MAX
                                  : tu2c ? TOSHIBA_TU2C_REMOTE_MAX : TOSHIBA_REMOTE_MAX;
  const uint8_t sensor_address = a0 ? (this->demand_enabled_ ? 0x41 : 0xFF)
                                       : estia ? 0xFF : tu2c ? TOSHIBA_TU2C_TEMP_SENSOR : TOSHIBA_TEMP_SENSOR;
  const uint8_t min_address = estia ? TOSHIBA_ESTIA_REMOTE_DEFAULT
                                  : tu2c ? TOSHIBA_TU2C_REMOTE_DEFAULT : TOSHIBA_REMOTE_DEFAULT;
  if (address < min_address || address > max_address || address == sensor_address) return;
  this->occupied_remote_addresses_.set(address);
  if (!this->remote_address_auto_ || address != this->remote_address_) return;

  const uint8_t old = this->remote_address_;
  uint8_t next = old + 1;
  while (next <= max_address &&
         (next == sensor_address || this->occupied_remote_addresses_.test(next))) {
    next++;
  }
  // Nothing queued under a collided address may be sent after listening ends.
  this->write_queue_ = {};
  this->last_unconfirmed_command_.reset();
  if (this->data_reader.frame_format() == FrameFormat::HM) {
    // Our HM announce waits in the raw queue; other raw frames stay.
    const std::vector<uint8_t> announce = this->hm_announce_frame_();
    std::queue<std::vector<uint8_t>> retained;
    for (; !this->raw_write_queue_.empty(); this->raw_write_queue_.pop()) {
      if (this->raw_write_queue_.front() != announce) retained.push(std::move(this->raw_write_queue_.front()));
    }
    this->raw_write_queue_ = std::move(retained);
  }
  if (a0) {
    // Discard frames carrying the collided controller identity. The separate
    // demand interface uses a fixed address and must retain its heartbeat.
    std::queue<std::vector<uint8_t>> retained;
    while (!this->raw_write_queue_.empty()) {
      auto raw = this->raw_write_queue_.front();
      this->raw_write_queue_.pop();
      if (!this->is_a0_controller_frame_(raw)) retained.push(std::move(raw));
    }
    this->raw_write_queue_ = std::move(retained);
    if (this->is_a0_controller_frame_(this->estia_pending_cmd_)) {
      this->estia_pending_cmd_.clear();
      this->estia_cmd_attempts_ = 0;
    }
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_ = 0xFF;
    this->last_sensor_query_ms_ = 0;
    this->estia_zone1_on_pending_ = false;
    this->estia_mode_after_automatik_.reset();
    this->cancel_timeout("estia_poweron");
  }
  if (next > max_address) {
    this->remote_address_available_ = false;
    this->announce_ack_received_ = false;
    ESP_LOGW(TAG, "No unused remote address remains through 0x%02X; suppressing remote transmissions", max_address);
    return;
  }
  this->remote_address_ = next;
  this->remote_address_available_ = true;
  if (a0) this->estia_source_address_ = next;
  if (estia || a0) {
    ESP_LOGI(TAG, "%s at 0x%02X; switching to remote address 0x%02X", reason, old, next);
    return;
  }
  this->announce_ack_received_ = false;
  this->remote_reannounce_pending_ = true;
  this->restart_announce_rounds_();
  this->remote_reannounce_started_ms_ = millis();
  this->update_frame_validation_();
  ESP_LOGI(TAG, "%s at 0x%02X; switching to remote address 0x%02X and re-registering", reason, old,
           this->remote_address_);

  // A collision is commonly discovered only when the physical controller
  // sends its first periodic frame, after the finite boot announce window has
  // closed. Announce the replacement address immediately; the setup interval
  // retries it until the master acknowledges that address.
  if (this->is_initial_frame_send_block_active_(millis())) return;
  if (tu2c) {
    this->tu2c_remote_announce();
  } else if (this->data_reader.frame_format() != FrameFormat::HM) {
    this->remote_announce();  // HM: the next loop() starts the rounds again.
  }
}

// Classic SRC DST OP LEN MODE DATA.. XOR becomes, in HM,
//   A0 00 OP LEN' 00 (MODE >> 4) SRC (MODE & 0F) DST 00 DATA.. CRC_H CRC_L
// LEN' counts from after itself up to the CRC-16/MCRF4XX, which covers all
// before it. As the wired remote sends them, type 0x17 has a 00 after its first
// data byte, and a monitor query (marker 2C) and type 0x55 one more at the end.
// Not converted: a frame already wrapped, the external sensor's report (0x42,
// never seen in HM) and the classic announce, which is sent for units that only
// know classic.
std::vector<uint8_t> __attribute__((noinline)) ToshibaAbClimate::hm_wire_from_classic_(const DataFrame &frame) {
  std::vector<uint8_t> out;
  const uint8_t len = frame.data_length;
  if (frame.is_tu2c() || frame.is_estia() || len < 2 || len > DATA_FRAME_MAX_SIZE - 16 ||
      (frame.raw[0] == 0xA0 && frame.raw[1] == 0x00) || frame.source == TOSHIBA_TEMP_SENSOR ||
      (frame.dest == TOSHIBA_BROADCAST && frame.opcode1 == OPCODE_ERROR_HISTORY && len == 2 && frame.data[1] == 0x0D))
    return out;
  const bool query = frame.opcode1 == OPCODE_SENSOR_QUERY;
  const bool trailing = (query && len >= 5 && frame.data[4] == 0x2C) || frame.opcode1 == OPCODE_TEMPERATURE;
  out.reserve(len + 13);
  out = {0xA0, 0x00, frame.opcode1, 0x00, 0x00, static_cast<uint8_t>(frame.data[0] >> 4), frame.source,
         static_cast<uint8_t>(frame.data[0] & 0x0F), frame.dest, 0x00};
  for (uint8_t i = 1; i < len; i++) {
    out.push_back(frame.data[i]);
    if (query && i == 1) out.push_back(0x00);
  }
  if (trailing) out.push_back(0x00);
  out[3] = static_cast<uint8_t>(out.size() - 4);
  const uint16_t crc = crc16_mcrf4xx(out.data(), out.size());
  out.push_back(crc >> 8);
  out.push_back(crc & 0xFF);
  return out;
}

// A0 00 15 07 00 00 SRC 00 F0 00 0D + CRC-16, high byte first.
std::vector<uint8_t> ToshibaAbClimate::hm_announce_frame_() const {
  std::vector<uint8_t> raw{0xA0, 0x00, OPCODE_ERROR_HISTORY, 0x07, 0x00, 0x00,
                           this->remote_address_, 0x00, TOSHIBA_BROADCAST, 0x00, 0x0D};
  const uint16_t crc = crc16_mcrf4xx(raw.data(), raw.size());
  raw.push_back(crc >> 8);
  raw.push_back(crc & 0xFF);
  return raw;
}

// Classic: 40:F0:15:02:00:0D:AA
DataFrame ToshibaAbClimate::classic_announce_frame_() const {
  DataFrame cmd{};
  cmd.source = this->remote_address_;
  cmd.dest = TOSHIBA_BROADCAST;
  cmd.opcode1 = OPCODE_ERROR_HISTORY; // 0x15
  cmd.data_length = 2;
  cmd.data[0] = 0x00;
  cmd.data[1] = 0x0D;
  cmd.data[cmd.data_length] = cmd.calculate_crc();
  return cmd;
}

void ToshibaAbClimate::remote_announce() {
  // Build and enqueue a short announce/envelope frame from the remote, in the
  // framing of the bus: u-series masters only answer an HM announce on an HM bus.
  if (this->data_reader.frame_format() == FrameFormat::HM) {
    // The raw queue refuses in read-only mode and during a monitor scan;
    // send_command()'s other guards are repeated here.
    if (this->is_initial_frame_send_block_active_(millis()) || !this->remote_address_available_) return;
    ESP_LOGV(TAG, "remote_announce: enqueuing HM announce");
    this->enqueue_raw_frame_(this->hm_announce_frame_());
    return;
  }
  // Not while auto-detection is open on what may be an HM bus: a unit answers its
  // next ping in classic after a classic announce, which could settle it wrongly.
  if (this->should_auto_detect_frame_format_() && this->hm_frame_seen_) return;
  ESP_LOGV(TAG, "remote_announce: enqueuing announce to broadcast (0x%02X)", TOSHIBA_BROADCAST);
  this->send_command(this->classic_announce_frame_());
}

// Periodic wall-remote temperature report, distinct from the independent
// sensor report sent by send_remote_temp(). Header-only unless explicitly enabled.
void ToshibaAbClimate::send_regular_remote_temperature_() {
  const FrameFormat format = this->data_reader.frame_format();
  const bool tu2c = format == FrameFormat::TU2C;
  if (!tu2c && format != FrameFormat::NORMAL && format != FrameFormat::HM) return;
  if (!this->always_report_temperature_ &&
      this->remote_address_ != (tu2c ? TOSHIBA_TU2C_REMOTE_DEFAULT : TOSHIBA_REMOTE_DEFAULT)) return;
  // Held while the session runs. From the exit marker on it resumes: the
  // master answers it with the status that starts the settle timer.
  if (!tu2c && this->setting_guard_ == SettingGuard::IN_SESSION) {
    ESP_LOGV(TAG, "Regular temperature report held: setting mode active");
    return;
  }

  const bool sensor_reading = this->ext_temp_sensor_ && this->ext_temp_sensor_->has_state() &&
                              std::isfinite(this->ext_temp_sensor_->state);
  float temperature = 20.0f;
  if (tu2c) {
    if (sensor_reading)
      temperature = this->ext_temp_sensor_->state;
    else if (std::isfinite(this->intake_air_temperature_))
      temperature = this->intake_air_temperature_ - 0.5f;
    else if (std::isfinite(this->target_temperature))
      temperature = this->target_temperature;
  } else {
    // Normal/HM: the external sensor if plausible, else TA - 0.5 while the
    // last accepted TA is under 10 minutes old, else the target. Never send
    // a value outside the valid range.
    const float lo = this->intake_air_valid_min_, hi = this->intake_air_valid_max_;
    auto valid = [lo, hi](float t) { return std::isfinite(t) && t >= lo && t <= hi; };
    if (sensor_reading && valid(this->ext_temp_sensor_->state)) {
      temperature = this->ext_temp_sensor_->state;
    } else if (std::isfinite(this->intake_air_temperature_) && this->intake_air_age_ms_() < TA_LAST_GOOD_MAX_AGE_MS &&
               valid(this->intake_air_temperature_ - 0.5f)) {
      temperature = this->intake_air_temperature_ - 0.5f;
    } else if (valid(this->target_temperature)) {
      temperature = this->target_temperature;
    } else {
      ESP_LOGV(TAG, "Regular temperature report skipped: no plausible temperature");
      return;
    }
  }
  const uint8_t raw = temp_celcius_to_payload(temperature);
  DataFrame cmd{};
  if (tu2c) {
    // F0 F0 0D SRC DST C0 61 38 FLAG TEMP 00 CRC A0.
    cmd.set_tu2c(true);
    cmd.raw[0] = 0x0D;
    cmd.raw[1] = this->remote_address_;
    cmd.raw[2] = this->tu2c_master_address_;
    cmd.raw[3] = TU2C_FRAME_MARKER;
    cmd.raw[4] = 0x61;
    cmd.raw[5] = 0x38;
    cmd.raw[6] = 0x01;  // Regular TU2C header-remote report: 61 38 01.
    cmd.raw[7] = raw;
    cmd.raw[8] = 0x00;
    cmd.raw[9] = calculate_tu2c_crc(cmd.raw, 9);
  } else {
    cmd.source = this->remote_address_;
    cmd.dest = this->master_address_;
    cmd.opcode1 = OPCODE_TEMPERATURE;
    cmd.data_length = 5;
    cmd.data[0] = this->command_mode_read_;
    cmd.data[1] = 0x81;
    cmd.data[2] = 0x00;
    cmd.data[3] = raw;
    cmd.data[4] = 0x00;
    cmd.data[cmd.data_length] = cmd.calculate_crc();
  }
  this->send_command(cmd);
}

void ToshibaAbClimate::tu2c_remote_announce() {
  DataFrame cmd{};
  const uint8_t source = this->remote_address_;
  const uint8_t dest = this->tu2c_master_address_;

  cmd.set_tu2c(true);
  cmd.raw[0] = 0x0A;
  cmd.raw[1] = source;
  cmd.raw[2] = dest;
  cmd.raw[3] = TU2C_FRAME_MARKER;
  cmd.raw[4] = 0x49;
  cmd.raw[5] = 0x0D;
  cmd.raw[6] = calculate_tu2c_crc(cmd.raw, 6);

  this->send_command(cmd);
}

void ToshibaAbClimate::tu2c_send_ping() {
  DataFrame cmd{};
  const uint8_t source = this->remote_address_;
  const uint8_t dest = this->tu2c_master_address_;

  cmd.set_tu2c(true);
  cmd.raw[0] = 0x0C;
  cmd.raw[1] = source;
  cmd.raw[2] = dest;
  cmd.raw[3] = TU2C_FRAME_MARKER;
  cmd.raw[4] = 0x41;
  cmd.raw[5] = 0x5C;
  cmd.raw[6] = 0x90;
  cmd.raw[7] = 0xF3;
  cmd.raw[8] = calculate_tu2c_crc(cmd.raw, 8);

  this->send_command(cmd);
}

bool ToshibaAbClimate::is_tu2c_registration_ack_(const DataFrame *frame) const {
  if (frame == nullptr || !frame->is_tu2c()) {
    return false;
  }

  const size_t size = frame->size();
  if (size < 7) {
    return false;
  }

  return frame->raw[1] == this->tu2c_master_address_ && frame->raw[2] == this->remote_address_ &&
         frame->raw[4] == 0x80 && frame->raw[5] == 0x0D;
}

bool ToshibaAbClimate::is_tu2c_registration_query_(const DataFrame &frame) const {
  if (!frame.is_tu2c() || frame.size() < 7) {
    return false;
  }
  return frame.raw[0] == 0x0A && frame.raw[1] == this->remote_address_ && frame.raw[2] == this->tu2c_master_address_ &&
         frame.raw[4] == 0x49 && frame.raw[5] == 0x0D;
}

void ToshibaAbClimate::add_polled_sensor(uint8_t id, float scale, uint32_t interval_ms, sensor::Sensor *sensor,
                                         uint8_t mode, ReadSource source, uint8_t first_byte, uint8_t byte_count) {
  const size_t sensor_index = this->polled_sensors_.size();
  PolledSensor ps{id, static_cast<MonitorScale>(mode), {}, scale, interval_ms, sensor};
  ps.source = source;
  ps.first_byte = first_byte;
  ps.byte_count = byte_count;
  this->polled_sensors_.push_back(ps);

  // Schedule this sensor's periodic query.
  // The periodic interval just appends the sensor ID to the pending queue;
  // the actual 0x17 frame is dispatched serially from drain_sensor_query_queue_()
  // so that short-form 0x1A replies (which carry no sensor ID) can be
  // attributed unambiguously to the most recently sent query.
  //
  // Do not start all pollers immediately after boot: ESP8266 Wi-Fi/API
  // reconnect plus software-serial RX is watchdog-sensitive. Start polling
  // after a grace period and stagger each sensor so the first burst cannot
  // swamp the bus or the API connection.
  if (interval_ms > 0) {
    const uint32_t first_poll_delay_ms = 15000 + static_cast<uint32_t>(sensor_index) * 2000;
    this->set_timeout(first_poll_delay_ms, [this, id, source, interval_ms]() {
      this->enqueue_sensor_query_(id, source);
      this->set_interval(interval_ms, [this, id, source]() { this->enqueue_sensor_query_(id, source); });
    });
  }
  
    // Ensure the read-only switch reports its initial state to Home Assistant
    if (this->read_only_switch_)
      this->read_only_switch_->publish_state(this->read_only_);
}

// Back-off state of a monitor code: TA (0x02) has its own, other codes use
// their first `sensors:` entry, as E8 numbers do. nullptr for an unconfigured code.
MonitorBackoff *ToshibaAbClimate::monitor_backoff_(uint8_t id, ReadSource source) {
  if (id == 0x02 && source == ReadSource::MONITOR)
    return &this->intake_air_backoff_;
  for (auto &ps : this->polled_sensors_) {
    if (ps.is(id, source))
      return &ps.backoff;
  }
  return nullptr;
}

bool ToshibaAbClimate::enqueue_sensor_query_(uint8_t id, ReadSource source) {
  if (this->read_only_) return false;
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  if (!this->scan_queue_open_()) return false;  // regular polling is paused during a scan
#endif
  if (source != ReadSource::MONITOR && this->e8_refused_()) return false;
  // 0xFF clears the outdoor unit's check code on an HM bus: never poll it.
  if (id == MONITOR_CODE_CLEAR_CHECK_CODE && this->data_reader.frame_format() == FrameFormat::HM) {
    ESP_LOGW(TAG, "Monitor code 0xFF clears the outdoor unit's check code; not queried");
    return false;
  }

  // A code that keeps answering A2 is asked at most every 30 minutes.
  MonitorBackoff *backoff = this->monitor_backoff_(id, source);
  if (backoff != nullptr && backoff->misses >= MONITOR_BACKOFF_MISSES) {
    const uint32_t now = millis();
    if (now - backoff->last_poll_ms < MONITOR_BACKOFF_INTERVAL_MS) return false;
    backoff->last_poll_ms = now;
  }

  return this->push_sensor_query_(id, source);
}

bool ToshibaAbClimate::query_waiting_(uint8_t id, ReadSource source) const {
  if (this->sensor_query_outstanding_ && this->last_sensor_query_id_ == id &&
      this->last_sensor_query_source_ == source) return true;
  constexpr uint8_t mask = MAX_PENDING_SENSOR_QUERIES - 1;
  for (uint8_t i = 0; i < this->pending_count_; i++) {
    const uint8_t slot = (this->pending_head_ + i) & mask;
    if (this->pending_sensor_queries_[slot] == id && this->pending_sources_[slot] == source) return true;
  }
  return false;
}

bool ToshibaAbClimate::push_sensor_query_(uint8_t id, ReadSource source) {
  // Skip if this question is already out or pending: the next interval will retry.
  if (this->query_waiting_(id, source)) return false;
  if (this->pending_count_ >= MAX_PENDING_SENSOR_QUERIES) {
    ESP_LOGW(TAG, "Sensor query queue full; dropping query for 0x%02X", id);
    return false;
  }
  const uint8_t tail = (this->pending_head_ + this->pending_count_) & (MAX_PENDING_SENSOR_QUERIES - 1);
  this->pending_sensor_queries_[tail] = id;
  this->pending_sources_[tail] = source;
  this->pending_count_++;
  return true;
}

// E8 is asked on classic and HM buses only. True once the bus has turned out
// to be another kind; false while frame_format: auto is still open.
bool ToshibaAbClimate::e8_refused_() {
  const FrameFormat format = this->data_reader.frame_format();
  if (!this->frame_format_confirmed_ || format == FrameFormat::NORMAL || format == FrameFormat::HM) return false;
  if (!this->e8_refused_logged_) {
    this->e8_refused_logged_ = true;
    ESP_LOGW(TAG, "sensors: E8 entries need a classic (Normal) or HM bus; they are not read on this one");
  }
  return true;
}

// The three bytes before the number are fixed, 00 01 00 indoors and 00 00 00
// outdoors: nothing else has been tried. The indoor question is
// send_read_block()'s, built here to keep a second DataFrame off the stack.
void __attribute__((noinline)) ToshibaAbClimate::send_e8_query_(uint8_t id, ReadSource source) {
  this->last_sensor_query_id_ = id;
  this->last_sensor_query_source_ = source;
  this->sensor_query_outstanding_ = true;
  this->last_sensor_query_ms_ = millis();
  DataFrame cmd{};
  if (source == ReadSource::E8) {
    const uint8_t tail[] = {0x00, 0x01, 0x00, id};
    write_read_envelope(&cmd, this->remote_address_, this->master_address_, this->command_mode_read_, MARKER_E8, tail,
                        sizeof(tail));
  } else {
    cmd.source = this->remote_address_;
    cmd.dest = this->master_address_;
    cmd.opcode1 = OPCODE_SENSOR_QUERY;
    cmd.data_length = 9;  // one more than a monitor query
    const uint8_t payload[] = {this->command_mode_read_, 0x80, 0xEF, 0x00, MARKER_E8, 0x00, 0x00, 0x00, id};
    std::memcpy(cmd.data, payload, sizeof(payload));
    cmd.data[cmd.data_length] = cmd.calculate_crc();
  }
  this->send_command(cmd);
}

#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
// The size byte is 80 plus the number of bytes, minus 1:
//   indoor   15  08 0C <size> 00 <hi> <lo> 00
//   outdoor  17  08 80 EF 00 0C <size> 00 <hi> <lo> 00
void __attribute__((noinline)) ToshibaAbClimate::send_memory_query_() {
  const MonitorScan &s = this->scan_;
  const uint8_t size = 0x80 + s.memory_want - 1;
  const uint8_t hi = s.memory_at >> 8, lo = s.memory_at & 0xFF;
  this->last_sensor_query_ms_ = millis();
  DataFrame cmd{};
  if (s.source == ReadSource::E8) {
    const uint8_t tail[] = {size, 0x00, hi, lo, 0x00};
    write_read_envelope(&cmd, this->remote_address_, this->master_address_, this->command_mode_read_, MARKER_MEMORY,
                        tail, sizeof(tail));
  } else {
    cmd.source = this->remote_address_;
    cmd.dest = this->master_address_;
    cmd.opcode1 = OPCODE_SENSOR_QUERY;
    cmd.data_length = 10;
    const uint8_t payload[] = {this->command_mode_read_, 0x80, 0xEF, 0x00, MARKER_MEMORY, size, 0x00, hi, lo, 0x00};
    std::memcpy(cmd.data, payload, sizeof(payload));
    cmd.data[cmd.data_length] = cmd.calculate_crc();
  }
  this->send_command(cmd);
}

// The answer to the memory scan's question, if this is it:
//   indoor   18  80 0C <bytes> 00 <hi> <lo> 00           80 A2|A3 00 0C
//   outdoor  1A  80 EF 80 00 0C <bytes> 00 <hi> <lo> 00  80 EF 80 00 A2|A3 00 0C
// A value counts only with the address and the number of bytes asked for. A
// refusal names neither, so it is taken only while the question is out.
bool __attribute__((noinline)) ToshibaAbClimate::memory_answer_(const DataFrame *frame) {
  const MonitorScan &s = this->scan_;
  if (!this->scan_holds_queue_() || s.kind != ScanKind::MEMORY || !s.awaiting || this->setting_guard_active_())
    return false;
  const bool indoor = s.source == ReadSource::E8;
  if (frame->opcode1 != (indoor ? OPCODE_ACK : OPCODE_SENSOR_VALUE) || frame->source != this->master_address_ ||
      frame->dest != this->remote_address_ || frame->data[0] != this->command_mode_write_)
    return false;
  // From the byte that is 0C, A2 or A3 on.
  const uint8_t skip = indoor ? 1 : 4;
  if (frame->data_length <= skip || (!indoor && (frame->data[1] != 0xEF || frame->data[2] != this->command_mode_write_ ||
                                                 frame->data[3] != 0x00)))
    return false;
  const uint8_t *d = frame->data + skip;
  const uint8_t len = frame->data_length - skip;
  if (d[0] == 0xA2 || d[0] == 0xA3) {
    if (len < 3 || d[1] != 0x00 || d[2] != MARKER_MEMORY)
      return false;
    this->memory_result_(d[0] == 0xA2 ? ReadStatus::NOT_AVAILABLE : ReadStatus::BUSY, nullptr);
    return true;
  }
  const uint8_t n = s.memory_want;
  if (len != n + 5 || d[0] != MARKER_MEMORY || d[n + 1] != 0x00 || d[n + 2] != (s.memory_at >> 8) ||
      d[n + 3] != (s.memory_at & 0xFF) || d[n + 4] != 0x00)
    return false;
  this->memory_result_(ReadStatus::VALUE, d + 1);
  return true;
}
#endif

void ToshibaAbClimate::send_sensor_query(uint8_t sensor_id, ReadSource source) {
  if (source != ReadSource::MONITOR) {
    this->send_e8_query_(sensor_id, source);
    return;
  }
  this->last_sensor_query_source_ = source;
  if (this->data_reader.frame_format() == FrameFormat::TU2C) {
    DataFrame cmd{};
    cmd.set_tu2c(true);
    cmd.raw[0] = 0x0C;
    cmd.raw[1] = this->remote_address_;
    cmd.raw[2] = this->tu2c_master_address_;
    cmd.raw[3] = TU2C_FRAME_MARKER;
    cmd.raw[4] = 0x41;
    cmd.raw[5] = 0x5C;
    cmd.raw[6] = 0x90;
    cmd.raw[7] = sensor_id;
    cmd.raw[8] = calculate_tu2c_crc(cmd.raw, 8);
    this->last_sensor_query_id_ = sensor_id;
    this->sensor_query_outstanding_ = true;
    this->last_sensor_query_ms_ = millis();
    this->send_command(cmd);
    return;
  }
  if (this->data_reader.frame_format() == FrameFormat::ESTIA) {
    this->last_sensor_query_id_ = sensor_id;
    this->sensor_query_outstanding_ = true;
    this->last_sensor_query_ms_ = millis();
    this->send_estia_first_gen_request_data(sensor_id);
    return;
  }

  if (this->data_reader.frame_format() == FrameFormat::A0) {
    const uint16_t src = this->estia_source_address_;
    const uint16_t dst = this->estia_master_address_;
    // A0 service-code query: two-byte addresses and CRC-16 over the complete prefixed frame.
    uint8_t frame[] = {
      0xA0, 0x00, 0x17, 0x0F, 0x00,
      static_cast<uint8_t>(src >> 8), static_cast<uint8_t>(src),
      static_cast<uint8_t>(dst >> 8), static_cast<uint8_t>(dst),
      0x00, 0x80, 0x00, 0xEF, 0x00, 0x2C, 0x08, 0x00, sensor_id, 0x00,
      0x00, 0x00,
    };
    const size_t crc_offset = sizeof(frame) - 2;
    const uint16_t crc = estia_crc16(frame, crc_offset);
    frame[crc_offset] = static_cast<uint8_t>(crc >> 8);
    frame[crc_offset + 1] = static_cast<uint8_t>(crc);

    this->last_sensor_query_id_ = sensor_id;
    this->sensor_query_outstanding_ = true;
    this->last_sensor_query_ms_ = millis();
    ESP_LOGV(TAG, "TX: A0 sensor query id=0x%02X from 0x%04X to 0x%04X", sensor_id, src, dst);
    log_raw_data("Estia TX", frame, sizeof(frame));
    this->enqueue_raw_frame_(std::vector<uint8_t>(frame, frame + sizeof(frame)));
    return;
  }

  DataFrame cmd{};
  cmd.source      = this->remote_address_;           // 0x40
  cmd.dest        = this->master_address_;    // usually 0x00
  cmd.opcode1     = OPCODE_SENSOR_QUERY;      // 0x17
  cmd.data_length = 8;

  // Payload (common pattern observed in this family):
  // 08 80 EF 00 2C 08 00 <id>
  cmd.data[0] = this->command_mode_read_;   // READ
  cmd.data[1] = 0x80;
  cmd.data[2] = 0xEF;
  cmd.data[3] = 0x00;
  cmd.data[4] = 0x2C;   // sensor/value table marker
  cmd.data[5] = this->command_mode_read_;
  cmd.data[6] = 0x00;
  cmd.data[7] = sensor_id;
  
  cmd.data[cmd.data_length] = cmd.calculate_crc();
  this->last_sensor_query_id_ = sensor_id; // <-- for short replies
  this->sensor_query_outstanding_ = true;
  this->last_sensor_query_ms_     = millis();  // timestamp for timeout handling


  this->send_command(cmd);  // enqueue; loop() will transmit when idle
}


// The conditions under which send_command() drops a question, without its log
// lines: the boot listening period, no address yet, and not yet registered.
bool ToshibaAbClimate::query_send_blocked_() const {
  if (this->read_only_) return true;
  const FrameFormat format = this->data_reader.frame_format();
  const bool classic = format == FrameFormat::NORMAL || format == FrameFormat::HM;
  if ((classic || format == FrameFormat::TU2C || format == FrameFormat::ESTIA) &&
      (this->is_initial_frame_send_block_active_(millis()) || !this->remote_address_available_))
    return true;
  if (this->autonomous_ && format == FrameFormat::TU2C && !this->announce_ack_received_)
    return true;
  return classic && this->awaiting_registration_();
}

void ToshibaAbClimate::drain_sensor_query_queue_() {
  // sensor_query_outstanding_ is cleared by process_sensor_value_() on a
  // matching reply, or by the sensor-query timeout watchdog if a reply never
  // arrives — so a stuck query never deadlocks the queue.
  if (this->sensor_query_outstanding_) return;
  if (this->pending_count_ == 0) return;
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  if (this->scan_holds_queue_()) return;
#endif
  if (this->write_queue_.size() >= WRITE_QUEUE_THROTTLE) return;
  // Before registration send_command() drops it: it waits in the queue.
  if (this->query_send_blocked_()) return;
  // One Normal/HM query at a time, and no more often than every 1 s; none
  // during a setting session or for 60 s after an A3 (busy) reply. Pending
  // queries wait.
  const FrameFormat format = this->data_reader.frame_format();
  if (format == FrameFormat::NORMAL || format == FrameFormat::HM) {
    const uint32_t now = millis();
    if (now - this->last_sensor_query_ms_ < MONITOR_QUERY_SPACING_MS || this->setting_guard_active_() ||
        this->monitor_busy_active_(now) || this->restore_in_flight_)
      return;
  }

  const uint8_t next = this->pending_sensor_queries_[this->pending_head_];
  const ReadSource source = this->pending_sources_[this->pending_head_];
  this->pending_head_ = (this->pending_head_ + 1) & (MAX_PENDING_SENSOR_QUERIES - 1);
  this->pending_count_--;
  if (source != ReadSource::MONITOR) {
    if (this->e8_refused_()) return;
    if (!this->frame_format_confirmed_) {
      // auto, bus not identified yet: to the back, so monitor codes aren't held up.
      this->enqueue_sensor_query_(next, source);
      return;
    }
  }
  this->send_sensor_query(next, source);
}


void ToshibaAbClimate::publish_polled_sensor_value_(uint8_t id, uint16_t raw, bool signed_value) {
  // On an HM bus a classic-framed reply carries the same monitor value as an
  // HM-wrapped one; other formats, and the legacy unit, keep the classic
  // decoding.
  if (this->data_reader.frame_format() == FrameFormat::HM && this->monitor_unit_ != MonitorUnit::LEGACY) {
    this->publish_hm_monitor_value_(id, raw);
    return;
  }
  const float value =
      signed_value || id == 0x02 ? static_cast<float>(static_cast<int16_t>(raw)) : static_cast<float>(raw);
  this->publish_polled_sensor_state_(id, value);
  ESP_LOGD(TAG, "Sensor id=0x%02X raw=0x%04X -> %.3f", id, raw, value);
}

void ToshibaAbClimate::publish_polled_sensor_state_(uint8_t id, float value) {
  if (id == 0x02) {
    this->intake_air_backoff_.misses = 0;
    // Always published; the checks only decide what the regular temperature
    // report may send back to the unit. TU2C keeps its unfiltered TA there too.
    if (this->data_reader.frame_format() == FrameFormat::TU2C || this->accept_intake_air_(value, 0))
      this->intake_air_temperature_ = value;
    if (this->intake_air_temperature_sensor_ != nullptr)
      this->intake_air_temperature_sensor_->publish_state(value);
  }
  for (auto &ps : this->polled_sensors_) {
    if (!ps.is(id))
      continue;
    ps.backoff.misses = 0;  // any value ends the A2 back-off
    if (ps.sensor != nullptr && this->accept_polled_value_(ps, value * ps.scale, 0, false))
      ps.sensor->publish_state(value * ps.scale);
  }
}

// TA plausibility (Normal/HM): valid range, then a jump filter. A step of
// more than 8 °C from the last accepted value is held and accepted only if
// the next reading is within 1 °C of it. This guards intake_air_temperature_,
// the value the regular temperature report sends back to the unit: rejected or
// held readings don't replace it. They are still published. The first
// rejection of an episode logs at INFO, repeats at VERBOSE.
bool ToshibaAbClimate::accept_intake_air_(float value, uint16_t raw) {
  const char *why = nullptr;
  if (!std::isfinite(value)) {
    why = "not available";
  } else if (value < this->intake_air_valid_min_ || value > this->intake_air_valid_max_) {
    why = "outside the valid range";
  } else if (std::isfinite(this->intake_air_temperature_) &&
             std::fabs(value - this->intake_air_temperature_) > TA_JUMP_HOLD_C) {
    if (std::isfinite(this->intake_air_held_) && std::fabs(value - this->intake_air_held_) <= TA_JUMP_CONFIRM_C) {
      why = nullptr;  // The step is confirmed.
    } else {
      this->intake_air_held_ = value;
      why = "a jump, held for confirmation";
    }
  }
  if (why != nullptr) {
    if (!this->intake_air_rejecting_) {
      ESP_LOGI(TAG, "TA (0x02) raw=0x%04X %.1f °C not used for the temperature report: %s", raw, value, why);
    } else {
      ESP_LOGV(TAG, "TA (0x02) raw=0x%04X %.1f °C not used for the temperature report: %s", raw, value, why);
    }
    this->intake_air_rejecting_ = true;
    return false;
  }
  this->intake_air_held_ = NAN;
  this->intake_air_rejecting_ = false;
  this->intake_air_good_ms_ = millis();
  return true;
}

// The FF E1 sentinel (HM temperature codes) and the entry's optional
// valid_range. Logged like TA: INFO once per episode, then VERBOSE.
bool ToshibaAbClimate::accept_polled_value_(PolledSensor &ps, float value, uint32_t raw, bool sentinel) {
  const bool below = std::isfinite(ps.valid_min) && value < ps.valid_min;
  const bool above = std::isfinite(ps.valid_max) && value > ps.valid_max;
  if (!sentinel && !below && !above) {
    ps.rejecting = false;
    return true;
  }
  if (!ps.rejecting) {
    ESP_LOGI(TAG, "Sensor 0x%02X raw=0x%04X %.1f rejected: %s", ps.id, static_cast<unsigned>(raw), value,
             sentinel ? "not available (FF E1)" : "outside valid_range");
  } else {
    ESP_LOGV(TAG, "Sensor 0x%02X raw=0x%04X rejected", ps.id, static_cast<unsigned>(raw));
  }
  ps.rejecting = true;
  return false;
}

// Publish an HM monitor reply to TA and every `sensors:` entry for `id`, each
// with its own scale, and end any A2 back-off for the code.
void ToshibaAbClimate::publish_hm_monitor_value_(uint8_t id, uint16_t raw) {
  const MonitorUnit unit = this->monitor_unit_;
  // TA is a temperature, so FF E1 means "not available" and is never
  // published. Any other value is; only one that passes the TA plausibility
  // checks is stored for the regular temperature report.
  const bool ta_missing = id == 0x02 && raw == MONITOR_TEMPERATURE_SENTINEL;
  if (id == 0x02) {
    this->intake_air_backoff_.misses = 0;
    const float ta = hm_monitor_temperature(raw, unit);
    if (this->accept_intake_air_(ta_missing ? NAN : ta, raw))
      this->intake_air_temperature_ = ta;
    if (!ta_missing && this->intake_air_temperature_sensor_ != nullptr)
      this->intake_air_temperature_sensor_->publish_state(ta);
  }
  for (auto &ps : this->polled_sensors_) {
    if (!ps.is(id))
      continue;
    ps.backoff.misses = 0;
    const MonitorScale scale =
        ps.mode != MonitorScale::AUTO
            ? ps.mode
            : (this->monitor_code_table_vrf_ ? hm_monitor_default_scale(id) : hm_monitor_generic_scale(id));
    const float value = ps.mode == MonitorScale::AUTO ? hm_monitor_value(scale, raw, unit) * ps.scale
                                                      : hm_monitor_value(scale, raw, unit);
    const bool sentinel = scale == MonitorScale::TEMPERATURE && raw == MONITOR_TEMPERATURE_SENTINEL;
    if (!ta_missing && this->accept_polled_value_(ps, value, raw, sentinel) && ps.sensor != nullptr)
      ps.sensor->publish_state(value);
  }
  ESP_LOGD(TAG, "Monitor id=0x%02X raw=0x%04X (HM)", id, raw);
}

// E8 answer: 1 to 6 bytes, unsigned, high byte first. Each entry takes its own.
void __attribute__((noinline)) ToshibaAbClimate::publish_e8_value_(uint8_t id, ReadSource source,
                                                                   const uint8_t *bytes, uint8_t len) {
  char hex[2 * 16 + 1] = "";
  for (uint8_t i = 0; i < len && i < 16; i++) snprintf(hex + 2 * i, 3, "%02X", bytes[i]);
  ESP_LOGD(TAG, "%s id=0x%02X raw=%s", read_source_log_name(source), id, hex);
  for (auto &ps : this->polled_sensors_) {
    if (!ps.is(id, source))
      continue;
    ps.backoff.misses = 0;
    // Without byte_count: the whole answer, up to four bytes, from first_byte on.
    const bool whole = ps.byte_count == 0;
    const uint8_t count = !whole ? ps.byte_count : len > ps.first_byte ? len - ps.first_byte : 0;
    if (count == 0 || ps.first_byte + count > len || (whole && len > 4)) {
      if (!ps.misfit_warned)
        ESP_LOGW(TAG, "%s id=0x%02X: the answer has %u bytes, which doesn't fit first_byte: %u, byte_count: %u; "
                      "not published", read_source_log_name(source), id, len, ps.first_byte, ps.byte_count);
      ps.misfit_warned = true;
      continue;
    }
    uint32_t raw = 0;
    for (uint8_t i = 0; i < count; i++) raw = (raw << 8) | bytes[ps.first_byte + i];
    const float value = ps.mode == MonitorScale::TEMPERATURE ? e8_temperature(static_cast<uint8_t>(raw))
                        : ps.mode == MonitorScale::DIV10     ? static_cast<float>(raw) / 10.0f
                                                             : static_cast<float>(raw) * ps.scale;
    if (this->accept_polled_value_(ps, value, raw, false) && ps.sensor != nullptr)
      ps.sensor->publish_state(value);
  }
}

// An 18 or 1A from the master, if it answers the outstanding E8 question:
//   indoor   18  80 E8 00 01 00 <bytes>           80 A2|A3 00 E8
//   outdoor  1A  80 EF 80 00 E8 00 00 00 <bytes>  80 EF 80 00 A2|A3 [00 E8]
// It names the kind of question, never the number.
bool __attribute__((noinline)) ToshibaAbClimate::take_e8_answer_(const DataFrame *frame) {
  const ReadSource source = this->last_sensor_query_source_;
  if (!this->sensor_query_outstanding_ || source == ReadSource::MONITOR ||
      frame->opcode1 != (source == ReadSource::E8 ? OPCODE_ACK : OPCODE_SENSOR_VALUE) ||
      frame->source != this->master_address_ || frame->dest != this->remote_address_ ||
      frame->data[0] != this->command_mode_write_)
    return false;
  // From the byte that is E8, A2 or A3 on.
  const uint8_t skip = source == ReadSource::E8 ? 1 : 4;
  if (frame->data_length <= skip || (skip == 4 && (frame->data[1] != 0xEF || frame->data[2] != this->command_mode_write_ ||
                                                   frame->data[3] != 0x00)))
    return false;
  const uint8_t *d = frame->data + skip;
  const uint8_t len = frame->data_length - skip;
  const uint8_t id = this->last_sensor_query_id_;
  const bool refused = d[0] == 0xA2 || d[0] == 0xA3;
  if (refused) {
    // Indoors a refusal always names E8; a 1A may end at the A2.
    if (len >= 3 ? d[1] != 0x00 || d[2] != MARKER_E8 : source == ReadSource::E8)
      return false;
  } else if (len < 5 || d[0] != MARKER_E8 || d[1] != 0x00 || d[2] != (source == ReadSource::E8 ? 0x01 : 0x00) ||
             d[3] != 0x00) {
    return false;
  }
  this->sensor_query_outstanding_ = false;
  this->last_sensor_query_id_ = 0xFF;
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  if (this->scan_.active && this->scan_.awaiting && !this->setting_guard_active_()) {
    this->scan_answer_(d[0] == 0xA3 ? ReadStatus::BUSY : refused ? ReadStatus::NOT_AVAILABLE : ReadStatus::VALUE,
                       refused ? nullptr : d + 4, refused ? 0 : len - 4);
    return true;
  }
#endif
  if (this->setting_guard_active_()) {
    ESP_LOGV(TAG, "%s id=0x%02X dropped during setting mode", read_source_log_name(source), id);
  } else if (d[0] == 0xA3) {
    this->note_monitor_busy_(id, source);
  } else if (refused) {
    this->note_sensor_not_available_(id, source);
  } else {
    this->publish_e8_value_(id, source, d + 4, len - 4);
  }
#ifdef USE_TOSHIBA_AB_WATCH
  if (!this->setting_guard_active_())
    this->watch_answer_(source, id,
                        d[0] == 0xA3 ? ReadStatus::BUSY : refused ? ReadStatus::NOT_AVAILABLE : ReadStatus::VALUE,
                        refused ? nullptr : d + 4, refused ? 0 : len - 4);
#endif
  return true;
}

// Every 1A from the master outside a scan. One that carries or refuses
// something other than a monitor value is no monitor query's answer, and
// leaves the outstanding question waiting.
void __attribute__((noinline)) ToshibaAbClimate::process_sensor_answer_(const DataFrame *frame) {
  if (this->take_e8_answer_(frame))
    return;
  const uint8_t *d = frame->data;
  if (!this->is_dn_reply_(frame) && frame->data_length >= 5 && d[0] == this->command_mode_write_ && d[1] == 0xEF &&
      d[2] == this->command_mode_write_ && d[3] == 0x00) {
    const bool refused = d[4] == 0xA2 || d[4] == 0xA3;
    const uint8_t marker = !refused ? d[4] : frame->data_length >= 7 ? d[6] : MARKER_MONITOR;
    // An A3 can also answer a power restore, whatever it names other than E8.
    const bool restore = this->restore_in_flight_ && d[4] == 0xA3 && marker != MARKER_E8;
    if (marker != MARKER_MONITOR && !restore) {
      ESP_LOGV(TAG, "0x1A with marker 0x%02X ignored: not a monitor reply", marker);
      return;
    }
  }
#ifdef USE_TOSHIBA_AB_WATCH
  this->watch_monitor_answer_(frame);
#endif
  if (!this->sensor_query_outstanding_ || this->last_sensor_query_source_ == ReadSource::MONITOR) {
    this->process_sensor_value_(frame);
    return;
  }
  // A monitor reply while an E8 question waits: handled as with no monitor
  // query outstanding, and the E8 question goes on waiting.
  const uint8_t id = this->last_sensor_query_id_;
  this->sensor_query_outstanding_ = false;
  this->last_sensor_query_id_ = 0xFF;
  this->process_sensor_value_(frame);
  this->sensor_query_outstanding_ = true;
  this->last_sensor_query_id_ = id;
}

// An A2 reply means the unit has no reading for this ID (for example a
// sensor the unit does not have). Nothing is published and it is not an
// error. After MONITOR_BACKOFF_MISSES in a row the code is polled at most
// every 30 minutes until it answers again.
void ToshibaAbClimate::note_sensor_not_available_(uint8_t id, ReadSource source) {
  const char *what = read_source_log_name(source);
  MonitorBackoff *backoff = this->monitor_backoff_(id, source);
  if (backoff == nullptr) {
    ESP_LOGV(TAG, "%s id=0x%02X not available (A2)", what, id);
    return;
  }
  if (backoff->misses < UINT8_MAX)
    backoff->misses++;
  if (backoff->misses == MONITOR_BACKOFF_MISSES) {
    backoff->last_poll_ms = millis();
    ESP_LOGI(TAG, "%s id=0x%02X not available (A2 %u times); polling it every %u min", what, id,
             MONITOR_BACKOFF_MISSES, static_cast<unsigned>(MONITOR_BACKOFF_INTERVAL_MS / 60000));
  } else {
    ESP_LOGV(TAG, "%s id=0x%02X not available (A2)", what, id);
  }
}

// Kept out of process_sensor_value_() so the classic path's stack frame does
// not grow. Returns false if the frame is not an HM sensor reply.
void ToshibaAbClimate::process_sensor_value_(const DataFrame *frame) {
  if (frame == nullptr) {
    // Always release the guard even if frame is null
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_     = 0xFF;
    return;
  }

  const uint8_t prev_id = this->last_sensor_query_id_;  // remember for logging

  // Leave any monitor query outstanding: its own reply is still to come.
  if (this->is_dn_reply_(frame)) {
    ESP_LOGV(TAG, "0x1A DN read reply (query 0x%02X still pending)", prev_id);
    return;
  }

  // Only accept replies from the indoor/master unit
  if (frame->source != this->master_address_) {
    ESP_LOGW(TAG, "0x1A from 0x%02X ignored (expected master=0x%02X), last_id=0x%02X",
             frame->source, this->master_address_, prev_id);
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_     = 0xFF;
    return;
  }

  // An A3 while a power restore awaits its ACK answers the restore (monitor
  // queries are held then): the unit is busy, possibly in a new session.
  if (this->restore_in_flight_ && frame->dest == this->remote_address_ && frame->data_length >= 5 &&
      frame->data[1] == 0xEF && frame->data[4] == 0xA3) {
    this->restore_not_acknowledged_("A3 busy reply");
    return;
  }

  // HM: the reply carries no ID, so it can only answer this board's own
  // outstanding query, and only when addressed to it (another remote, e.g. a
  // wired RBC-AWSU52 at 0x40, polls the same unit). Anything else leaves the
  // outstanding query pending.
  if (this->data_reader.frame_format() == FrameFormat::HM &&
      (frame->dest != this->remote_address_ || !this->sensor_query_outstanding_ || prev_id == 0xFF)) {
    ESP_LOGV(TAG, "0x1A for 0x%02X ignored (this remote is 0x%02X, query 0x%02X)", frame->dest,
             this->remote_address_, prev_id);
    return;
  }

  // During a setting session replies are garbage (TA and TCJ both read
  // FF E1): drop them, publish nothing and count nothing.
  if (this->setting_guard_active_()) {
    ESP_LOGV(TAG, "0x1A dropped during setting mode (query 0x%02X)", prev_id);
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_ = 0xFF;
    return;
  }

  // A3: the unit is busy (80 EF 80 00 A3, the air handler adds 00 2C). Only
  // seen on HM buses: a classic one handles it only with the guard on.
  if ((this->data_reader.frame_format() == FrameFormat::HM || this->setting_guard_applies_()) &&
      frame->data_length >= 5 && frame->data[1] == 0xEF && frame->data[4] == 0xA3) {
    this->note_monitor_busy_(prev_id);
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_ = 0xFF;
    return;
  }

  // All observed 0x1A replies start with: 80 EF ...
  if (frame->data_length < 5 || frame->data[0] != this->command_mode_write_ || frame->data[1] != 0xEF) {
    ESP_LOGW(TAG, "0x1A unrecognized header (len=%u), last_id=0x%02X",
             static_cast<unsigned>(frame->data_length), prev_id);
    log_raw_data("0x1A unrecognized (bad header)", frame->raw, frame->size());
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_     = 0xFF;
    return;
  }

  // -------------------------
  // A2 tag (undefined / no value):
  // payload = 80 EF 80 00 A2                     (len == 5)
  //           80 EF 80 00 A2 00 2C               (len == 7, air handler)
  // -------------------------
  if (frame->data_length >= 5 && frame->data[2] == this->command_mode_write_ && frame->data[3] == 0x00 &&
      frame->data[4] == 0xA2) {
    this->note_sensor_not_available_(prev_id);
    // Treat as a completed (but empty) reply so the next poll can proceed
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_     = 0xFF;
    return;
  }

  // -------------------------
  // Short reply (no ID):
  // payload = 80 EF 80 00 2C  <hi> <lo>         (len == 7; an HM reply may be longer)
  // -------------------------
  if ((frame->data_length == 7 || (frame->is_hm_wrapped() && frame->data_length > 7)) &&
      frame->data[2] == this->command_mode_write_ && frame->data[3] == 0x00 && frame->data[4] == 0x2C) {

    const uint16_t raw = (static_cast<uint16_t>(frame->data[5]) << 8) | frame->data[6];

    if (prev_id != 0xFF) {
      // An HM-framed reply is always scaled as a u-series value.
      if (frame->is_hm_wrapped())
        this->publish_hm_monitor_value_(prev_id, raw);
      else
        this->publish_polled_sensor_value_(prev_id, raw);
    } else {
      ESP_LOGW(TAG, "0x1A short with no last id; ignoring value raw=0x%04X", raw);
    }

    // We got a reply—release the outstanding guard
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_     = 0xFF;
    return;
  }

  // -------------------------
  // Long reply (with ID):
  // payload = 80 EF 00 2C 08 00  <id>  <hi> <lo>   (len >= 9)
  // -------------------------
  if (frame->data_length >= 9 &&
      frame->data[2] == 0x00 && frame->data[3] == 0x2C &&
      frame->data[4] == this->command_mode_read_ && frame->data[5] == 0x00) {

    const uint8_t  id  = frame->data[6];
    const uint16_t raw = (static_cast<uint16_t>(frame->data[7]) << 8) | frame->data[8];
    this->publish_polled_sensor_value_(id, raw);

    // Clear outstanding (only one query at a time anyway)
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_     = 0xFF;
    return;
  }

  // -------------------------
  // Fallback for any new/unknown variant
  // -------------------------
  ESP_LOGW(TAG, "0x1A unrecognized (header ok, no pattern match), last_id=0x%02X", prev_id);
  log_raw_data("0x1A unrecognized (no pattern)", frame->raw, frame->size());
  this->sensor_query_outstanding_ = false;
  this->last_sensor_query_id_     = 0xFF;
}


void ToshibaAbClimate::publish_dhw_current_temperature_(float temperature) {
  if (temperature < 0 || temperature > 95) {
    ESP_LOGW(TAG, "Ignoring DHW current temperature %.1f °C outside expected range", temperature);
    return;
  }

  bool changed = false;
  if (this->current_temperature != temperature) {
    this->current_temperature = temperature;
    changed = true;
  }
  if (this->dhw_current_temp_sensor_ != nullptr) {
    this->dhw_current_temp_sensor_->publish_state(temperature);
  }
  if (changed) {
    this->publish_state();
  }
}

uint8_t to_tcc_power(const climate::ClimateMode mode) {
  switch (mode) {
    case climate::CLIMATE_MODE_OFF:
      return 0;
    default:
      return 1;
  }
}

uint8_t to_tcc_mode(const climate::ClimateMode mode) {
  switch (mode) {
    case climate::CLIMATE_MODE_OFF:
      return 0;
    case climate::CLIMATE_MODE_HEAT:
      return MODE_HEAT;
    case climate::CLIMATE_MODE_COOL:
      return MODE_COOL;
    case climate::CLIMATE_MODE_FAN_ONLY:
      return MODE_FAN_ONLY;
    case climate::CLIMATE_MODE_DRY:
      return MODE_DRY;
    case climate::CLIMATE_MODE_HEAT_COOL:
      return MODE_AUTO;
    default:
      return 0;
  }
}

uint8_t to_tcc_fan(const climate::ClimateFanMode fan) {
  switch (fan) {
    case climate::CLIMATE_FAN_AUTO:
      return FAN_PEED_AUTO;
    case climate::CLIMATE_FAN_LOW:
      return FAN_PEED_LOW;
    case climate::CLIMATE_FAN_MEDIUM:
      return FAN_PEED_MED;
    case climate::CLIMATE_FAN_HIGH:
      return FAN_PEED_HIGH;
    default:
      return FAN_PEED_LOW;
  }
}

climate::ClimateAction to_climate_action(const TccState* s) {
  if (!s || s->power == 0) return climate::CLIMATE_ACTION_OFF;

  switch (s->mode) {
    case MODE_HEAT:
      // Always report heating when mode is HEAT
      return climate::CLIMATE_ACTION_HEATING;

    case MODE_COOL:
      // Always report cooling when mode is COOL
      return climate::CLIMATE_ACTION_COOLING;

    case MODE_AUTO:
      // Fall back to flags if available; otherwise idle
      if (s->cooling) return climate::CLIMATE_ACTION_COOLING;
      if (s->heating) return climate::CLIMATE_ACTION_HEATING;
      return climate::CLIMATE_ACTION_IDLE;

    case MODE_FAN_ONLY:
      return climate::CLIMATE_ACTION_FAN;

    case MODE_DRY:
      return climate::CLIMATE_ACTION_DRYING;

    default:
      return climate::CLIMATE_ACTION_IDLE;
  }
}

climate::ClimateMode to_climate_mode(const struct TccState *state) {
  if (state->power == 0)
    return climate::CLIMATE_MODE_OFF;

  switch (state->mode) {
    case MODE_HEAT:
      return climate::CLIMATE_MODE_HEAT;
    case MODE_COOL:
      return climate::CLIMATE_MODE_COOL;
    case MODE_FAN_ONLY:
      return climate::CLIMATE_MODE_FAN_ONLY;
    case MODE_DRY:
      return climate::CLIMATE_MODE_DRY;
    case MODE_AUTO:
      return climate::CLIMATE_MODE_HEAT_COOL;
  }

  return climate::CLIMATE_MODE_OFF;
}

uint8_t decode_status_mode(const uint8_t mode_power) {
  uint8_t mode = (mode_power & STATUS_DATA_MODE_MASK) >> STATUS_DATA_MODE_SHIFT_BITS;

  // On classic TCC-Link and TU2C, AUTO is commanded as 0x05 but can be
  // reported in status as 0x06 (observed on a classic TCC-Link wired unit).
  // Normalize received status only; outgoing AUTO commands remain 0x05.
  if (mode == 0x06) {
    mode = MODE_AUTO;
  }

  return mode;
}

climate::ClimateFanMode to_climate_fan(const struct TccState *state) {
  if (state->power == 0)
    return climate::CLIMATE_FAN_AUTO;

  switch (state->fan) {
    case FAN_PEED_AUTO:
      return climate::CLIMATE_FAN_AUTO;
    case FAN_PEED_LOW:
      return climate::CLIMATE_FAN_LOW;
    case FAN_PEED_MED:
      return climate::CLIMATE_FAN_MEDIUM;
    case FAN_PEED_HIGH:
      return climate::CLIMATE_FAN_HIGH;
  }

  return climate::CLIMATE_FAN_ON;
}

ToshibaAbClimate::ToshibaAbClimate() {
  target_temperature = NAN;
  this->traits_.add_feature_flags(climate::CLIMATE_SUPPORTS_ACTION);
  this->traits_.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);
  this->traits_.set_supported_modes({
      climate::CLIMATE_MODE_OFF,
      climate::CLIMATE_MODE_HEAT,
      climate::CLIMATE_MODE_COOL,
      climate::CLIMATE_MODE_FAN_ONLY,
      climate::CLIMATE_MODE_DRY,
      climate::CLIMATE_MODE_HEAT_COOL,
  });
  this->traits_.set_supported_fan_modes({
      climate::CLIMATE_FAN_AUTO,
      climate::CLIMATE_FAN_LOW,
      climate::CLIMATE_FAN_MEDIUM,
      climate::CLIMATE_FAN_HIGH,
  });
  this->traits_.set_visual_min_temperature(18);
  this->traits_.set_visual_max_temperature(29);
  this->traits_.set_visual_temperature_step(0.5);
}

climate::ClimateTraits ToshibaAbClimate::traits() {
  const bool five = this->uses_five_fan_levels_();
  if (five != this->fan_modes_registered_) {
    detail::configure_fan_levels(*this, this->traits_, five, 0);
    this->fan_modes_registered_ = five;
  }
  return traits_;
}

void ToshibaAbWallMountedLouvreSelect::control(const std::string &value) {
  const auto index = this->index_of(value);
  if (index.has_value()) {
    this->parent_->control_wall_mounted_louvre(static_cast<uint8_t>(*index + 1));
  }
  // Wait for the unit's status rather than publishing the requested position.
}

void ToshibaAbClimate::decode_wall_mounted_louvre_(const DataFrame *frame) {
  if (this->wall_mounted_louvre_select_ == nullptr || this->data_reader.frame_format() != FrameFormat::NORMAL ||
      frame->data_length <= STATUS_DATA_TARGET_TEMP_BYTE) {
    return;
  }
  this->wall_mounted_louvre_mode_ =
      (frame->data[STATUS_DATA_MODEPOWER_BYTE] & STATUS_DATA_MODE_MASK) >> STATUS_DATA_MODE_SHIFT_BITS;
  const uint8_t position = (frame->data[STATUS_DATA_MODEPOWER_BYTE] >> 2) & 0x07;
  if (position >= 1 && position <= 5) {
    const size_t index = position - 1;
    if (this->wall_mounted_louvre_select_->active_index() != index) {
      this->wall_mounted_louvre_select_->publish_state(index);
    }
  } else {
    ESP_LOGV(TAG, "Unsupported wall-mounted louvre position: %u", static_cast<unsigned>(position));
  }
}

bool ToshibaAbClimate::control_wall_mounted_louvre(uint8_t position) {
  if (this->wall_mounted_louvre_select_ == nullptr || position < 1 || position > 5) {
    return false;
  }
  if (this->data_reader.frame_format() != FrameFormat::NORMAL) {
    ESP_LOGW(TAG, "Wall-mounted louvre requires classic TCC-Link framing");
    return false;
  }
  if (!this->wall_mounted_louvre_mode_.has_value() || *this->wall_mounted_louvre_mode_ < MODE_HEAT ||
      *this->wall_mounted_louvre_mode_ > MODE_AUTO ||
      !std::isfinite(this->tcc_state.target_temp)) {
    ESP_LOGW(TAG, "Wall-mounted louvre requires a received unit status with a known mode and target");
    return false;
  }
  // Captured on RAV-HM561KRTP-E, issue #221. Only the louvre flag is set;
  // the trailing temperature and low fan bits are not requests to change them.
  DataFrame command{};
  command.source = this->remote_address_;
  command.dest = TOSHIBA_BROADCAST;
  command.opcode1 = OPCODE_PARAMETER;
  command.data_length = 5;
  command.data[0] = 0x00;
  command.data[1] = OPCODE2_SET_TEMP_WITH_FAN;
  command.data[2] = 0x20 | (*this->wall_mounted_louvre_mode_ & MODE_MASK);
  command.data[3] = (position << 3) | 0x03;
  command.data[4] = temp_celcius_to_payload(this->tcc_state.target_temp);
  command.data[5] = command.calculate_crc();
  this->send_command(command);
  return true;
}

void ToshibaAbEstiaCurveShiftSelect::control(const std::string &value) {
  // Accept only the configured options, before any narrowing conversion.
  for (int shift = -5; shift <= 5; ++shift) {
    if (value == std::to_string(shift)) {
      this->parent_->set_curve_shift(shift);
      return;
    }
  }
}

climate::ClimateTraits ToshibaAbEstiaZoneClimate::traits() {
  climate::ClimateTraits traits;
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);
  traits.set_supported_modes({climate::CLIMATE_MODE_OFF});
  if (this->supports_heat_) traits.add_supported_mode(climate::CLIMATE_MODE_HEAT);
  if (this->supports_cool_) traits.add_supported_mode(climate::CLIMATE_MODE_COOL);
  if (this->supports_auto_) traits.add_supported_mode(climate::CLIMATE_MODE_AUTO);
  if (this->parent_->is_estia_r32()) {
    traits.set_supported_presets({climate::CLIMATE_PRESET_NONE});
    detail::configure_night_setback(*this, traits, 0);
  }
  traits.set_visual_min_temperature(7);
  traits.set_visual_max_temperature(65);
  traits.set_visual_temperature_step(0.5);
  return traits;
}

void ToshibaAbEstiaZoneClimate::control(const climate::ClimateCall &call) {
  if (call.get_preset().has_value() || call.has_custom_preset())
    ESP_LOGD(TAG, "Night setback preset is reported by the controller; use the optional switch to enable its schedule");
  if (this->zone_ == 2) {
    this->parent_->control_estia_zone2(call);
  } else {
    this->parent_->control_estia_zone1(call);
  }
}

void ToshibaAbClimate::dump_config() {
  ESP_LOGCONFIG(TAG, "Toshiba AB:");
#ifdef LOG_UART_DEVICE
  LOG_UART_DEVICE(this);
#else
  ESP_LOGCONFIG(TAG, "  UART: logging unavailable");
#endif
  this->dump_traits_(TAG);
  ESP_LOGCONFIG(TAG, "  Remote address: 0x%02X", this->remote_address_);
  ESP_LOGCONFIG(TAG, "  Master address: 0x%02X", this->master_address_);
  ESP_LOGCONFIG(TAG, "  Master address confirmed: %s", this->master_address_confirmed_ ? "true" : "false");
  ESP_LOGCONFIG(TAG, "  Master address auto: %s", this->master_address_auto_ ? "true" : "false");
  ESP_LOGCONFIG(TAG, "  Command mode read: 0x%02X", this->command_mode_read_);
  ESP_LOGCONFIG(TAG, "  Command mode write: 0x%02X", this->command_mode_write_);
  const char *fmt_label;
  switch (this->data_reader.frame_format()) {
    case FrameFormat::TU2C: fmt_label = "TU2C (U series)"; break;
    case FrameFormat::A0: fmt_label = "A0-protocol"; break;
    case FrameFormat::HM: fmt_label = "HM (RAV-RM/HM range)"; break;
    case FrameFormat::ESTIA: fmt_label = "Estia first generation (R410A)"; break;
    default: fmt_label = "TCC-Link"; break;
  }
  ESP_LOGCONFIG(TAG, "  Frame format: %s%s%s", fmt_label, this->frame_format_auto_ ? " (auto" : "",
                this->frame_format_auto_ ? (this->frame_format_confirmed_ ? ", confirmed)" : ", pending)") : "");
#ifdef USE_ESP8266
  if (this->hw_uart_rx_enabled_) {
    ESP_LOGCONFIG(TAG, "  Hardware UART0 RX: enabled");
    ESP_LOGCONFIG(TAG, "    Receive path: hardware UART0");
    ESP_LOGCONFIG(TAG, "    RX pin: GPIO%u%s", this->hw_uart_rx_pin_,
                  this->hw_uart_rx_pin_ == 13 ? " (UART0 swapped RX)" : "");
    ESP_LOGCONFIG(TAG, "    UART0 swap: %s", this->hw_uart_rx_pin_ == 13 ? "yes (GPIO3 -> GPIO13)" : "no");
  } else {
    ESP_LOGCONFIG(TAG, "  Hardware UART0 RX: disabled (using ESPHome UART RX)");
  }
#else
  ESP_LOGCONFIG(TAG, "  Hardware UART0 RX: %s",
                this->hw_uart_rx_enabled_ ? "configured but unsupported on this platform" : "disabled");
  if (this->hw_uart_rx_enabled_) {
    ESP_LOGCONFIG(TAG, "    Configured RX pin: GPIO%u", this->hw_uart_rx_pin_);
  }
#endif
#ifdef USE_TOSHIBA_AB_INTERRUPTIBLE_TX
  if (this->interruptible_tx_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  Transmit path: interrupt-enabled software UART on GPIO%u",
                  this->interruptible_tx_pin_->get_pin());
  }
#endif
  ESP_LOGCONFIG(TAG, "  Filter frames: %s", this->filter_frames_ ? "true" : "false");
  ESP_LOGCONFIG(TAG, "  Packet min wait: %" PRIu32 "ms", this->packet_min_wait_millis_);
  ESP_LOGCONFIG(TAG, "  Autonomous mode: %s", this->autonomous_ ? "true" : "false");
  ESP_LOGCONFIG(TAG, "  Ping: %s", this->ping_enabled_ ? "true" : "false");
  ESP_LOGCONFIG(TAG, "  Read only: %s", this->read_only_ ? "true" : "false");
  const bool has_ext_temp = this->ext_temp_sensor_ != nullptr;
  ESP_LOGCONFIG(TAG, "  External temp report: %s", (has_ext_temp && this->ext_temp_enabled_) ? "enabled" : "disabled");
  if (has_ext_temp) {
    ESP_LOGCONFIG(TAG, "    Sensor: %s", this->ext_temp_sensor_name_.c_str());
    ESP_LOGCONFIG(TAG, "    Interval: %" PRIu32 "ms", this->ext_temp_interval_ms_);
  }
  size_t sources[3] = {};
  for (const auto &ps : this->polled_sensors_) sources[static_cast<uint8_t>(ps.source)]++;
  ESP_LOGCONFIG(TAG, "  Polled sensors configured: %zu (monitor %zu, E8 %zu, outdoor E8 %zu)",
                this->polled_sensors_.size(), sources[0], sources[1], sources[2]);
  ESP_LOGCONFIG(TAG, "  Connected sensor: %s", this->connected_binary_sensor_ ? "yes" : "no");
  if (this->is_estia_first_gen()) {
    LOG_TEXT_SENSOR("  ", "Pump fault code", this->fault_code_text_sensor_);
    LOG_BINARY_SENSOR("  ", "Pump fault active", this->fault_active_binary_sensor_);
  } else {
    LOG_TEXT_SENSOR("  ", "Check code", this->fault_code_text_sensor_);
    LOG_BINARY_SENSOR("  ", "Check code active", this->fault_active_binary_sensor_);
  }
  ESP_LOGCONFIG(TAG, "  Failed CRCs sensor: %s", this->failed_crcs_sensor_ ? "yes" : "no");
  LOG_SENSOR("  ", "Noise Rate", this->noise_rate_sensor_);
  LOG_SENSOR("  ", "CRC Failure Rate", this->crc_failures_5min_sensor_);
  LOG_SENSOR("  ", "RX Error Events", this->rx_error_events_sensor_);
  LOG_SENSOR("  ", "RX Error Events During TX", this->rx_error_events_tx_sensor_);
  LOG_SENSOR("  ", "TX Echo Mismatches", this->tx_echo_mismatches_sensor_);
  ESP_LOGCONFIG(TAG, "  Reader diagnostics: enabled (30s updates)");
  ESP_LOGCONFIG(TAG, "  Filter alert sensor: %s", this->filter_alert_sensor_ ? "yes" : "no");
  LOG_SELECT("  ", "Wall-mounted louvre", this->wall_mounted_louvre_select_);
  LOG_SELECT("  ", "Curve shift (DN 27)", this->curve_shift_select_);
  ESP_LOGCONFIG(TAG, "  Vent switch: %s", this->vent_switch_ ? "yes" : "no");
  ESP_LOGCONFIG(TAG, "  Read-only switch: %s", this->read_only_switch_ ? "yes" : "no");
}

void ToshibaAbClimate::setup() {
  this->boot_millis_ = millis();
#if TOSHIBA_AB_RAW_LOG
  this->data_reader.set_raw_queue(&this->raw_queue_);
#endif
  if (this->failed_crcs_sensor_ != nullptr) {
    this->failed_crcs_sensor_->publish_state(0);
  }
  this->last_diagnostics_publish_ms_ = millis();
  if (this->noise_rate_sensor_ != nullptr) this->noise_rate_sensor_->publish_state(0);
  if (this->crc_failures_5min_sensor_ != nullptr) this->crc_failures_5min_sensor_->publish_state(0);
  ESP_LOGD("toshiba", "Setting up ToshibaClimate...");

  // Restore last-known mode/target_temp/fan_mode from preferences so we never
  // boot with target_temperature = NaN. Without this, a control command sent
  // before the first valid STATUS frame encodes NaN -> 0xFF -> 92.5°C and the
  // wall remote shows 92. `restore_from_flash: true` in YAML makes this also
  // survive a power loss; otherwise it survives OTA + WDT reboots via RTC.
  auto restore = this->restore_state_();
  if (restore.has_value()) {
    restore->apply(this);
  } else {
    this->target_temperature = 22.0f;
    this->mode = climate::CLIMATE_MODE_OFF;
  }

  // Override traits for Estia heat pump
  if (this->data_reader.frame_format() == FrameFormat::A0 || this->data_reader.frame_format() == FrameFormat::ESTIA) {
    if (this->data_reader.frame_format() == FrameFormat::ESTIA) {
      this->traits_.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT});
    } else {
      // The R32/A0 climate entity represents domestic hot water, not the
      // heat pump's space-heating/cooling operating mode.
      this->traits_.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT});
      this->traits_.set_supported_presets({climate::CLIMATE_PRESET_NONE, climate::CLIMATE_PRESET_BOOST});
    }
    this->traits_.set_supported_fan_modes({});
    this->traits_.set_supported_swing_modes({});
    if (this->data_reader.frame_format() == FrameFormat::ESTIA) {
      this->traits_.set_visual_min_temperature(45);
      this->traits_.set_visual_max_temperature(60);
    } else {
      this->traits_.set_visual_min_temperature(40);
      this->traits_.set_visual_max_temperature(65);
    }
    this->traits_.set_visual_temperature_step(0.5);
  } else if (this->data_reader.frame_format() == FrameFormat::TU2C) {
    this->traits_.set_supported_presets({
        climate::CLIMATE_PRESET_NONE,
        climate::CLIMATE_PRESET_BOOST,
        climate::CLIMATE_PRESET_ECO,
        climate::CLIMATE_PRESET_SLEEP,
    });
  }

  pinMode(16, OUTPUT); // Set GPIO16 low, only needed for my old board, to be removed soon
  digitalWrite(16, LOW);

  // --- Optional/auto hardware-UART RX (see set_hardware_uart_rx_pin) ---
  // When the bus RX pin is an ESP8266 hardware-UART0 pin (GPIO13 via swap, or
  // GPIO3 via explicit config) but TX is not, ESPHome would bit-bang both. The
  // software-serial RX ISR
  // busy-waits ~1 char time per byte at 2400 baud, starving Wi-Fi enough to trip
  // the watchdog on busy buses (makusets#88). Moving RX onto the real hardware
  // UART gives a FIFO-backed, zero-busy-wait receiver. TX stays on the ESPHome
  // software-serial parent (configured tx_pin). UART0 is free when logger
  // baud_rate is 0. Disabled by default, so all other configs are unaffected.
#ifdef USE_ESP8266
  if (this->hw_uart_rx_enabled_) {
    s_bus_serial.setRxBufferSize(512);
    SerialConfig hw_uart_config = SERIAL_8N1;
    if (this->hw_uart_parity_ == 1) {
      hw_uart_config = SERIAL_8E1;
    } else if (this->hw_uart_parity_ == 2) {
      hw_uart_config = SERIAL_8O1;
    }
    s_bus_serial.begin(2400, hw_uart_config);
    if (this->hw_uart_rx_pin_ == 13) {
      s_bus_serial.swap();  // UART0: RX GPIO3->GPIO13, TX GPIO1->GPIO15 (unused)
    }
    ESP_LOGCONFIG(TAG, "Hardware UART0 RX enabled on GPIO%u%s (%s parity)", this->hw_uart_rx_pin_,
                  this->hw_uart_rx_pin_ == 13 ? " (UART0 swapped RX)" : "",
                  this->hw_uart_parity_ == 1 ? "even" : (this->hw_uart_parity_ == 2 ? "odd" : "no"));
    this->take_rx_error_();  // drop anything flagged while the pin was being set up
  }
#endif
  if (this->rx_error_events_sensor_ != nullptr || this->rx_error_events_tx_sensor_ != nullptr ||
      this->tx_echo_mismatches_sensor_ != nullptr)
    this->set_interval(60000, [this]() { this->publish_rx_error_events_(); });

  // Autonomous mode additionally needs TU2C registration.  Normal/HM
  // regular temperature reporting is selected by the header remote address
  // (0x40 for Normal/HM, 0x50 for TU2C), not by the autonomous option. Keep-alive and E8 polling are
  // configured separately below because a wall remote also sends them when the
  // component is not autonomous.
  if (this->autonomous_) {
    if (this->data_reader.frame_format() == FrameFormat::A0) {
      // Estia polling is handled in loop() so it respects runtime autonomous_ toggle
    } else if (this->data_reader.frame_format() == FrameFormat::TU2C) {
      this->announce_ack_received_ = false;
      this->set_interval(2000, [this]() {
        if (!this->announce_ack_received_) {
          ESP_LOGV(TAG, "Autonomous TU2C: sending registration query");
          this->tu2c_remote_announce();
        }
      });

      this->set_interval(this->ping_interval_ms_, [this]() {
        if (!this->ping_enabled_) {
          return;
        }
        if (this->announce_ack_received_) {
          ESP_LOGV(TAG, "Autonomous TU2C: sending keepalive");
          this->tu2c_send_ping();
        }
      });
    }
  }

  this->set_interval(this->ping_interval_ms_, [this]() {
    this->send_regular_remote_temperature_();
  });
  // TA is independent of the selected control temperature. Poll it even when
  // no optional service sensors were configured, including after auto-detection.
  this->set_interval(30000, [this]() {
    const auto format = this->data_reader.frame_format();
    if (format == FrameFormat::NORMAL || format == FrameFormat::HM || format == FrameFormat::TU2C)
      this->enqueue_sensor_query_(0x02);
  });

  this->announce_ack_received_ = false;
  this->set_interval(2000, [this]() { this->registration_tick_(); });
  // Register as soon as the listen window ends rather than on the next tick.
  this->set_timeout(INITIAL_FRAME_SEND_BLOCK_MILLIS, [this]() { this->registration_tick_(); });

#ifdef USE_TOSHIBA_AB_INTERRUPTIBLE_TX
  if (this->interruptible_tx_pin_ != nullptr) {
    this->interruptible_tx_ = new EspSoftwareSerial::UART();
    this->interruptible_tx_->begin(2400, this->interruptible_tx_config_, -1,
                                  this->interruptible_tx_pin_->get_pin(), this->interruptible_tx_pin_->is_inverted());
    // Unlike ESPHome's per-byte InterruptLock, allow the Wi-Fi SDK to service
    // interrupts throughout TX. At 2400 baud the bit interval is about 417 us.
    this->interruptible_tx_->enableIntTx(true);
    // EspSoftwareSerial initializes the pin as push-pull. Restore the configured
    // GPIO flags (including open drain) and its logical UART idle level.
    this->interruptible_tx_pin_->setup();
    this->interruptible_tx_pin_->digital_write(true);
  }
#endif

  // Mimic the wall remote's periodic keep-alive traffic in both operating modes.
  if (this->ping_enabled_) {
    this->set_interval(this->ping_interval_ms_, [this]() {
      const FrameFormat format = this->data_reader.frame_format();
      if (format == FrameFormat::A0) {
        this->send_estia_a0_ping_();
        return;
      }
      if (format == FrameFormat::ESTIA) {
        this->send_estia_first_gen_ping_();
        this->send_estia_first_gen_header_status_();
        return;
      }
      if (format != FrameFormat::NORMAL && format != FrameFormat::HM) {
        return;
      }
      if (!this->autonomous_ && !this->master_address_confirmed_) {
        ESP_LOGV(TAG, "Ping skipped: master address is not confirmed yet");
        return;
      }
      this->send_ping();
      ESP_LOGV(TAG, "Enqueued remote PING (keep-alive)");
    });
  }

  this->update_frame_validation_();
  this->publish_bus_inventory_();

    // next block manages the temp reporting to the central unit using the external sensor approach if configured,
    // this sends a different temp frame to the one sent with the ping above,
    // the frame source is 0x42, which is the id for Toshiba external temp sensor, this will force the 
    // master unit to use this temp for room temp readings instead of it's own sensor, regardless of config parameters
    // frame format is: 42:00:11:04:08:89:<raw>:46:<crc> for temp in celcius
    // in autonomous mode the same sensor is used for the regular temp reporting with ping above

  if (this->ext_temp_enabled_ && this->ext_temp_sensor_ && this->ext_temp_interval_ms_ > 0) {
    this->set_interval(this->ext_temp_interval_ms_, [this]() {
      float t = NAN;
      if (this->ext_temp_sensor_->has_state())
        t = this->ext_temp_sensor_->state;

      if (std::isfinite(t) && t > -40.0f && t < 80.0f) {
        ESP_LOGV(TAG, "Using external temp: enqueuing temp %.1f°C", t);
        this->send_remote_temp(t);   // enqueues; loop() controls bus timing
      } else {
        ESP_LOGV(TAG, "report_sensor_temp: source has no valid state");
      }
    });
  }
  this->set_interval(1000, [this]() {
    this->sensor_query_timeout_tick_();
  if (this->setting_guard_applies_())
    this->setting_mode_tick_(millis());
#ifdef USE_TOSHIBA_AB_FUNCTIONS
  this->functions_tick_(millis());
#endif
#ifdef USE_TOSHIBA_AB_SETPOINT_LIMITS
  this->limits_tick_(millis());
#endif
});
  this->publish_setting_mode_(false);
#ifdef USE_TOSHIBA_AB_FUNCTIONS
  this->functions_setup_();
#endif
  // Restore-power switch: restored state, default on.
#ifdef USE_TOSHIBA_AB_WATCH
  if (this->watch_switch_ != nullptr)
    this->watch_switch_->publish_state(this->watch_switch_->get_initial_state_with_restore_mode().value_or(false));
#endif
#ifdef USE_TOSHIBA_AB_SNAPSHOT
  if (this->snapshot_switch_ != nullptr)
    this->snapshot_switch_->publish_state(this->snapshot_switch_->get_initial_state_with_restore_mode().value_or(false));
#endif
  if (this->restore_power_switch_ != nullptr) {
    this->restore_power_switch_on_ = this->restore_power_switch_->get_initial_state_with_restore_mode().value_or(true);
    this->restore_power_switch_->publish_state(this->restore_power_switch_on_);
  }
  // Ensure the read-only switch reports its initial state on startup (default OFF)
  if (this->read_only_switch_)
    this->read_only_switch_->publish_state(this->read_only_);

  // Default to no fault at boot; regular fault reports replace this state.
  // This assumption does not establish master connectivity; a one-shot query
  // refreshes it after startup listening and master confirmation.
  if (this->is_estia_first_gen()) {
    this->estia_first_gen_fault_code_ = 0;
    if (this->fault_code_text_sensor_) this->fault_code_text_sensor_->publish_state("None");
    if (this->fault_active_binary_sensor_) this->fault_active_binary_sensor_->publish_state(false);
  }
}

// Clears the outstanding flag when there has been no reply for sensor_query_timeout_ms_, so that the
// next sensor query can be sent. From a 1 s timer.
void ToshibaAbClimate::sensor_query_timeout_tick_() {
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  // The scan times its own question out.
  if (this->sensor_query_outstanding_ && !(this->scan_.active && this->scan_.awaiting)) {
#else
  if (this->sensor_query_outstanding_) {
#endif
    const uint32_t now = millis();
    if (now - this->last_sensor_query_ms_ > this->sensor_query_timeout_ms_) {
#ifdef USE_TOSHIBA_AB_WATCH
      const uint8_t asked = this->last_sensor_query_id_;
#endif
      this->sensor_query_outstanding_ = false;
      this->last_sensor_query_id_     = 0xFF;
      this->sensor_query_timeouts_++;  // optional stat
      if (this->setting_guard_active_()) {
        ESP_LOGV(TAG, "Sensor query timed out during setting mode");
      } else {
        ESP_LOGW(TAG, "Sensor query timed out; clearing outstanding flag (timeouts=%u)", this->sensor_query_timeouts_);
      }
#ifdef USE_TOSHIBA_AB_WATCH
      if (!this->setting_guard_active_())
        this->watch_answer_(this->last_sensor_query_source_, asked, ReadStatus::NO_ANSWER, nullptr, 0);
#endif
    }
  }
}

void ToshibaAbClimate::sync_from_received_state() {
  uint8_t changes = 0;

  auto new_mode = to_climate_mode(&tcc_state);
  if (new_mode != mode) {
    mode = new_mode;
    changes++;
  }

  auto new_action = to_climate_action(&tcc_state);
  if (new_action != action) {
    action = new_action;
    changes++;
  }

  const char *custom_fan = nullptr;
  if (this->uses_five_fan_levels_() && tcc_state.power && tcc_state.fan_half) {
    if (tcc_state.fan == FAN_PEED_LOW) custom_fan = TU2C_FAN_LOW_MEDIUM;
    else if (tcc_state.fan == FAN_PEED_MED) custom_fan = TU2C_FAN_MEDIUM_HIGH;
  }
  if (custom_fan != nullptr) {
    if (this->set_custom_fan_mode_(custom_fan)) changes++;
  } else if (this->set_fan_mode_(to_climate_fan(&tcc_state))) {
    changes++;
  }

  if (this->data_reader.frame_format() == FrameFormat::TU2C) {
    climate::ClimatePreset new_preset;
    bool valid_preset = true;
    switch (tcc_state.preset) {
      case TU2C_PRESET_NORMAL:
        new_preset = climate::CLIMATE_PRESET_NONE;
        break;
      case TU2C_PRESET_HI_POWER:
        new_preset = climate::CLIMATE_PRESET_BOOST;
        break;
      case TU2C_PRESET_ECO:
        new_preset = climate::CLIMATE_PRESET_ECO;
        break;
      case TU2C_PRESET_QUIET:
        new_preset = climate::CLIMATE_PRESET_SLEEP;
        break;
      default:
        valid_preset = false;
        ESP_LOGW(TAG, "Ignoring unknown TU2C preset value 0x%02X", tcc_state.preset);
        break;
    }
    if (valid_preset && (!this->preset.has_value() || this->preset.value() != new_preset)) {
      this->preset = new_preset;
      changes++;
    }
  }

  // Only publish a plausible target; this filters out misreadings. TU2C keeps
  // its 16-29 °C setpoint range. Normal/HM units accept setpoints outside it:
  // u-series heads and air handlers hold 10.0 °C (status byte 0x5A), so those
  // use a 5-35 °C sanity range like the room temperature below.
  const bool tu2c = this->data_reader.frame_format() == FrameFormat::TU2C;
  const float target_min = tu2c ? 16.0f : 5.0f;
  const float target_max = tu2c ? 29.0f : 35.0f;
  if (target_temperature != tcc_state.target_temp && tcc_state.target_temp >= target_min &&
      tcc_state.target_temp <= target_max) {
    target_temperature = tcc_state.target_temp;
    changes++;
  }

  if (current_temperature != tcc_state.room_temp && tcc_state.room_temp >= 5 &&
      tcc_state.room_temp <= 35) {
    // only update current temperature if it's within normal range
    //this filters out misreadings from the remote
    current_temperature = tcc_state.room_temp;
    changes++;
  }
  if (changes > 0) {
    this->publish_state();
  }

  if (this->vent_switch_) {
    this->vent_switch_->publish_state(tcc_state.vent);
  }
}

bool ToshibaAbClimate::begin_remote_error_autoreset_() {
  static constexpr uint8_t MAX_REMOTE_ERROR_AUTORESET_ATTEMPTS = 10;
  if (this->remote_error_autoreset_attempts_ >= MAX_REMOTE_ERROR_AUTORESET_ATTEMPTS) {
    if (!this->remote_error_autoreset_give_up_logged_) {
      ESP_LOGW(TAG, "Autoreset errors: error remains after %u attempts; giving up",
               MAX_REMOTE_ERROR_AUTORESET_ATTEMPTS);
      this->remote_error_autoreset_give_up_logged_ = true;
    }
    return false;
  }
  this->remote_error_autoreset_attempts_++;
  ESP_LOGI(TAG, "Autoreset errors: attempt %u/%u", this->remote_error_autoreset_attempts_,
           MAX_REMOTE_ERROR_AUTORESET_ATTEMPTS);
  return true;
}

void ToshibaAbClimate::autoreset_remote_error_() {
  if (!this->begin_remote_error_autoreset_()) return;
  auto command = DataFrame{};
  if (this->data_reader.frame_format() == FrameFormat::TU2C) {
    ESP_LOGI(TAG, "Autoreset errors: resending current mode/fan/target temperature");
    write_set_parameter_flags_tu2c(&command, this->remote_address_, this->tu2c_master_address_, &this->tcc_state,
                                   COMMAND_SET_TEMP | COMMAND_SET_FAN);
    this->send_command(command);
    return;
  }

  // A normal TCC-Link remote clears error 0x49 by cycling the unit's power.
  // Snapshot all settings before queuing the power-off command so subsequent
  // status reports cannot change the state that will be restored.
  const TccState last_state = this->tcc_state;
  TccState power_state = last_state;

  ESP_LOGI(TAG, "Autoreset errors: power cycling and restoring mode/fan/target temperature/vent");
  power_state.power = POWER_OFF;
  write_set_parameter_power(&command, this->remote_address_, this->master_address_, this->command_mode_read_, &power_state);
  this->send_command(command);

  power_state.power = POWER_ON;
  command = DataFrame{};
  write_set_parameter_power(&command, this->remote_address_, this->master_address_, this->command_mode_read_, &power_state);
  this->send_command(command);

  command = DataFrame{};
  write_set_parameter_mode(&command, this->remote_address_, this->master_address_, this->command_mode_read_, &last_state);
  this->send_command(command);

  command = DataFrame{};
  write_set_parameter_flags(&command, this->remote_address_, this->master_address_, this->command_mode_read_, &last_state,
                            COMMAND_SET_TEMP | COMMAND_SET_FAN, this->is_hm_variant());
  this->send_command(command);

  command = DataFrame{};
  write_set_parameter_vent(&command, this->remote_address_, this->master_address_, this->command_mode_read_, &last_state);
  this->send_command(command);
}

// Published where the flag is decoded (0x58 and TU2C status), not from
// sync_from_received_state(): 0x11/0x1C frames do not carry it, so publishing
// from there could report a default before the unit has said anything.
void ToshibaAbClimate::publish_filter_alert_(bool alert) {
  if (this->filter_alert_state_.has_value() && *this->filter_alert_state_ == alert)
    return;
  this->filter_alert_state_ = alert;
  if (this->filter_alert_sensor_)
    this->filter_alert_sensor_->publish_state(alert);
}

namespace {
// Publish on the first value and then only on change, so Home Assistant gets
// an initial state (even off/0) without a publish for every status frame.
void publish_binary_on_change(binary_sensor::BinarySensor *sensor, optional<bool> &last, bool value) {
  if (sensor == nullptr || (last.has_value() && *last == value))
    return;
  last = value;
  sensor->publish_state(value);
}
void publish_code_on_change(sensor::Sensor *sensor, optional<uint8_t> &last, uint8_t value) {
  if (sensor == nullptr || (last.has_value() && *last == value))
    return;
  last = value;
  sensor->publish_state(value);
}
}  // namespace

__attribute__((noinline)) void ToshibaAbClimate::publish_remote_sensor_temperature_(uint8_t raw) {
  if (this->remote_sensor_temperature_sensor_ == nullptr ||
      (this->remote_sensor_temperature_raw_.has_value() && *this->remote_sensor_temperature_raw_ == raw))
    return;
  this->remote_sensor_temperature_raw_ = raw;
  this->remote_sensor_temperature_sensor_->publish_state(static_cast<float>(raw) / TEMPERATURE_CONVERSION_RATIO -
                                                         TEMPERATURE_CONVERSION_OFFSET);
}

void ToshibaAbClimate::publish_louver_(uint8_t position) {
  publish_binary_on_change(this->louver_swing_binary_sensor_, this->louver_swing_state_,
                           position == LOUVER_POSITION_SWING);
  publish_code_on_change(this->louver_position_sensor_, this->louver_position_state_, position);
}

// A wall head announces a louvre change made with its IR remote with three
// broadcasts ~0.6 s apart, e.g. converted HM 03:F0:10:05:80:4C:21:08:00:
// opcode2 0x4C (as the louvre command), then 0x20 | mode, then position << 3.
// The status frames remain the source of truth; this only updates sooner.
// Called for 0x10 frames from the configured master.
__attribute__((noinline)) void ToshibaAbClimate::decode_louver_broadcast_(const DataFrame *frame) {
  if (this->louver_swing_binary_sensor_ == nullptr && this->louver_position_sensor_ == nullptr)
    return;
  if (frame->dest != TOSHIBA_BROADCAST || frame->data_length < 4)
    return;
  // <mode> <opcode2> <louvre bytes>, converted HM frames included.
  const uint8_t opcode2 = frame->data[1];
  if (opcode2 != OPCODE2_SET_TEMP_WITH_FAN || (frame->data[2] & 0x20) == 0)
    return;
  const uint8_t position = (frame->data[3] >> 3) & 0x07;
  ESP_LOGD(TAG, "Louvre broadcast from 0x%02X: position %u", frame->source, position);
  this->publish_louver_(position);
}

// Read-only fields from 0x1C STATUS and 0x58 EXTENDED STATUS. The caller has
// checked the 0x81 marker; data[] indices are the same for HM-wrapped and
// classic frames. Kept out of line so the status handlers' frames stay small.
__attribute__((noinline)) void ToshibaAbClimate::decode_status_extras_(const DataFrame *frame, bool extended) {
  if (frame->data_length <= STATUS_DATA_FLAGS_BYTE)
    return;
  const uint8_t flags = frame->data[STATUS_DATA_FLAGS_BYTE];
  publish_binary_on_change(this->mode_conflict_binary_sensor_, this->mode_conflict_state_,
                           (flags & STATUS_FLAG_MODE_CONFLICT) != 0);
  publish_binary_on_change(this->preheating_binary_sensor_, this->preheating_state_,
                           (flags & STATUS_FLAG_PREHEATING) != 0);

  if (this->louver_swing_binary_sensor_ != nullptr || this->louver_position_sensor_ != nullptr) {
    const uint8_t position = (frame->data[STATUS_DATA_MODEPOWER_BYTE] >> 2) & 0x07;
    const uint8_t mirror = extended ? EXTENDED_STATUS_LOUVER_MIRROR_BYTE : STATUS_LOUVER_MIRROR_BYTE;
    if (frame->data_length > mirror && ((frame->data[mirror] >> 4) & 0x07) != position) {
      ESP_LOGV(TAG, "Louvre position %u disagrees with mirror byte 0x%02X", position, frame->data[mirror]);
    }
    this->publish_louver_(position);
  }

  if (this->fan_step_sensor_ != nullptr) {
    const uint8_t fan_code =
        (frame->data[STATUS_DATA_FANVENT_BYTE] & STATUS_DATA_FAN_MASK) >> STATUS_DATA_FAN_SHIFT_BITS;
    const uint8_t half_byte = (extended ? EXTENDED_STATUS_LOUVER_MIRROR_BYTE : STATUS_LOUVER_MIRROR_BYTE) +
                              STATUS_FAN_HALF_OFFSET_FROM_MIRROR;
    const bool half = frame->data_length > half_byte && (frame->data[half_byte] & STATUS_FAN_HALF_MASK) != 0;
    const int step = status_fan_step(fan_code, half);
    if (step >= 0) {
      publish_code_on_change(this->fan_step_sensor_, this->fan_step_state_, static_cast<uint8_t>(step));
    } else {
      ESP_LOGV(TAG, "Fan code %u%s has no known step", fan_code, half ? " +half" : "");
    }
  }
}

void ToshibaAbClimate::update_remote_error_(bool active) {
  if (this->remote_error_active_.has_value() && *this->remote_error_active_ == active) return;
  this->remote_error_active_ = active;
  if (this->remote_error_binary_sensor_) this->remote_error_binary_sensor_->publish_state(active);
  if (!active) {
    this->remote_error_autoreset_attempts_ = 0;
    this->remote_error_autoreset_give_up_logged_ = false;
  }
}

// Family encoding shared by the captured Series 5 A01/F23/E09 reports.
// Unrecognized values remain visible as raw hexadecimal codes.
static std::string format_estia_first_gen_fault(uint8_t code) {
  if (code == 0) return "None";
  struct Family { uint8_t first, last, base; char prefix; };
  static constexpr Family families[] = {
      {0x01, 0x0D, 0x00, 'A'}, {0x41, 0x52, 0x40, 'E'}, {0x63, 0x7F, 0x60, 'F'},
      {0x81, 0x84, 0x80, 'H'}, {0xC2, 0xDD, 0xC0, 'L'}, {0xE3, 0xFF, 0xE0, 'P'},
  };
  char value[5];
  for (const auto &family : families) {
    if (code >= family.first && code <= family.last) {
      std::snprintf(value, sizeof(value), "%c%02u", family.prefix, unsigned(code - family.base));
      return value;
    }
  }
  std::snprintf(value, sizeof(value), "0x%02X", unsigned(code));
  return value;
}

void ToshibaAbClimate::update_estia_first_gen_fault_(uint8_t code) {
  if (this->estia_first_gen_fault_code_.has_value() && *this->estia_first_gen_fault_code_ == code) return;
  this->estia_first_gen_fault_code_ = code;
  const auto value = format_estia_first_gen_fault(code);
  if (code == 0) ESP_LOGI(TAG, "Pump fault cleared");
  else ESP_LOGW(TAG, "Pump fault: %s (raw 0x%02X)", value.c_str(), code);
  if (this->fault_code_text_sensor_) this->fault_code_text_sensor_->publish_state(value);
  if (this->fault_active_binary_sensor_) this->fault_active_binary_sensor_->publish_state(code != 0);
}

// A monitor scan owns every 0x1A reply, so TA can't be polled while it runs:
// the last reading stays as old as it was when the scan began.
uint32_t ToshibaAbClimate::intake_air_age_ms_() const {
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  if (this->scan_holds_queue_())
    return this->scan_.ta_age_ms;
#endif
  return millis() - this->intake_air_good_ms_;
}

void ToshibaAbClimate::invalidate_estia_first_gen_fault_() {
  if (!this->estia_first_gen_fault_code_.has_value()) return;
  this->estia_first_gen_fault_code_.reset();
  if (this->fault_code_text_sensor_) {
    // TextSensor has no invalidate_state(); propagate missing_state to the native API.
    this->fault_code_text_sensor_->set_has_state(false);
#if defined(USE_TEXT_SENSOR) && defined(USE_CONTROLLER_REGISTRY)
    ControllerRegistry::notify_text_sensor_update(this->fault_code_text_sensor_);
#endif
  }
  if (this->fault_active_binary_sensor_) this->fault_active_binary_sensor_->invalidate_state();
}

void ToshibaAbClimate::process_received_data(const struct DataFrame *frame) {
  this->observe_setting_session_(frame);
  // "Busy" answer to our announce (80 A3 00 0D), seen shortly after the unit
  // powers up. It does not register; the next tick announces again.
  if (!this->announce_ack_received_ && frame->opcode1 == OPCODE_ACK && frame->dest == this->remote_address_ &&
      frame->data_length == 4 && frame->raw[5] == 0xA3 && frame->raw[7] == 0x0D) {
    // The unit is there and starting up. Once a round on an HM bus.
    if (!this->announce_busy_logged_) {
      this->announce_busy_logged_ = this->announcing_;
      ESP_LOGD(TAG, "Master 0x%02X is busy: announce not accepted yet", frame->source);
    }
  }
  if (frame->source == this->master_address_) {
      if (!this->master_address_confirmed_) {
        this->master_address_confirmed_ = true;
        ESP_LOGI(TAG, "Master address confirmed from valid frame: 0x%02X", this->master_address_);
      }
      // status update
      ESP_LOGD(TAG, "Received data from master:");
      last_master_alive_millis_ = millis();
      if (this->connected_binary_sensor_) {
        this->connected_binary_sensor_->publish_state(true);
      }

      switch (frame->opcode1) {
        case OPCODE_PING: {
        if (this->is_hm_variant() && !frame->is_hm_wrapped()) {
          // Short classic keepalives (00 FE 10 02 80 8A) after a re-init.
          ESP_LOGV(TAG, "PING/ALIVE (classic frame on an HM bus): %s", frame_to_hex_string(frame).c_str());
        } else {
          log_data_frame("PING/ALIVE", frame);
        }
        this->decode_louver_broadcast_(frame);
        this->record_discovered_address_(frame->source, false);
        this->confirm_frame_format_(FrameFormat::NORMAL, "valid keepalive from master");
        if (frame->data_length >= 2 && frame->data[0] == this->command_mode_write_ &&
            frame->data[1] == OPCODE2_READ_ALIVE) {
          this->last_master_keepalive_ms_ = millis();
        }
        break;
        }
        case OPCODE_ACK: {
        // ACK (maps to 0x18)
        log_data_frame("ACK", frame);
        this->handle_pending_command_ack_(frame);
        this->take_e8_answer_(frame);
#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
        this->memory_answer_(frame);
#endif

        // Check for an announce ACK addressed to this remote: 6th raw byte == 0x0D (index 5).
        // When this is received after boot, the remote can stop announcing itself.
        // The full raw frame may be longer; guard on size()
        if (this->is_announce_ack_frame_(frame)) {
          if (this->is_initial_frame_send_block_active_(millis())) {
            ESP_LOGI(TAG, "Ignoring announce ACK (0x0D) from 0x%02X during initial %us announce delay",
                     frame->source, INITIAL_FRAME_SEND_BLOCK_MILLIS / 1000);
          } else if (frame->dest != this->remote_address_) {
            ESP_LOGI(TAG, "Ignoring announce ACK (0x0D) from 0x%02X addressed to remote 0x%02X; this remote is "
                          "0x%02X",
                     frame->source, frame->dest, this->remote_address_);
          } else {
            this->announce_ack_received_ = true;
            this->remote_reannounce_pending_ = false;
            this->update_frame_validation_();
            ESP_LOGI(TAG, "Received announce ACK (0x0D) from 0x%02X, stopping announce", frame->source);
          }
        }
        break;
      }
        case OPCODE_ERROR_HISTORY:
          this->log_master_query_(frame);
          break;
        case OPCODE_PARAMETER:
          // The unit sends itself a power-on after a power cut (11 41 03,
          // HM and classic payloads both three bytes). A command, not a
          // report: the next status brings the real state.
          if (frame->data_length == 3 && frame->dest == frame->source &&
              frame->data[1] == OPCODE2_SET_POWER && frame->data[2] == 0x03) {
            log_data_frame("MASTER power-on command to itself", frame);
            break;
          }
          // A report is read up to data[3].
          if (frame->data_length < 4) {
            log_data_frame("MASTER 0x11 too short for a parameter report, ignored", frame);
            break;
          }
          // master reporting it's state
          // e.g. 01:52:11:04:80:86:A1:05:E4
          /*
          00 52 11 04 80 86 24 00 65  heat
                |-opc1      |  |- mode  bit7-bit5, power bit0, bit2 ???
                            |- 0010 0100 -> mode bit7-bit5  bit4-bit0 ???
                              ---
          */
          log_data_frame("MASTER PARAMETERS", frame);

          tcc_state.power = (frame->data[3] & STATUS_DATA_POWER_MASK);
          tcc_state.mode = decode_status_mode(frame->data[STATUS_DATA_MODEPOWER_BYTE]);
          tcc_state.cooling = (frame->data[STATUS_DATA_MODEPOWER_BYTE] & 0b00001000) >> 3;
          tcc_state.heating = (frame->data[STATUS_DATA_MODEPOWER_BYTE] & 0b00000001);
          tcc_state.preheating = (frame->data[3] & 0b0100) >> 2;

          ESP_LOGD(TAG, "Mode: %02X, Cooling: %d, Heating: %d, Preheating: %d", tcc_state.mode, tcc_state.cooling,
                   tcc_state.heating, tcc_state.preheating);

          sync_from_received_state();

          break;
        case OPCODE_STATUS: {
          if (this->observe_hm_check_code_(frame))
            break;
          // sync power, mode, fan and target temp from the unit to the climate
          // component
          // The marker is the opcode2 byte, both in classic frames and in
          // canonicalised HM frames.
          if (frame->size() <= 5 || frame->raw[5] != 0x81) {
            ESP_LOGV(TAG, "STATUS ignored (marker != 0x81): %s", frame_to_hex_string(frame).c_str());
            break;
          }

          log_data_frame("STATUS", frame);
          this->decode_wall_mounted_louvre_(frame);
          this->decode_status_extras_(frame, false);
#ifdef USE_TOSHIBA_AB_FUNCTIONS
          this->function_status_seen_(frame);
#endif

          tcc_state.power = (frame->data[STATUS_DATA_MODEPOWER_BYTE] & STATUS_DATA_POWER_MASK);
          tcc_state.mode = decode_status_mode(frame->data[STATUS_DATA_MODEPOWER_BYTE]);
          tcc_state.fan = (frame->data[STATUS_DATA_FANVENT_BYTE] & STATUS_DATA_FAN_MASK) >> STATUS_DATA_FAN_SHIFT_BITS;
          tcc_state.vent =
              (frame->data[STATUS_DATA_FANVENT_BYTE] & STATUS_DATA_VENT_MASK) >> STATUS_DATA_VENT_SHIFT_BITS;
          tcc_state.target_temp =
              static_cast<float>(frame->data[STATUS_DATA_TARGET_TEMP_BYTE]) /
                  TEMPERATURE_CONVERSION_RATIO -
              TEMPERATURE_CONVERSION_OFFSET;
          // Same flags byte as 0x58 (the 0x58 handler decodes filter too).
          tcc_state.preheating = (frame->data[STATUS_DATA_FLAGS_BYTE] & STATUS_FLAG_PREHEATING) ? 1 : 0;

          ESP_LOGD(TAG, "Power: %d, Mode: %02X, Fan: %02X, Vent: %02X, Target Temp: %.1f, Preheating: %d",
                   tcc_state.power, tcc_state.mode, tcc_state.fan, tcc_state.vent, tcc_state.target_temp,
                   tcc_state.preheating);

          sync_from_received_state();

          break;
        }
        case OPCODE_EXTENDED_STATUS: {
          if (this->observe_hm_check_code_(frame))
            break;
          // sync power, mode, fan and target temp from the unit to the climate
          // component
          // Same marker position as OPCODE_STATUS above.
          if (frame->size() <= 5 || frame->raw[5] != 0x81) {
            log_data_frame("EXTENDED STATUS ignored (marker != 0x81)", frame);
            break;
          }

          log_data_frame("EXTENDED STATUS", frame);
          this->decode_wall_mounted_louvre_(frame);
          this->decode_status_extras_(frame, true);
          this->observe_hm_check_marker_(frame);
#ifdef USE_TOSHIBA_AB_FUNCTIONS
          this->function_status_seen_(frame);
#endif

          constexpr uint8_t rt_off = STATUS_DATA_TARGET_TEMP_BYTE + 1;

          tcc_state.power = (frame->data[STATUS_DATA_MODEPOWER_BYTE] & STATUS_DATA_POWER_MASK);
          tcc_state.mode = decode_status_mode(frame->data[STATUS_DATA_MODEPOWER_BYTE]);
          tcc_state.fan = (frame->data[STATUS_DATA_FANVENT_BYTE] & STATUS_DATA_FAN_MASK) >> STATUS_DATA_FAN_SHIFT_BITS;
          tcc_state.vent =
              (frame->data[STATUS_DATA_FANVENT_BYTE] & STATUS_DATA_VENT_MASK) >> STATUS_DATA_VENT_SHIFT_BITS;

          tcc_state.target_temp =
              static_cast<float>(frame->data[STATUS_DATA_TARGET_TEMP_BYTE]) /
                  TEMPERATURE_CONVERSION_RATIO -
              TEMPERATURE_CONVERSION_OFFSET;

          if (frame->data_length > rt_off && frame->data[rt_off] > 1) {
            tcc_state.room_temp =
                static_cast<float>(frame->data[rt_off]) / TEMPERATURE_CONVERSION_RATIO -
                TEMPERATURE_CONVERSION_OFFSET;
          }

          tcc_state.preheating  = (frame->data[STATUS_DATA_FLAGS_BYTE] & 0b00000010) >> 1;
          tcc_state.filter_alert = (frame->data[STATUS_DATA_FLAGS_BYTE] & 0b10000000) >> 7;
          this->publish_filter_alert_(tcc_state.filter_alert);
          ESP_LOGD(TAG, "Power: %d, Mode: %02X, Fan: %02X, Vent: %02X, Target Temp: %.1f, Room Temp: %.1f, Preheating: %d, Filter Alert: %d",
                   tcc_state.power, tcc_state.mode, tcc_state.fan, tcc_state.vent, tcc_state.target_temp,
                   tcc_state.room_temp, tcc_state.preheating, tcc_state.filter_alert);

          sync_from_received_state();

          break;
        }
        case OPCODE_SENSOR_VALUE:
            // sensor value received from master
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
          if (this->scan_holds_queue_()) {  // a running monitor scan owns every 0x1A reply
            this->monitor_scan_reply_(frame);
            break;
          }
#endif
          this->process_sensor_answer_(frame);
          break;

        default:
          log_data_frame("MASTER", frame);
          break;
      }
    }else {
    const bool is_remote_source = (frame->source == this->remote_address_) ||
                                  (frame->source >= 0x40 && frame->source <= 0x49);
    if (is_remote_source) {
      // In remote auto-address mode we start at 0x40 and avoid collisions with
      // existing remotes on the bus. If any remote frame arrives using our
      // current address, shift to the next address up to 0x49, skipping 0x42
      // because it is reserved for external room-temperature reports.
      this->handle_remote_address_collision_(frame->source, "Remote auto-address collision detected");
      ESP_LOGD(TAG, "Received data from remote:");

      // Remote announce: 40 F0 15 02 00 0D ..
      if (this->is_remote_announce_frame_(frame)) {
        log_data_frame("Remote announce", frame);
        this->handle_remote_address_collision_(frame->source, "Remote announce collision detected");

      // Remote temperature push: 40 00 55 05 08 81 01 6E 00 .., converted HM
      // 40 00 55 06 08 81 01 71 00 00.
      } else if (frame->opcode1 == OPCODE_TEMPERATURE &&
          frame->data_length >= 4 &&
          frame->data[1] == 0x81) {
        uint8_t raw = frame->data[3] & TEMPERATURE_DATA_MASK;  // raw[7]
        float rmt = static_cast<float>(raw) / TEMPERATURE_CONVERSION_RATIO - TEMPERATURE_CONVERSION_OFFSET;

        // tcc_state.room_temp = rmt; we don't update the state here, we wait for the next status update from master
        log_data_frame("Remote temperature", frame);
        ESP_LOGD(TAG, "Toshiba Wall Remote reports: %.1f °C", rmt);
        this->update_remote_error_(false);
        // Another remote's sensor (never this board's own report).
        if (frame->source != this->remote_address_)
          this->publish_remote_sensor_temperature_(raw);
        // sync_from_received_state(); we don't update the state, we wait for the next status update from master
        // remote temperature is sent regardless of DN32 setting, ac decides wether to use it or ignore it
        

      // Remote error report: 40 FE 55 02 0E 49 AE
      } else if (frame->opcode1 == OPCODE_TEMPERATURE &&
                 frame->data_length == 2 &&
                 frame->data[1] == 0x49) {
        log_data_frame("Remote error report", frame);
        this->update_remote_error_(true);
        if (this->autoreset_errors_) {
          this->autoreset_remote_error_();
        } else {
          ESP_LOGD(TAG, "Ignoring remote error report because autoreset_errors is disabled");
        }

      // Remote PING sent every 30s: 40 00 15 07 08 0C 81 00 00 48 00 ..
      } else if (frame->opcode1 == OPCODE_ERROR_HISTORY &&      // 0x15 envelope
                frame->data_length >= 3 &&
                frame->data[0] == this->command_mode_read_ &&   // 0x08
                frame->data[1] == OPCODE2_PING_PONG &&          // 0x0C
                frame->data[2] == OPCODE2_READ_STATUS) {       // 0x81
        log_data_frame("Remote PING", frame);
        this->record_discovered_address_(frame->source, true);
        
        // Auto-update master address if enabled and different from current
        if (this->master_address_auto_ &&
        frame->dest != this->master_address_) {
          ESP_LOGI(TAG, "Remote ping addressed to new master: 0x%02X, updating master address", frame->dest);
          this->master_address_ = frame->dest;
          this->master_address_confirmed_ = false;
        }
      
      // Remote 40:00:15:06:08:E8:00:01:00:9E:2C that is sent every minute, the master responds with an hourly counter (time on?)
      } else if (is_filter_hours_read(frame, this->command_mode_read_)) {
        log_data_frame("Remote Timer Read", frame);

      } else if (frame->opcode1 == OPCODE_PARAMETER &&
                 frame->data_length >= 3) {
        // Remote command frames (opcode1 0x11)
        char detail[64];
        const RemoteCommandKind kind = describe_remote_command(frame, detail, sizeof(detail));
        if (kind == RemoteCommandKind::FULL_STATE) {
          log_data_frame("Remote command: full state", frame);
          ESP_LOGD(TAG, "  full state: %s", detail);
        } else if (kind == RemoteCommandKind::FUNCTION) {
          log_data_frame("Remote command: function", frame);
          ESP_LOGD(TAG, "  function: %s", detail);
        } else if (kind == RemoteCommandKind::ENERGY_SAVING_PERCENT) {
          log_data_frame("Remote command: energy saving percent", frame);
          ESP_LOGD(TAG, "  energy saving percent: %s", detail);
        } else if (kind == RemoteCommandKind::MODE) {
          log_data_frame("Remote command: mode", frame);
          ESP_LOGD(TAG, "  mode: %s", detail);
        } else if (kind == RemoteCommandKind::POWER_RESET) {
          log_data_frame("Remote command: power consumption reset (inferred)", frame);
        } else if (frame->data[1] == 0x4C) {
          log_data_frame("Remote command: fan/mode/temp change", frame);
        } else if (kind == RemoteCommandKind::POWER_OFF) {
          log_data_frame("Remote command: power off", frame);
        } else if (kind == RemoteCommandKind::POWER_ON) {
          log_data_frame("Remote command: power on", frame);
        } else {
          log_data_frame("Remote command", frame);
        }
      } else {
        // unknown remote message
        log_data_frame("Unknown remote data", frame);
      }

    } else if (frame->opcode1 == OPCODE_PARAMETER &&
               frame->data_length == 4 &&
               frame->data[1] == 0x89) {
      // External room-temperature report frame. Do not key this on a fixed
      // source address (e.g. 0x42), because runtime remote id can vary.

        std::string label = this->ext_temp_sensor_name_.empty()
                    ? "Yaml temp sensor"
                    : this->ext_temp_sensor_name_;
        log_data_frame(label, frame);
        uint8_t raw = frame->data[2] & TEMPERATURE_DATA_MASK;  // raw[7]
        float sensor_temp = static_cast<float>(raw) / TEMPERATURE_CONVERSION_RATIO - TEMPERATURE_CONVERSION_OFFSET;
        ESP_LOGD(TAG, "%s: %.1f °C", label.c_str(), sensor_temp);
    } else {
    // Unknown source handling
    ESP_LOGD(TAG, "Received data from unknown source: %02X", frame->source);
    log_data_frame("Unknown source", frame);

    // Auto-detect master address from master parameters frame
      if (this->master_address_auto_) {
      // First, check for announce ACK pattern from an unknown source: if the
      // raw frame contains 0x0D at byte index 5 and is addressed to this remote,
      // treat that source as the new master.
      if (this->is_announce_ack_frame_(frame)) {
        // Only act on an addressed announce ACK if we haven't already seen one
        // and the initial announce delay has elapsed. ACKs received before the
        // first announce is sent must be for another remote.
        if (this->is_initial_frame_send_block_active_(millis())) {
          ESP_LOGI(TAG, "Ignoring announce ACK (0x0D) from 0x%02X during initial %us announce delay",
                   frame->source, INITIAL_FRAME_SEND_BLOCK_MILLIS / 1000);
        } else if (frame->dest != this->remote_address_) {
          ESP_LOGI(TAG, "Ignoring announce ACK (0x0D) from 0x%02X addressed to remote 0x%02X; this remote is "
                        "0x%02X",
                   frame->source, frame->dest, this->remote_address_);
        } else if (!this->announce_ack_received_) {
          ESP_LOGI(TAG, "Auto-detected master address from announce ACK: 0x%02X, updating master address", frame->source);
          this->master_address_ = frame->source;
          // Mark that we've received the announce ACK so we don't repeatedly auto-update
          this->announce_ack_received_ = true;
          this->remote_reannounce_pending_ = false;
          this->update_frame_validation_();
        } else {
          ESP_LOGV(TAG, "Announce ACK from 0x%02X ignored; announce_ack_received_ already true", frame->source);
        }
      } else {
        // Fallback: Check for master parameters pattern (opcode, length, etc.)
        if (frame->opcode1 == OPCODE_PARAMETER && frame->data_length >= 4) {
          ESP_LOGI(TAG, "Auto-detected master address: 0x%02X, updating master address", frame->source);
          this->master_address_ = frame->source;
        }
      }
      }
    }
    } 
  }

void ToshibaAbClimate::process_received_data_tu2c_(const struct DataFrame *frame) {
  if (frame == nullptr) {
    return;
  }

  const size_t size = frame->size();
  if (size < 4) {
    log_raw_data("TU2C frame too short", frame->raw, size);
    return;
  }

  const uint8_t frame_length = frame->raw[0];
  const uint8_t source = frame->raw[1];
  const uint8_t dest = frame->raw[2];
  // Own TX echoes have already been removed by receive_data_frame(). Any
  // remaining frame from our address therefore belongs to another remote.
  if (source >= TOSHIBA_TU2C_REMOTE_DEFAULT && source <= TOSHIBA_TU2C_REMOTE_MAX &&
      source != TOSHIBA_TU2C_TEMP_SENSOR) {
    this->record_discovered_address_(source, true);
    this->handle_remote_address_collision_(source, "TU2C remote auto-address collision detected");
  }
  const size_t payload_offset = 4;
  const size_t payload_available = size > payload_offset ? size - payload_offset : 0;
  const bool has_tail_signature =
      size >= 3 && frame->raw[size - 3] == 0x00 && frame->raw[size - 2] == 0x3A;

  // Monitor replies do not repeat the sensor ID. Track the most recent query
  // on the bus, including queries made by another remote and F3 keepalives.
  if (frame_length == 0x0C && size >= 9 && dest == this->tu2c_master_address_ &&
      frame->raw[4] == 0x41 && frame->raw[5] == 0x5C && frame->raw[6] == 0x90) {
    this->tu2c_monitor_query_id_ = frame->raw[7];
    this->tu2c_monitor_requester_ = source;
    return;
  }
  if (source == this->tu2c_master_address_ && dest == this->tu2c_monitor_requester_ &&
      size >= 7 && frame->raw[4] == 0x80 &&
      ((frame_length == 0x0C && size >= 9 && frame->raw[5] == 0x5C) ||
       (frame_length == 0x0A && frame->raw[5] == 0xA2))) {
    const uint8_t id = this->tu2c_monitor_query_id_;
    if (id != 0xFF && frame->raw[5] == 0x5C) {
      const uint16_t raw = (static_cast<uint16_t>(frame->raw[6]) << 8) | frame->raw[7];
      this->publish_polled_sensor_value_(id, raw, true);
    }
    if (dest == this->remote_address_ && id == this->last_sensor_query_id_ &&
        this->last_sensor_query_source_ == ReadSource::MONITOR) {
      this->sensor_query_outstanding_ = false;
      this->last_sensor_query_id_ = 0xFF;
    }
    this->tu2c_monitor_query_id_ = 0xFF;
    return;
  }

  if (frame_length == 0x0A && has_tail_signature) {
    log_raw_data("Master keepalive", frame->raw, size);
    ESP_LOGD(TAG, "Master %02X keepalive", source);
    this->record_discovered_address_(source, false);
    last_master_alive_millis_ = millis();
    if (this->connected_binary_sensor_) {
      this->connected_binary_sensor_->publish_state(true);
    }

    if (this->master_address_auto_ && this->master_address_ == 0x00 && source != 0x00) {
      ESP_LOGI(TAG, "Auto-detected master address from TU2C keepalive: 0x%02X", source);
      this->set_master_address(source);
    }
    if (source == this->tu2c_master_address_ && dest == 0xFF && frame->raw[3] == 0xFF)
      this->last_master_keepalive_ms_ = millis();
    return;
  }

  if (frame_length == 0x12 && this->is_tu2c_registration_ack_(frame)) {
    log_raw_data("Master registration ACK frame", frame->raw, size);
    ESP_LOGD(TAG, "Registration ACK from master %02X", source);
    this->announce_ack_received_ = true;
    this->remote_reannounce_pending_ = false;
    return;
  }

  if (frame_length == 0x0C && source == this->tu2c_master_address_ && payload_available >= 4 &&
      frame->raw[payload_offset] == 0x80) {
    log_raw_data("Master ACK frame", frame->raw, size);
    ESP_LOGD(TAG, "ACK from master %02X with counter: %02X:%02X", source, frame->raw[payload_offset + 2],
             frame->raw[payload_offset + 3]);
    return;
  }

  if (frame_length == 0x0C && payload_available >= 2 && frame->raw[payload_offset] == 0x41 &&
      frame->raw[payload_offset + 1] == 0x5C) {
    log_raw_data("Remote keepalive frame", frame->raw, size);
    ESP_LOGD(TAG, "Remote %02X keepalive", source);
    return;
  }

  if (frame_length == 0x0D && payload_available >= 4 && frame->raw[payload_offset] == 0x61 &&
      frame->raw[payload_offset + 1] == 0x38 && size > 7) {
    log_raw_data("Remote room temp frame", frame->raw, size);
    const uint8_t raw_temp = frame->raw[7];
    const float room_temp =
        static_cast<float>(raw_temp) / TEMPERATURE_CONVERSION_RATIO - TEMPERATURE_CONVERSION_OFFSET;
    // The unit's status reports the actual control temperature, as on TCC-Link.
    ESP_LOGD(TAG, "Remote %02X room temp: %.1f (sensor flag=%02X)", source, room_temp, frame->raw[6]);
    return;
  }

  if (dest == 0xFF && payload_available >= STATUS_DATA_TARGET_TEMP_BYTE + 1) {
    const uint8_t status_group = frame->raw[payload_offset];
    const bool is_status_frame = status_group == 0xC0;
    const bool is_extended_status_frame = status_group == 0xA0;

    if ((!is_status_frame && !is_extended_status_frame) || frame->raw[payload_offset + 1] != 0x38) {
      log_raw_data("TU2C data", frame->raw, size);
      return;
    }
    const uint8_t *payload = &frame->raw[payload_offset];
    log_raw_data(is_extended_status_frame ? "TU2C extended status" : "TU2C status", frame->raw, size);
    tcc_state.power = (payload[STATUS_DATA_MODEPOWER_BYTE] & STATUS_DATA_POWER_MASK);
    tcc_state.mode = decode_status_mode(payload[STATUS_DATA_MODEPOWER_BYTE]);
    tcc_state.fan = (payload[STATUS_DATA_FANVENT_BYTE] & STATUS_DATA_FAN_MASK) >> STATUS_DATA_FAN_SHIFT_BITS;
    // Preserve remote-selected half steps even when only three levels are exposed.
    tcc_state.fan_half = (payload[STATUS_DATA_FANVENT_BYTE] & TU2C_STATUS_FAN_HALF_MASK) != 0;
    tcc_state.vent =
        (payload[STATUS_DATA_FANVENT_BYTE] & STATUS_DATA_VENT_MASK) >> STATUS_DATA_VENT_SHIFT_BITS;
    tcc_state.target_temp =
        static_cast<float>(payload[STATUS_DATA_TARGET_TEMP_BYTE]) / TEMPERATURE_CONVERSION_RATIO -
        TEMPERATURE_CONVERSION_OFFSET;
    if (payload_available >= STATUS_DATA_TARGET_TEMP_BYTE + 2 &&
        payload[STATUS_DATA_TARGET_TEMP_BYTE + 1] > 1) {
      tcc_state.room_temp =
          static_cast<float>(payload[STATUS_DATA_TARGET_TEMP_BYTE + 1]) / TEMPERATURE_CONVERSION_RATIO -
          TEMPERATURE_CONVERSION_OFFSET;
    }
    tcc_state.preheating = (payload[STATUS_DATA_FLAGS_BYTE] & 0b00000010) >> 1;
    tcc_state.filter_alert = (payload[STATUS_DATA_FLAGS_BYTE] & 0b10000000) >> 7;
    this->publish_filter_alert_(tcc_state.filter_alert);
    const uint8_t preset_byte =
        is_extended_status_frame ? TU2C_EXTENDED_STATUS_DATA_PRESET_BYTE : TU2C_STATUS_DATA_PRESET_BYTE;
    if (payload_available > preset_byte) {
      tcc_state.preset = payload[preset_byte];
    }

    ESP_LOGD(
        TAG,
        "TU2C %sstatus: power=%d mode=%02X fan=%02X%s vent=%02X target=%.1f room=%.1f preset=%02X preheat=%d filter=%d",
        is_extended_status_frame ? "extended " : "", tcc_state.power, tcc_state.mode, tcc_state.fan,
        tcc_state.fan_half ? "+half" : "", tcc_state.vent,
        tcc_state.target_temp, tcc_state.room_temp, tcc_state.preset, tcc_state.preheating, tcc_state.filter_alert);
    sync_from_received_state();
    return;
  }

  log_raw_data("TU2C data", frame->raw, size);
}

bool ToshibaAbClimate::receive_data(const std::vector<uint8_t> data) {
  auto frame = DataFrame();

  for (size_t i = 0; i < data.size(); i++) {
    frame.raw[i] = data[i];
  }

  return receive_data_frame(&frame);
}

bool ToshibaAbClimate::receive_data_frame(const struct DataFrame *frame) {
  if (frame->is_estia()) {
    // Estia A0-protocol: CRC-16/MCRF4XX
    size_t fsz = frame->estia_size();
    if (!frame->validate_estia_crc()) {
      ESP_LOGD(TAG, "CRC FAIL (recv=0x%04X calc=0x%04X size=%d)",
               frame->estia_crc_received(), frame->calculate_estia_crc(), fsz);
      // Dump full frame with decode attempt
      {
        std::string hex;
        char hbuf[4];
        // Reconstruct full frame with A0:00 prefix
        hex += "A0:00:";
        for (size_t i = 0; i < fsz; i++) {
          if (i > 0) hex += ':';
          snprintf(hbuf, sizeof(hbuf), "%02X", frame->raw[i]);
          hex += hbuf;
        }
        ESP_LOGD(TAG, "  raw: %s", hex.c_str());

        uint8_t ft = frame->raw[0];
        uint8_t fl = frame->raw[1];
        const char *type_name = "???";
        switch (ft) {
          case 0x10: type_name = "HEARTBEAT"; break;
          case 0x11: type_name = "COMMAND"; break;
          case 0x15: type_name = "DATA_REQ"; break;
          case 0x18: type_name = "ACK/RESP"; break;
          case 0x1C: type_name = "STATE_CHG"; break;
          case 0x55: type_name = "STATUS_SHORT"; break;
          case 0x58: type_name = "STATUS"; break;
        }
        uint16_t src = (fsz > 4) ? ((frame->raw[3] << 8) | frame->raw[4]) : 0;
        uint16_t dst = (fsz > 6) ? ((frame->raw[5] << 8) | frame->raw[6]) : 0;
        const char *src_name = "???";
        if (src == 0x0800) src_name = "MASTER";
        else if (src == 0x0040) src_name = "REMOTE";
        else if (src == 0x0041) src_name = "0-10V";
        else if (src == 0x0390) src_name = "KNX-GW";
        const char *dst_name = "???";
        if (dst == 0x0800) dst_name = "MASTER";
        else if (dst == 0x0040) dst_name = "REMOTE";
        else if (dst == 0x0041) dst_name = "0-10V";
        else if (dst == 0x00FE) dst_name = "BROADCAST";
        else if (dst == 0x0390) dst_name = "KNX-GW";
        ESP_LOGD(TAG, "  type=0x%02X(%s) len=%u src=0x%04X(%s) dst=0x%04X(%s)",
                 ft, type_name, fl, src, src_name, dst, dst_name);
        if (fsz > 8) {
          ESP_LOGD(TAG, "  dtype=%02X:%02X", frame->raw[7], frame->raw[8]);
        }
      }
      this->record_crc_failure_();
      return false;
    }
    if (this->is_own_tx_echo_(frame)) return true;
    const uint16_t source_address = (uint16_t(frame->raw[3]) << 8) | frame->raw[4];
    if (source_address <= 0xFF)
      this->handle_remote_address_collision_(source_address, "A0 remote-address collision");
    uint8_t frame_type = frame->raw[0];
    uint8_t frame_len = frame->raw[1];
    ESP_LOGV(TAG, "RX frame: type=0x%02X len=%d src=0x%02X%02X dst=0x%02X%02X",
             frame_type, frame_len,
             frame->raw[3], frame->raw[4],
             frame->raw[5], frame->raw[6]);
    log_raw_data("Estia", frame->raw, fsz);

    // Verbose decode of all Estia frames
    {
      uint16_t src_addr = (frame->raw[3] << 8) | frame->raw[4];
      uint16_t dst_addr = (frame->raw[5] << 8) | frame->raw[6];
      uint16_t dtype = (frame_len >= 7) ? ((frame->raw[7] << 8) | frame->raw[8]) : 0;

      const char *src_name = "???";
      if (src_addr == 0x0800) src_name = "MASTER";
      else if (src_addr == 0x0040) src_name = "REMOTE";
      else if (src_addr == 0x0041) src_name = "0-10V";
      else if (src_addr == 0x0390) src_name = "KNX-GW";

      const char *dst_name = "???";
      if (dst_addr == 0x0800) dst_name = "MASTER";
      else if (dst_addr == 0x0040) dst_name = "REMOTE";
      else if (dst_addr == 0x0041) dst_name = "0-10V";
      else if (dst_addr == 0x00FE) dst_name = "BROADCAST";
      else if (dst_addr == 0x0390) dst_name = "KNX-GW";

      const char *type_name = "???";
      switch (frame_type) {
        case 0x10: type_name = "HEARTBEAT"; break;
        case 0x11: type_name = "COMMAND"; break;
        case 0x15: type_name = "DATA_REQ"; break;
        case 0x17: type_name = "SENSOR_REQ"; break;
        case 0x18: type_name = "ACK/DATA_RESP"; break;
        case 0x1A: type_name = "SENSOR_RESP"; break;
        case 0x1C: type_name = "STATE_CHANGE"; break;
        case 0x55: type_name = "STATUS_SHORT"; break;
        case 0x58: type_name = "STATUS"; break;
      }

      ESP_LOGV(TAG, "  %s(0x%02X) %s(0x%04X)->%s(0x%04X) dtype=%02X:%02X",
               type_name, frame_type, src_name, src_addr, dst_name, dst_addr,
               frame->raw[7], frame->raw[8]);

      // Decode known dtype payloads
      if (frame_type == 0x15 && dtype == 0x000C && frame_len >= 12 && frame->raw[9] == 0x81) {
        ESP_LOGV(TAG, "Remote PING (A0 keep-alive)");
      } else if (dtype == 0x03C6 && frame_len >= 15) {
        // Status/state change with DHW, Zone 1 and Zone 2 setpoints. These
        // bytes were previously logged as current/setpoint/outdoor, but the
        // setpoint changes in issue #197 show that interpretation is wrong.
        uint8_t flags = frame->raw[9];
        float dhw_setpoint = frame->raw[12] / 2.0f - 16.0f;
        float zone1_setpoint = frame->raw[13] / 2.0f - 16.0f;
        float zone2_setpoint = frame->raw[14] / 2.0f - 16.0f;
        ESP_LOGV(TAG, "    flags=0x%02X [%s%s%s] mode=0x%02X unknown=0x%02X",
                 flags,
                 (flags & 0x01) ? "POWER " : "",
                 (flags & 0x20) ? "COOL " : "",
                 (flags & 0x40) ? "HEAT " : "",
                 frame->raw[10], frame->raw[11]);
        ESP_LOGV(TAG, "    DHW=%.1f°C(0x%02X) zone1=%.1f°C(0x%02X) zone2=%.1f°C(0x%02X)",
                 dhw_setpoint, frame->raw[12], zone1_setpoint, frame->raw[13], zone2_setpoint, frame->raw[14]);
        if (frame_len >= 18) {
          float r15 = frame->raw[15] / 2.0f - 16.0f;
          float r16 = frame->raw[16] / 2.0f - 16.0f;
          float r17 = frame->raw[17] / 2.0f - 16.0f;
          ESP_LOGV(TAG, "    effective targets: DHW=%.1f°C(0x%02X) zone1=%.1f°C(0x%02X) zone2=%.1f°C(0x%02X)",
                   r15, frame->raw[15], r16, frame->raw[16], r17, frame->raw[17]);
        }
      } else if (dtype == 0x03C1 && frame_len >= 10) {
        // Setpoint command. Zone 1 heat/cool put the encoded temperature
        // directly after the selector, while DHW (selector 0x08) puts it in
        // the fourth value slot.
        uint8_t subcmd = frame->raw[9];
        uint8_t temp_enc = subcmd == 0x08 && frame_len >= 12 ? frame->raw[12] : frame->raw[10];
        float temp = temp_enc / 2.0f - 16.0f;
        ESP_LOGV(TAG, "    SETPOINT %s temp=%.1f°C(0x%02X)",
                 subcmd == 0x01 ? "ZONE1 COOL" : (subcmd == 0x02 ? "ZONE1 HEAT" : (subcmd == 0x08 ? "DHW" : "UNKNOWN")),
                 temp, temp_enc);
      } else if (dtype == 0x03C0) {
        // Mode command
        uint8_t cmd = frame->raw[9];
        ESP_LOGV(TAG, "    MODE %s(0x%02X)", cmd == 0x01 ? "COOL" : (cmd == 0x02 ? "HEAT" : "???"), cmd);
      } else if (dtype == 0x03C4 && frame_len >= 11) {
        // Independent feature selectors, including boost and Automatik.
        ESP_LOGV(TAG, "    FEATURE selector=0x%02X value=0x%02X", frame->raw[9], frame->raw[10]);
      } else if (dtype == 0x0041) {
        // Independent operation switches sharing one dtype.
        uint8_t cmd = frame->raw[9];
        const char *operation =
            cmd == 0x23
                ? "ZONE1 ON"
                : (cmd == 0x22 ? "ZONE1 OFF" : (cmd == 0x2C ? "DHW ON" : (cmd == 0x28 ? "DHW OFF" : "UNKNOWN")));
        ESP_LOGV(TAG, "    OPERATION %s(0x%02X)", operation, cmd);
      } else if (dtype == 0x00A1) {
        // ACK — decode what was acknowledged
        uint8_t ack_d1 = frame->raw[9];
        uint8_t ack_d2 = frame->raw[10];
        const char *ack_what = "???";
        if (ack_d1 == 0x03 && ack_d2 == 0xC0) ack_what = "MODE";
        else if (ack_d1 == 0x03 && ack_d2 == 0xC1) ack_what = "SETPOINT";
        else if (ack_d1 == 0x03 && ack_d2 == 0xC4) ack_what = "FEATURE";
        else if (ack_d1 == 0x00 && ack_d2 == 0x41) ack_what = "POWER";
        else if (ack_d1 == 0x00 && ack_d2 == 0x5F) ack_what = "DEMAND";
        ESP_LOGV(TAG, "    ACK for %s(%02X:%02X)", ack_what, ack_d1, ack_d2);
      } else if (dtype == 0x005F && fsz >= 14) {
        ESP_LOGV(TAG, "    DEMAND command AI1=%u AI2=%u AI3=%u", frame->raw[9], frame->raw[10], frame->raw[11]);
      } else if (dtype == 0x009F) {
        // Interface status and master echo use different payload offsets.
        // 0x14 is not a decoded minimum temperature; demand meaning depends on DN 680.
        if (frame_type == 0x55 && fsz >= 16)
          ESP_LOGV(TAG, "    DEMAND interface AI1=%u AI2=%u AI3=%u", frame->raw[10], frame->raw[12], frame->raw[13]);
        else if (frame_type == 0x58 && fsz >= 17)
          ESP_LOGV(TAG, "    DEMAND master echo AI1=%u AI2=%u AI3=%u", frame->raw[9], frame->raw[13], frame->raw[14]);
      } else if (dtype == 0x00E8 && frame_len >= 10) {
        uint8_t subtype = frame->raw[9];
        if (frame_type == 0x15) {
          ESP_LOGV(TAG, "    DATA_REQ E8:%02X (%s)", subtype,
                   subtype == 0xC0 ? "temperatures" : (subtype == 0xC1 ? "operating hours" : "???"));
        } else if (frame_type == 0x18 && subtype == 0xC1 && frame_len >= 26) {
          uint16_t comp_h = (frame->raw[18] << 8) | frame->raw[19];
          uint16_t pump_h = (frame->raw[20] << 8) | frame->raw[21];
          uint16_t heat_h = (frame->raw[26] << 8) | frame->raw[27];
          ESP_LOGV(TAG, "    E8:C1 heating_compressor=%uh waterpump=%uh backup_heater=%uh", comp_h, pump_h, heat_h);
          // Dump all data bytes for further analysis
          std::string data_hex;
          char hbuf[4];
          for (size_t i = 12; i < fsz - 2; i++) {
            snprintf(hbuf, sizeof(hbuf), "%02X ", frame->raw[i]);
            data_hex += hbuf;
          }
          ESP_LOGV(TAG, "    E8:C1 data[12..]: %s", data_hex.c_str());
        } else if (frame_type == 0x18 && subtype == 0xC0) {
          // E8:C0 response — dump raw bytes; telemetry uses field-specific scales
          std::string decode;
          char dbuf[32];
          for (size_t i = 12; i < fsz - 2; i++) {
            snprintf(dbuf, sizeof(dbuf), "[%zu]=0x%02X ", i, frame->raw[i]);
            decode += dbuf;
          }
          ESP_LOGV(TAG, "    E8:C0 data: %s", decode.c_str());
        }
      } else if (frame_type == 0x10) {
        // Heartbeat — just note it
        ESP_LOGV(TAG, "    heartbeat from master");
      } else if (dtype == 0x0049 || (frame_len >= 8 && frame->raw[8] == 0x49)) {
        // Possible error/alarm frame
        ESP_LOGV(TAG, "    ALARM/ERROR dtype=%02X:%02X", frame->raw[7], frame->raw[8]);
        for (size_t i = 9; i < fsz - 2 && i < (size_t)(frame_len + 2); i++) {
          ESP_LOGV(TAG, "    data[%zu]=0x%02X", i, frame->raw[i]);
        }
      } else {
        // Unknown dtype — dump payload
        if (frame_len > 7) {
          std::string payload_hex;
          char pbuf[4];
          for (size_t i = 9; i < fsz - 2; i++) {
            snprintf(pbuf, sizeof(pbuf), "%02X ", frame->raw[i]);
            payload_hex += pbuf;
          }
          ESP_LOGV(TAG, "    payload: %s", payload_hex.c_str());
        }
      }
    }

    this->publish_estia_telemetry_(frame);

    // Heartbeat (0x10) — mark as connected
    if (frame_type == 0x10) {
      const uint16_t source = (uint16_t(frame->raw[3]) << 8) | frame->raw[4];
      if (fsz >= 11 && source == this->estia_master_address_ &&
          frame->raw[7] == 0x00 && frame->raw[8] == OPCODE2_READ_ALIVE)
        this->last_master_keepalive_ms_ = millis();
      last_master_alive_millis_ = millis();
      if (this->connected_binary_sensor_) {
        this->connected_binary_sensor_->publish_state(true);
      }
    }

    // Master Status broadcast (0x58) with dtype 03:C6 — main status with temperatures
    // Layout after A0:00 prefix (raw[]):
    //   [0]=type [1]=len [2]=00 [3:4]=src [5:6]=dst
    //   [7:8]=dtype(03:C6) [9]=flags [10]=mode [11]=???
    //   [12]=DHW setpoint [13]=Zone 1 setpoint [14]=Zone 2 setpoint
    //   [15:17]=effective DHW and heating-curve targets
    if (frame_type == 0x58 && frame_len >= 15 && frame->raw[7] == 0x03 && frame->raw[8] == 0xC6) {
      uint8_t flags = frame->raw[9];
      float dhw_setpoint = frame->raw[12] / 2.0f - 16.0f;
      float zone1_setpoint = frame->raw[13] / 2.0f - 16.0f;
      float zone2_setpoint = frame->raw[14] / 2.0f - 16.0f;

      // Bit 0 is the heating/cooling operation switch. DHW has its own bit 1,
      // and its own 2C/28 command, so this is not whole-system power.
      bool zone1_on = (flags & 0x01) != 0;
      bool dhw_active = (flags & 0x02) != 0;
      bool is_cooling = (flags & 0x20) != 0;
      bool is_heating = (flags & 0x40) != 0;
      bool automatik = (frame->raw[10] & 0x04) != 0;
      bool dhw_boost = (frame->raw[10] & 0x40) != 0;
      this->publish_estia_feature_states_(frame->raw[10]);
      this->publish_estia_zone1_state_(zone1_on, is_cooling, is_heating, automatik, zone1_setpoint);
      this->publish_estia_zone_state_(this->zone2_climate_, zone1_on, is_cooling, automatik, zone2_setpoint);

      ESP_LOGV(TAG, "Status: power=%s flags=0x%02X %s DHW=%.1f°C zone1=%.1f°C zone2=%.1f°C",
               zone1_on ? "ON" : "OFF", flags,
               is_cooling ? "COOL" : (is_heating ? "HEAT" : "???"),
               dhw_setpoint, zone1_setpoint, zone2_setpoint);

      // Initial status after network is ready, or on the first 0x58 without networking.
#ifdef USE_NETWORK
      if (!estia_was_connected_ && network::is_connected()) {
#else
      if (!estia_was_connected_) {
#endif
        const char *mode_str = is_cooling ? "COOL" : (is_heating ? "HEAT" : "???");
        ESP_LOGI(TAG, "Heat pump connected — power: %s, mode: %s, DHW: %.1f°C, zone 1: %.1f°C, zone 2: %.1f°C",
                 zone1_on ? "ON" : "OFF", mode_str, dhw_setpoint, zone1_setpoint, zone2_setpoint);
        estia_was_connected_ = true;
      }

      int changes = 0;

      // The main climate entity is DHW-only. Bit 0x02 reports whether DHW
      // production is enabled independently of the heating/cooling operation switch.
      climate::ClimateMode new_mode = dhw_active ? climate::CLIMATE_MODE_HEAT : climate::CLIMATE_MODE_OFF;
      if (this->mode != new_mode) {
        ESP_LOGI(TAG, "Status: DHW=%s", dhw_active ? "ON" : "OFF");
        this->mode = new_mode;
        changes++;
      }

      // The main Estia climate entity represents DHW, so publish its setpoint.
      if (this->target_temperature != dhw_setpoint) {
        ESP_LOGI(TAG, "Status: DHW setpoint=%.1f°C", dhw_setpoint);
        this->target_temperature = dhw_setpoint;
        changes++;
      }

      climate::ClimatePreset new_preset =
          dhw_boost ? climate::CLIMATE_PRESET_BOOST : climate::CLIMATE_PRESET_NONE;
      if (!this->preset.has_value() || this->preset.value() != new_preset) {
        ESP_LOGI(TAG, "Status: DHW boost=%s", dhw_boost ? "ON" : "OFF");
        this->preset = new_preset;
        changes++;
      }

      if (changes > 0) {
        this->publish_state();
      }

      if (this->dhw_setpoint_sensor_ != nullptr)
        this->dhw_setpoint_sensor_->publish_state(dhw_setpoint);
      if (this->zone1_setpoint_sensor_ != nullptr)
        this->zone1_setpoint_sensor_->publish_state(zone1_setpoint);
      if (this->zone2_setpoint_sensor_ != nullptr)
        this->zone2_setpoint_sensor_->publish_state(zone2_setpoint);

      // Also expose all six raw status temperatures while their purposes are
      // still being identified. The established climate and outdoor states
      // above remain unchanged.
      if (this->temp1_sensor_ != nullptr) {
        this->temp1_sensor_->publish_state(dhw_setpoint);
      }
      if (this->temp2_sensor_ != nullptr) {
        this->temp2_sensor_->publish_state(zone1_setpoint);
      }
      if (this->temp3_sensor_ != nullptr) {
        this->temp3_sensor_->publish_state(zone2_setpoint);
      }
      if (frame_len >= 18) {
        if (this->temp4_sensor_ != nullptr) {
          this->temp4_sensor_->publish_state(frame->raw[15] / 2.0f - 16.0f);
        }
        if (this->temp5_sensor_ != nullptr) {
          this->temp5_sensor_->publish_state(frame->raw[16] / 2.0f - 16.0f);
        }
        if (this->temp6_sensor_ != nullptr) {
          this->temp6_sensor_->publish_state(frame->raw[17] / 2.0f - 16.0f);
        }
      }

      last_master_alive_millis_ = millis();
      if (this->connected_binary_sensor_) {
        this->connected_binary_sensor_->publish_state(true);
      }
    }

    // State change broadcast (0x1C) with dtype 03:C6 — immediate update after power/mode/setpoint change
    // Layout same as 0x58: [9]=flags, then DHW/Zone 1/Zone 2 setpoints.
    if (frame_type == 0x1C && frame_len >= 15 && frame->raw[7] == 0x03 && frame->raw[8] == 0xC6) {
      uint8_t flags = frame->raw[9];
      bool zone1_on = (flags & 0x01) != 0;
      bool dhw_active = (flags & 0x02) != 0;
      bool is_cooling = (flags & 0x20) != 0;
      bool is_heating = (flags & 0x40) != 0;
      bool automatik = (frame->raw[10] & 0x04) != 0;
      bool dhw_boost = (frame->raw[10] & 0x40) != 0;
      this->publish_estia_feature_states_(frame->raw[10]);
      float dhw_setpoint = frame->raw[12] / 2.0f - 16.0f;
      float zone1_setpoint = frame->raw[13] / 2.0f - 16.0f;
      float zone2_setpoint = frame->raw[14] / 2.0f - 16.0f;

      this->publish_estia_zone1_state_(zone1_on, is_cooling, is_heating, automatik, zone1_setpoint);
      this->publish_estia_zone_state_(this->zone2_climate_, zone1_on, is_cooling, automatik, zone2_setpoint);

      climate::ClimateMode new_mode = dhw_active ? climate::CLIMATE_MODE_HEAT : climate::CLIMATE_MODE_OFF;

      ESP_LOGV(TAG, "State change: flags=0x%02X power=%s %s DHW=%.1f°C zone1=%.1f°C zone2=%.1f°C",
               flags, zone1_on ? "ON" : "OFF",
               is_cooling ? "COOL" : (is_heating ? "HEAT" : "???"),
               dhw_setpoint, zone1_setpoint, zone2_setpoint);

      int changes = 0;
      if (this->mode != new_mode) {
        ESP_LOGI(TAG, "Status: DHW=%s", dhw_active ? "ON" : "OFF");
        this->mode = new_mode;
        changes++;
      }
      if (this->target_temperature != dhw_setpoint) {
        ESP_LOGI(TAG, "Status: DHW setpoint=%.1f°C", dhw_setpoint);
        this->target_temperature = dhw_setpoint;
        changes++;
      }
      climate::ClimatePreset new_preset =
          dhw_boost ? climate::CLIMATE_PRESET_BOOST : climate::CLIMATE_PRESET_NONE;
      if (!this->preset.has_value() || this->preset.value() != new_preset) {
        ESP_LOGI(TAG, "Status: DHW boost=%s", dhw_boost ? "ON" : "OFF");
        this->preset = new_preset;
        changes++;
      }
      if (this->dhw_setpoint_sensor_ != nullptr)
        this->dhw_setpoint_sensor_->publish_state(dhw_setpoint);
      if (this->zone1_setpoint_sensor_ != nullptr)
        this->zone1_setpoint_sensor_->publish_state(zone1_setpoint);
      if (this->zone2_setpoint_sensor_ != nullptr)
        this->zone2_setpoint_sensor_->publish_state(zone2_setpoint);
      if (changes > 0) {
        this->publish_state();
      }
    }

    // EF replies carry no sensor ID. Only consume replies addressed to this
    // component, since a physical remote can query the same channel concurrently.
    if (frame_type == 0x1A && frame_len >= 13 && frame->raw[7] == 0x00 && frame->raw[8] == 0xEF) {
      const uint16_t source = (static_cast<uint16_t>(frame->raw[3]) << 8) | frame->raw[4];
      const uint16_t destination = (static_cast<uint16_t>(frame->raw[5]) << 8) | frame->raw[6];
      if (source != this->estia_master_address_ || destination != this->estia_source_address_) {
        ESP_LOGV(TAG, "Ignoring A0 sensor response from 0x%04X to 0x%04X", source, destination);
      } else if (!this->sensor_query_outstanding_ || this->last_sensor_query_id_ == 0xFF) {
        ESP_LOGV(TAG, "Ignoring unsolicited A0 sensor response addressed to us");
      } else {
        const uint8_t sensor_id = this->last_sensor_query_id_;
        if (frame->raw[11] == 0x00 && frame->raw[12] == 0xA2) {
          ESP_LOGW(TAG, "0x1A: sensor id=0x%02X returned A2 (undefined/not supported)", sensor_id);
        } else if (frame_len >= 13 && frame->raw[11] == 0x00 && frame->raw[12] == 0x2C) {
          const uint16_t value = (static_cast<uint16_t>(frame->raw[13]) << 8) | frame->raw[14];
          for (auto &polled_sensor : this->polled_sensors_) {
            if (polled_sensor.is(sensor_id) && polled_sensor.sensor != nullptr) {
              const float scaled = static_cast<float>(value) * polled_sensor.scale;
              polled_sensor.sensor->publish_state(scaled);
              ESP_LOGD(TAG, "0x1A sensor: id=0x%02X raw=0x%04X -> %.3f", sensor_id, value, scaled);
              break;
            }
          }
        } else {
          log_raw_data("0x1A unrecognized", frame->raw, fsz);
        }
        this->sensor_query_outstanding_ = false;
        this->last_sensor_query_id_ = 0xFF;
      }
    }

    // ACK (0x18) with dtype 00:A1 — general ACK handler
    // Format: 18:LL:00:SRC:DST:00:A1:XX:YY:CRC where XX:YY = acknowledged dtype
    if (frame_type == 0x18 && frame_len >= 9 && frame->raw[7] == 0x00 && frame->raw[8] == 0xA1) {
      const uint16_t destination = (static_cast<uint16_t>(frame->raw[5]) << 8) | frame->raw[6];
      const uint16_t source = (uint16_t(frame->raw[3]) << 8) | frame->raw[4];
      if (source != this->estia_master_address_ || destination != this->estia_source_address_) {
        ESP_LOGV(TAG, "Ignoring A0 ACK addressed to 0x%04X (ours is 0x%04X)", destination,
                 this->estia_source_address_);
        return true;
      }
      uint16_t acked_dtype = (frame->raw[9] << 8) | frame->raw[10];
      ESP_LOGD(TAG, "ACK for dtype %02X:%02X", frame->raw[9], frame->raw[10]);

      // Clear pending command if this ACK matches
      if (!estia_pending_cmd_.empty() && acked_dtype == estia_pending_ack_dtype_) {
        ESP_LOGD(TAG, "Command acknowledged (attempt %u)", estia_cmd_attempts_);
        estia_pending_cmd_.clear();
        estia_cmd_attempts_ = 0;
      }

      // Mode ACK triggers deferred power on
      if (acked_dtype == 0x03C0 && this->estia_zone1_on_pending_) {
        ESP_LOGD(TAG, "Mode ACK received, enabling Zone 1 heating/cooling operation");
        this->estia_zone1_on_pending_ = false;
        this->cancel_timeout("estia_poweron");
        this->send_estia_zone1_operation(true);
      }
      if (acked_dtype == 0x03C4 && this->estia_mode_after_automatik_.has_value()) {
        const climate::ClimateMode mode = *this->estia_mode_after_automatik_;
        this->estia_mode_after_automatik_.reset();
        this->set_estia_zone1_operating_mode_(mode);
      }
    }

    const uint16_t demand_source = (uint16_t(frame->raw[3]) << 8) | frame->raw[4];
    const uint16_t demand_destination = (uint16_t(frame->raw[5]) << 8) | frame->raw[6];
    // Master echo: 58:0D:00:08:00:00:FE:00:9F:<AI1>:...:<AI2>:<AI3>:CRC16.
    // Learn the pump's retained state without first emitting a zero heartbeat.
    if (frame_type == 0x58 && fsz >= 17 && demand_source == this->estia_master_address_ &&
        (demand_destination == 0x00FE || demand_destination == this->estia_source_address_ ||
         demand_destination == 0x0041) && frame->raw[7] == 0x00 && frame->raw[8] == 0x9F) {
      this->update_estia_demand_(frame->raw[9], frame->raw[13], frame->raw[14]);
    }
    // Physical/emulated interface reports use 00:<AI1>:14:<AI2>:<AI3>.
    if (demand_source == 0x0041 && demand_destination == this->estia_master_address_) {
      if (frame_type == 0x55 && fsz >= 16 && frame->raw[7] == 0x00 && frame->raw[8] == 0x9F &&
          frame->raw[9] == 0x00) {
        this->update_estia_demand_(frame->raw[10], frame->raw[12], frame->raw[13]);
      } else if (frame_type == 0x11 && fsz >= 14 && frame->raw[7] == 0x00 && frame->raw[8] == 0x5F) {
        this->update_estia_demand_(frame->raw[9], frame->raw[10], frame->raw[11]);
      }
    }

    // Alarm/error frames (dtype xx:49) — log at WARN level
    if (frame_len >= 8 && (frame->raw[8] == 0x49 || frame->raw[7] == 0x49)) {
      uint8_t error_byte = (frame_len > 9) ? frame->raw[9] : 0;
      const char *error_desc = "unknown";
      if (error_byte >= 0x01 && error_byte <= 0x0D) error_desc = "hydro unit (A-series)";
      else if (error_byte >= 0x41 && error_byte <= 0x52) error_desc = "communication (E-series)";
      else if (error_byte >= 0x63 && error_byte <= 0x7F) error_desc = "sensor (F-series)";
      else if (error_byte >= 0x81 && error_byte <= 0x84) error_desc = "compressor (H-series)";
      else if (error_byte >= 0xC2 && error_byte <= 0xDD) error_desc = "configuration (L-series)";
      else if (error_byte >= 0xE3 && error_byte <= 0xFF) error_desc = "protection (P-series)";
      ESP_LOGW(TAG, "ALARM: error=0x%02X (%s)", error_byte, error_desc);
    }

    return true;
  }
  // Wrapped TU2C and first-generation Estia frames both carry an additive
  // checksum as the final byte before the (already stripped) A0 delimiter.
  if (frame->is_tu2c()) {
    const size_t size = frame->size();
    if (size < 2 || frame->raw[size - 1] != calculate_tu2c_crc(frame->raw, size - 1)) {
      ESP_LOGW(TAG, "TU2C checksum failed");
      this->record_crc_failure_();
      return false;
    }
  }
  DataFrame auto_detected_frame{};
  if (this->should_auto_detect_frame_format_() && this->is_hm_wire_frame_from_master_(frame)) {
    auto_detected_frame = *frame;
    if (this->maybe_auto_detect_hm_frame_(&auto_detected_frame)) {
      frame = &auto_detected_frame;
    }
  }

  // HM A0:00-wrapped frames: the reader checked the wire CRC-16 trailer
  // before canonicalising, which replaced it with a matching XOR checksum.
  if (frame->hm_crc16_checked() && !frame->validate_hm_crc16()) {
    this->record_crc_failure_();
    ESP_LOGW(TAG, "HM CRC-16 check failed (received=0x%04X calculated=0x%04X)", frame->hm_crc16_received(),
             frame->hm_crc16_calculated());
    log_data_frame("Failed frame", frame);
    return false;
  }

  // Classic TCC-Link frames end in an XOR checksum, so a mismatch means the
  // frame is corrupt: drop it. That includes classic frames on an HM bus.
  // Wrapped HM frames were already checked against their CRC-16 above.
  const uint8_t received_crc = frame->crc();
  const uint8_t calculated_crc = frame->calculate_crc();
  if (!frame->is_tu2c() && !frame->hm_crc16_checked() && received_crc != calculated_crc) {
    this->record_crc_failure_();
    // The XOR syndrome helps distinguish a recurring flipped bit from
    // broader line noise, although it cannot identify the affected byte.
    ESP_LOGW(TAG, "CRC check failed (received=0x%02X calculated=0x%02X syndrome=0x%02X)",
             received_crc, calculated_crc, received_crc ^ calculated_crc);
    log_data_frame("Failed frame", frame);
    return false;
  }
  // >>> Drop our own TX echo frames (remote-labeled, identical bytes)
  if (this->is_own_tx_echo_(frame)) {
    ESP_LOGV(TAG, "Echo detected and ignored: [%s]", frame_to_hex_string(frame).c_str());
    return true;  // swallow quietly
  }

  this->handle_pending_command_ack_(frame);
#ifdef USE_TOSHIBA_AB_FUNCTIONS
  if (!frame->is_tu2c() && !frame->is_estia())
    this->function_frame_seen_(frame);
#endif

  // still notify any listeners of real frames
  this->set_data_received_callback_.call(frame);
  if (frame->is_tu2c()) {
    if (this->data_reader.frame_format() == FrameFormat::ESTIA) {
      process_received_data_estia_first_gen_(frame);
    } else {
      process_received_data_tu2c_(frame);
    }
  } else {
    process_received_data(frame);
  }
  return true;
}

void ToshibaAbClimate::record_discovered_address_(uint8_t address, bool remote) {
  if (millis() - this->boot_millis_ > BUS_DISCOVERY_PERIOD_MILLIS) return;
  std::bitset<256> &addresses = remote ? this->discovered_remotes_ : this->discovered_indoor_units_;
  if (addresses.test(address)) return;

  addresses.set(address);
  ESP_LOGI(TAG, "Discovered %s keepalive address 0x%02X", remote ? "remote" : "indoor unit", address);
  this->publish_bus_inventory_();
}

void ToshibaAbClimate::publish_bus_inventory_() {
  if (this->indoor_unit_count_text_sensor_ != nullptr)
    this->indoor_unit_count_text_sensor_->publish_state(std::to_string(this->discovered_indoor_units_.count()));
  if (this->remote_count_text_sensor_ != nullptr)
    this->remote_count_text_sensor_->publish_state(std::to_string(this->discovered_remotes_.count()));

  std::string indoor_units;
  std::string remote_addresses;
  char address[8];
  for (size_t i = 0; i < 256; i++) {
    if (this->discovered_indoor_units_.test(i)) {
      std::snprintf(address, sizeof(address), "0x%02X", static_cast<unsigned>(i));
      if (!indoor_units.empty()) indoor_units += ", ";
      indoor_units += address;
      indoor_units += " (indoor unit)";
    }
    if (this->discovered_remotes_.test(i)) {
      std::snprintf(address, sizeof(address), "0x%02X", static_cast<unsigned>(i));
      if (!remote_addresses.empty()) remote_addresses += ", ";
      remote_addresses += address;
    }
  }
  if (indoor_units.empty()) indoor_units = "None detected";
  if (remote_addresses.empty()) remote_addresses = "None detected";
  if (this->indoor_units_text_sensor_ != nullptr) this->indoor_units_text_sensor_->publish_state(indoor_units);
  if (this->remote_addresses_text_sensor_ != nullptr)
    this->remote_addresses_text_sensor_->publish_state(remote_addresses);
}


void ToshibaAbClimate::record_crc_failure_() {
  this->crc_failure_count_++;
  if (this->failed_crcs_sensor_ != nullptr) {
    this->failed_crcs_sensor_->publish_state(this->failed_crcs_sensor_->state + 1);
  }
}

void ToshibaAbClimate::publish_reader_diagnostics_() {
  const uint32_t now = millis();
  const uint32_t elapsed_ms = now - this->last_diagnostics_publish_ms_;
  this->last_diagnostics_publish_ms_ = now;
  const uint32_t noise_errors = this->data_reader.consume_reset_count();

  if (this->noise_rate_sensor_ != nullptr) {
    this->noise_rate_sensor_->publish_state(elapsed_ms == 0 ? 0.0f : noise_errors * 60000.0f / elapsed_ms);
  }

  this->crc_history_counts_[this->crc_history_next_] = this->crc_failure_count_;
  this->crc_failure_count_ = 0;
  this->crc_history_next_ = (this->crc_history_next_ + 1) % CRC_HISTORY_SIZE;

  uint32_t failures_5min = 0;
  for (const uint32_t count : this->crc_history_counts_) {
    failures_5min += count;
  }
  if (this->crc_failures_5min_sensor_ != nullptr) {
    this->crc_failures_5min_sensor_->publish_state(failures_5min);
  }
}

#if TOSHIBA_AB_RAW_LOG
bool ToshibaAbClimate::raw_log_enabled_() const {
#ifdef USE_LOGGER
  if (logger::global_logger == nullptr)
    return false;
#ifdef USE_LOGGER_RUNTIME_TAG_LEVELS
  // ESPHome has no public query for a tag's effective level, so format the
  // line and let the logger apply the tcc_link.raw level.
  return true;
#else
  return logger::global_logger->get_log_level() >= ESPHOME_LOG_LEVEL_VERBOSE;
#endif
#else
  return false;
#endif
}

// Called from loop() outside the read loop, so the line buffer and the logger
// are never on the stack beneath DataFrameReader::put() or frame processing.
__attribute__((noinline)) void ToshibaAbClimate::flush_raw_log_() {
  RawLogQueue &queue = this->raw_queue_;
  const bool enabled = this->raw_log_enabled_();
  while (const RawLogEvent *event = queue.front()) {
    const uint32_t gap_ms = event->ms - this->raw_log_last_ms_;
    this->raw_log_last_ms_ = event->ms;
    if (enabled) {
      char line[RAW_LOG_LINE_SIZE];
      format_raw_log_line(line, sizeof(line), *event, gap_ms);
      ESP_LOGV(RAW_TAG, "%s", line);
    }
    queue.pop();
  }
  if (queue.dropped > 0) {
    if (enabled)
      ESP_LOGV(RAW_TAG, "dropped %" PRIu32 " events (queue full)", queue.dropped);
    queue.dropped = 0;
  }
}

// Bytes read before the first idle gap (mid-frame at boot) are skipped.
__attribute__((noinline)) void ToshibaAbClimate::raw_log_wait_byte_(uint8_t byte) {
  if (this->data_reader.raw_queue() != nullptr)
    this->raw_queue_.record(this->data_reader.frame_format(), false, "wait", RawCrc::NA, millis(), nullptr, 0, &byte,
                            1);
}

// Same rule receive_data_frame() uses to drop our own transmissions.
__attribute__((noinline)) void ToshibaAbClimate::raw_log_frame_done_() {
  if (this->data_reader.raw_queue() != nullptr && this->is_own_tx_echo_(&this->data_reader.frame))
    this->data_reader.mark_raw_echo();
}

// Queued here and logged from loop(), outside the transmit path.
__attribute__((noinline)) void ToshibaAbClimate::raw_log_tx_(const uint8_t *bytes, size_t size) {
  if (this->data_reader.raw_queue() != nullptr)
    this->raw_queue_.record(this->data_reader.frame_format(), true, nullptr, RawCrc::NA, this->last_sent_frame_millis_,
                            nullptr, 0, bytes, size);
}
#endif

bool ToshibaAbClimate::take_rx_error_() {
#ifdef USE_ESP8266
  // The core's UART0 handler sets this on a parity or framing error. It also
  // tests the receive timeout, which the core leaves switched off.
  return this->hw_uart_rx_enabled_ && s_bus_serial.hasRxError();
#else
  return false;
#endif
}

void ToshibaAbClimate::check_rx_error_(bool during_tx) {
  if (this->take_rx_error_())
    (during_tx ? this->rx_error_events_tx_ : this->rx_error_events_)++;
}

void ToshibaAbClimate::publish_rx_error_events_() {
  if (this->rx_error_events_sensor_ != nullptr)
    this->rx_error_events_sensor_->publish_state(this->rx_error_events_);
  if (this->rx_error_events_tx_sensor_ != nullptr)
    this->rx_error_events_tx_sensor_->publish_state(this->rx_error_events_tx_);
  if (this->tx_echo_mismatches_sensor_ != nullptr)
    this->tx_echo_mismatches_sensor_->publish_state(this->tx_echo_mismatches_);
}

void ToshibaAbClimate::write_bus_frame_(const uint8_t *bytes, size_t size) {
  this->check_rx_error_(false);  // flagged before this transmission
#ifdef USE_TOSHIBA_AB_INTERRUPTIBLE_TX
  if (this->interruptible_tx_ != nullptr) {
    this->interruptible_tx_->write(bytes, size);
  } else
#endif
  {
    this->write_array(bytes, size);
  }
  this->check_rx_error_(true);
  // Software TX is synchronous and may service SDK work between stop bits.
  // Measure the next bus quiet interval from the end of the actual frame.
  this->last_sent_frame_millis_ = millis();
  if (this->data_reader.frame_format() == FrameFormat::TU2C || this->is_estia_first_gen())
    this->last_tu2c_sent_frame_millis_ = this->last_sent_frame_millis_;
  this->last_tx_frame_millis_ = this->last_sent_frame_millis_;
  this->track_tx_echo_(bytes, size);
#if TOSHIBA_AB_RAW_LOG
  this->raw_log_tx_(bytes, size);
#endif
}

void ToshibaAbClimate::loop() {
  this->check_rx_error_(false);
  this->update_estia_dn_();
  if (millis() - this->last_diagnostics_publish_ms_ >= 30000) this->publish_reader_diagnostics_();

  const uint32_t now = millis();
  const bool initial_send_block_active = this->is_initial_frame_send_block_active_(now);
  if (initial_send_block_active && !this->initial_frame_send_block_logged_) {
    ESP_LOGI(TAG, "Blocking outbound frames for the first %" PRIu32 "ms after boot", INITIAL_FRAME_SEND_BLOCK_MILLIS);
    this->initial_frame_send_block_logged_ = true;
  }

#ifdef USE_ESP8266
  const bool rx_pending = this->hw_uart_rx_enabled_ ? s_bus_serial.available() > 0 : this->available() > 0;
#else
  const bool rx_pending = this->available() > 0;
#endif
#ifdef USE_TOSHIBA_AB_WATCH
  this->watch_tick_(now);
#endif
  // Before the send block, so a due announce can go in this pass.
  this->hm_announce_step_(now);
  const bool bus_can_send = !this->read_only_ && !initial_send_block_active && !rx_pending &&
                            !this->is_master_keepalive_silence_active_(now) &&
                            this->has_bus_quiet_time_elapsed_(now) &&
                            (this->data_reader.frame_format() != FrameFormat::TU2C ||
                             this->has_tu2c_quiet_time_elapsed_(now));

#ifdef TOSHIBA_AB_QUIET_SEND
  const bool write_now = this->scan_step_(bus_can_send, rx_pending);
#else
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  this->monitor_scan_tick_(scan_millis(), bus_can_send);
#endif
  const bool write_now = bus_can_send;
#endif
  if (write_now) {
    // Do not start a sensor reply timeout while transmission is held off.
    this->drain_sensor_query_queue_();
    optional<DataFrame> frame_to_send{};
    bool sending_fault_refresh = false;

    if (this->last_unconfirmed_command_.has_value()) {
      if (this->command_ack_timeout_elapsed_(now)) {
        if (this->last_unconfirmed_command_attempts_ >= MAX_COMMAND_SEND_ATTEMPTS) {
          ESP_LOGE(TAG, "Command opcode 0x%02X not acknowledged after %u attempts",
                   command_opcode_for_ack_log(*this->last_unconfirmed_command_),
                   static_cast<unsigned>(this->last_unconfirmed_command_attempts_));
#ifdef USE_TOSHIBA_AB_FUNCTIONS
          if (this->last_unconfirmed_command_->opcode1 == OPCODE_PARAMETER &&
              this->last_unconfirmed_command_->data_length >= 2 &&
              this->last_unconfirmed_command_->data[1] == OPCODE2_SAVE)
            this->function_command_failed_(*this->last_unconfirmed_command_);
#endif
          this->last_unconfirmed_command_.reset();
          this->last_unconfirmed_command_attempts_ = 0;
          this->last_unconfirmed_command_sent_ms_ = 0;
#ifdef USE_TOSHIBA_AB_FUNCTIONS
        } else if (this->function_stale_(*this->last_unconfirmed_command_)) {
          this->last_unconfirmed_command_.reset();  // undone by another remote since
          this->last_unconfirmed_command_attempts_ = 0;
          this->last_unconfirmed_command_sent_ms_ = 0;
#endif
        } else {
          frame_to_send = this->last_unconfirmed_command_.value();
          this->last_unconfirmed_command_attempts_++;
          ESP_LOGD(TAG, "Resending command opcode 0x%02X after ACK timeout (attempt %u/%u)",
                   command_opcode_for_ack_log(*frame_to_send),
                   static_cast<unsigned>(this->last_unconfirmed_command_attempts_),
                   static_cast<unsigned>(MAX_COMMAND_SEND_ATTEMPTS));
        }
      }
    }

    // Select the one-shot only when it can actually be transmitted. It is not
    // queued under an address that discovery may later change or read-only may
    // discard. Existing unacknowledged writes retain their normal retry handling.
    if (!frame_to_send.has_value() && !this->last_unconfirmed_command_.has_value() &&
        this->is_estia_first_gen() && this->estia_first_gen_fault_refresh_pending_ &&
        this->estia_first_gen_master_online_ && this->master_address_confirmed_ &&
        this->remote_address_available_ && now - this->last_master_alive_millis_ <= LAST_ALIVE_TIMEOUT_MILLIS) {
      frame_to_send = this->make_estia_first_gen_fault_query_();
      sending_fault_refresh = true;
    }

    if (!frame_to_send.has_value() && !this->last_unconfirmed_command_.has_value() &&
        !this->raw_write_queue_.empty()) {
      last_sent_frame_millis_ = now;
      auto raw_frame = this->raw_write_queue_.front();
      this->raw_write_queue_.pop();

      std::string payload;
      payload.reserve(raw_frame.empty() ? 0 : raw_frame.size() * 3 - 1);
      char buf[3];
      for (size_t i = 0; i < raw_frame.size(); i++) {
        if (i > 0) {
          payload += ':';
        }
        std::snprintf(buf, sizeof(buf), "%02X", raw_frame[i]);
        payload += buf;
      }

      ESP_LOGD(TAG, "Write raw frame: %s", payload.c_str());
      this->remember_tx_frame_for_echo_(raw_frame.data(), raw_frame.size(), false);
      this->write_bus_frame_(raw_frame.data(), raw_frame.size());

      if (this->raw_write_queue_.empty() && this->write_queue_.empty()) {
        ESP_LOGV(TAG, "All frames written");
      }
    } else if (!frame_to_send.has_value() && !this->last_unconfirmed_command_.has_value() && !this->write_queue_.empty()) {
      frame_to_send = this->write_queue_.front();
      this->write_queue_.pop();
#ifdef USE_TOSHIBA_AB_FUNCTIONS
      if (this->function_stale_(*frame_to_send))
        frame_to_send.reset();
#endif
      if (!frame_to_send.has_value()) {
        // dropped: nothing to track
      } else if (this->should_track_command_ack_(frame_to_send.value())) {
        this->last_unconfirmed_command_ = frame_to_send.value();
        this->last_unconfirmed_command_attempts_ = 1;
        this->last_unconfirmed_command_sent_ms_ = now;
      } else {
        this->last_unconfirmed_command_.reset();
        this->last_unconfirmed_command_attempts_ = 0;
        this->last_unconfirmed_command_sent_ms_ = 0;
      }
    }

    if (frame_to_send.has_value()) {
      last_sent_frame_millis_ = now;
      if (frame_to_send->is_tu2c()) {
        last_tu2c_sent_frame_millis_ = last_sent_frame_millis_;
      }
      auto frame = frame_to_send.value();
      if (this->is_estia_first_gen() && this->estia_dn_pending_ && !this->estia_dn_sent_ &&
          frame.raw[0] == 0x0D && frame.raw[1] == this->estia_dn_source_ &&
          frame.raw[2] == this->estia_dn_dest_ && frame.raw[3] == 0xE0 &&
          frame.raw[4] == 0x41 && frame.raw[5] == 0x1A && frame.raw[6] == 0xF5 &&
          frame.raw[7] == this->estia_dn_code_ && frame.raw[8] == 0x00) {
        this->estia_dn_sent_ = true;
        this->estia_dn_sent_ms_ = now;
      }
      if (frame.is_tu2c()) {
        log_tu2c_data_frame("Write frame", &frame);
      } else {
        log_data_frame("Write frame", &frame);
      }
      // With hm_transmit_framing: hm the queue and ACK tracking keep the classic
      // frame; only what goes on the wire, and its remembered echo, is HM.
      std::vector<uint8_t> hm_wire;
      if (this->hm_transmit_framing_)
        hm_wire = hm_wire_from_classic_(frame);
      const uint8_t *wire = hm_wire.empty() ? frame.raw : hm_wire.data();
      const size_t wire_size = hm_wire.empty() ? frame.size() : hm_wire.size();
      this->remember_tx_frame_for_echo_(wire, wire_size, frame.is_tu2c());
      if (frame.is_tu2c() && frame.raw[0] == 0x0C && frame.raw[4] == 0x41 && frame.raw[5] == 0x5C) {
        this->tu2c_monitor_query_id_ = frame.raw[7];
        this->tu2c_monitor_requester_ = frame.raw[1];
      }

      auto log_tx_bytes = [this](const uint8_t *bytes, size_t size) {
        std::string payload;
        payload.reserve(size ? (size * 3 - 1) : 0);
        char buf[3];
        for (size_t i = 0; i < size; i++) {
          if (i > 0) {
            payload += ':';
          }
          std::snprintf(buf, sizeof(buf), "%02X", bytes[i]);
          payload += buf;
        }
        ESP_LOGV(TAG, "TX bytes: %s", payload.c_str());
      };

      if (frame.is_tu2c()) {
        const size_t raw_size = frame.size();
        uint8_t tu2c_frame[DATA_FRAME_MAX_SIZE + 3];
        tu2c_frame[0] = 0xF0;
        tu2c_frame[1] = 0xF0;
        if (raw_size + 3 <= sizeof(tu2c_frame)) {
          std::memcpy(&tu2c_frame[2], frame.raw, raw_size);
          tu2c_frame[2 + raw_size] = 0xA0;
          log_tx_bytes(tu2c_frame, raw_size + 3);
          this->write_bus_frame_(tu2c_frame, raw_size + 3);
        } else {
          ESP_LOGW(TAG, "TU2C frame too large to send (size=%u)", static_cast<unsigned>(raw_size));
        }
      } else {
        log_tx_bytes(wire, wire_size);
        this->write_bus_frame_(wire, wire_size);
      }

      if (sending_fault_refresh) {
        this->estia_first_gen_fault_refresh_pending_ = false;
        ESP_LOGD(TAG, "Sent one-shot Estia fault-status query");
      }
      if (this->last_unconfirmed_command_.has_value()) {
        this->last_unconfirmed_command_sent_ms_ = millis();
      }
      if (this->write_queue_.empty()) {
        ESP_LOGV(TAG, "All frames written");
      }
    }
  }

  // Estia command ACK timeout and retry
  if (bus_can_send && !estia_pending_cmd_.empty() &&
      (millis() - estia_cmd_sent_ms_) > ESTIA_CMD_ACK_TIMEOUT_MS) {
    if (estia_cmd_attempts_ >= ESTIA_MAX_CMD_ATTEMPTS) {
      ESP_LOGW(TAG, "Command not acknowledged after %u attempts (dtype %02X:%02X)",
               estia_cmd_attempts_,
               (estia_pending_ack_dtype_ >> 8) & 0xFF, estia_pending_ack_dtype_ & 0xFF);
      estia_pending_cmd_.clear();
      estia_cmd_attempts_ = 0;
    } else {
      estia_cmd_attempts_++;
      ESP_LOGD(TAG, "Command retry %u/%u (dtype %02X:%02X)",
               estia_cmd_attempts_, ESTIA_MAX_CMD_ATTEMPTS,
               (estia_pending_ack_dtype_ >> 8) & 0xFF, estia_pending_ack_dtype_ & 0xFF);
      estia_cmd_sent_ms_ = millis();
      this->enqueue_raw_frame_(estia_pending_cmd_);
    }
  }

  // Estia autonomous polling (runtime-toggleable)
  if (!this->read_only_ && this->autonomous_ && this->data_reader.frame_format() == FrameFormat::A0) {
    uint32_t now = millis();
    if (now - estia_last_e8c0_ms_ >= ESTIA_E8C0_INTERVAL_MS) {
      estia_last_e8c0_ms_ = now;
      this->send_estia_data_request(0xC0);
    }
    if (now - estia_last_e8c1_ms_ >= ESTIA_E8C1_INTERVAL_MS) {
      estia_last_e8c1_ms_ = now;
      this->send_estia_data_request(0xC1);
    }
  }

  // 0-10V demand emulation: periodic heartbeat as 0x0041
  if (!this->read_only_ && !initial_send_block_active && this->demand_enabled_ && this->estia_demand_value_.has_value() &&
      this->data_reader.frame_format() == FrameFormat::A0) {
    uint32_t now = millis();
    if (now - estia_last_demand_heartbeat_ms_ >= ESTIA_DEMAND_HEARTBEAT_MS) {
      estia_last_demand_heartbeat_ms_ = now;
      this->send_estia_demand_heartbeat();
    }
  }

  if (this->ext_temp_sensor_ && this->ext_temp_sensor_->has_state()) {
    if (millis() - last_temp_log_time_ >= 120000) {
      ESP_LOGI(TAG, "Ambient Temp: %.2f °C", this->ext_temp_sensor_->state);
      float current = std::round(this->ext_temp_sensor_->state * 2.0f) / 2.0f;  // round to 0.5°C
      if (std::isnan(last_sent_temp_) || std::abs(current - last_sent_temp_) >= 0.5f) {
        last_sent_temp_ = current; 
      }
      last_temp_log_time_ = millis();
    }
  }



  uint8_t bytes_read = 0;

  // Cap bytes drained per loop() tick. HM-variant master broadcasts can be
  // 60-80 bytes (≈370 ms of wire time at 2400 baud) — well past the
  // 30 ms-per-component budget. Unbounded draining keeps loop() inside the
  // soft-serial RX path long enough to starve lwIP/Wi-Fi and trip the WDT
  // (observed PCs all land at 0x401037xx, soft-serial ISR). 32 bytes ≈
  // 150 ms of wire time — bounded worst case; unread bytes wait in the
  // 2048-byte UART buffer for the next tick.
  constexpr uint8_t MAX_BYTES_PER_LOOP = 32;
  uint8_t loop_budget = MAX_BYTES_PER_LOOP;

  // Read from hardware UART0 RX when enabled (no busy-wait), else from the
  // ESPHome software-serial parent (existing behavior).
  while (loop_budget > 0) {
#ifdef USE_ESP8266
    const bool have = this->hw_uart_rx_enabled_ ? (s_bus_serial.available() > 0) : (this->available() > 0);
#else
    const bool have = this->available() > 0;
#endif
    if (!have)
      break;
    loop_budget--;
#ifdef USE_ESP8266
    int byte = this->hw_uart_rx_enabled_ ? s_bus_serial.read() : this->read();
#else
    int byte = this->read();
#endif
    if (byte >= 0) {
      bytes_read++;
#ifdef TOSHIBA_AB_QUIET_SEND
      this->last_rx_byte_ms_ = millis();
#endif

      if (!can_read_packet) {
#if TOSHIBA_AB_RAW_LOG
        this->raw_log_wait_byte_(static_cast<uint8_t>(byte));
#endif
        continue;  // wait until can read packet
      }

      this->watch_auto_frame_format_byte_(static_cast<uint8_t>(byte));

      if (data_reader.put(byte)) {
        // packet complete

        last_received_frame_millis_ = millis();
#if TOSHIBA_AB_RAW_LOG
        this->raw_log_frame_done_();
#endif

        auto frame = data_reader.frame;
        if (!this->pending_echoes_.empty()) this->match_tx_echo_(data_reader.frame);
        if (frame.is_tu2c()) {
          last_tu2c_received_frame_millis_ = last_received_frame_millis_;
        }

        if (!receive_data_frame(&frame)) {
        }

        data_reader.reset(false);

        // read next packet (if any in the next loop)
        // the smallest packet (ALIVE) is 32ms wide,
        // which means there are max ~31 packets per second.
        // and the loop runs 33-50 times per second.
        // so should be enough throughput to process packets.
        // this ensure that each packet is interpreted separately
        break;
      }
    } else {
      ESP_LOGW(TAG, "Unable to read data");
    }
  }

  App.feed_wdt();

  // Expire only after reading, and only once nothing is left to read, so a late
  // loop() does not count an echo that is already waiting in the buffer.
  if (!this->pending_echoes_.empty()) {
#ifdef USE_ESP8266
    const bool unread = this->hw_uart_rx_enabled_ ? s_bus_serial.available() > 0 : this->available() > 0;
#else
    const bool unread = this->available() > 0;
#endif
    if (!unread) this->expire_tx_echoes_();
  }

  if (bytes_read > 0) {
    loops_with_reads_++;
    loops_without_reads_ = 0;

    // ESP_LOGV(TAG, "Bytes of data read: %d", bytes_read);
    // if (!data_reader.complete) {
    //   log_data_frame("Pending", data_reader.frame);
    // }

    last_read_millis_ = millis();
  } else {
    loops_without_reads_++;
    loops_with_reads_ = 0;

    if (last_read_millis_ > 0) {
      auto millis_since_last_read = millis() - last_read_millis_;
      if (millis_since_last_read >= this->packet_min_wait_millis_) {
        // can start reading packet

        const bool incomplete_frame = !data_reader.complete && data_reader.data_index_ > 0;
        if (incomplete_frame) {
          ESP_LOGV(TAG, "Discarding incomplete frame (%u buffered bytes) after %" PRIu32 "ms idle",
                   static_cast<unsigned>(data_reader.data_index_), millis_since_last_read);
          log_raw_data("Discarded incomplete frame", data_reader.frame.raw, data_reader.data_index_);
        }
#if TOSHIBA_AB_RAW_LOG
        data_reader.report_pending_discard("idle");
#endif
        can_read_packet = true;
        // last_read_millis_ is kept on purpose: has_bus_quiet_time_elapsed_() counts
        // the quiet time from the last byte, including bytes that were discarded.
        data_reader.reset(incomplete_frame);
      }
    }
  }

#if TOSHIBA_AB_RAW_LOG
  this->flush_raw_log_();
#endif

  if ((last_master_alive_millis_ > 0 || (this->is_estia_first_gen() && this->estia_first_gen_master_online_)) &&
      (millis() - last_master_alive_millis_) > LAST_ALIVE_TIMEOUT_MILLIS) {
    if (this->is_estia_first_gen() && this->estia_first_gen_master_online_) {
      this->estia_first_gen_master_online_ = false;
      this->estia_first_gen_fault_refresh_pending_ = true;
    }
    this->invalidate_estia_first_gen_fault_();
    if (estia_was_connected_) {
      ESP_LOGW(TAG, "Heat pump disconnected");
      estia_was_connected_ = false;
    }
    if (this->connected_binary_sensor_) {
      this->connected_binary_sensor_->publish_state(false);
    }
  }
}

size_t ToshibaAbClimate::send_new_state(const struct TccState *new_state) {
  auto commands = create_commands(new_state);
  if (commands.empty()) {
    ESP_LOGD(TAG, "New state has not changed. Nothing to send");
  } else {
    ESP_LOGD(TAG, "Send %d commands", commands.size());
    for (auto cmd : commands) {
      send_command(cmd);
    }
  }

  return commands.size();
}

std::vector<DataFrame> ToshibaAbClimate::create_commands(const struct TccState *new_state) {
  auto commands = std::vector<DataFrame>();
  const bool use_tu2c = this->data_reader.frame_format() == FrameFormat::TU2C;

  if (new_state->power != tcc_state.power) {
    if (new_state->power) {
      // turn on
      ESP_LOGD(TAG, "Turning on");
      auto command = DataFrame{};
      if (use_tu2c) {
        write_power_on_tu2c(&command, this->remote_address_, this->tu2c_master_address_);
      } else {
        write_set_parameter_power(&command, this->remote_address_, this->master_address_, this->command_mode_read_, new_state);
      }
      commands.push_back(command);
    } else {
      // turn off
      ESP_LOGD(TAG, "Turning off");
      auto command = DataFrame{};
      if (use_tu2c) {
        write_power_off_tu2c(&command, this->remote_address_, this->tu2c_master_address_);
      } else {
        write_set_parameter_power(&command, this->remote_address_, this->master_address_, this->command_mode_read_, new_state);
      }
      commands.push_back(command);
      // don't process other changes when turning off
      return commands;
    }
  }

  if (new_state->mode != tcc_state.mode) {
    ESP_LOGD(TAG, "Changing mode");
    auto command = DataFrame{};
    if (use_tu2c) {
      write_set_mode_tu2c(&command, this->remote_address_, this->tu2c_master_address_, new_state);
    } else {
      write_set_parameter_mode(&command, this->remote_address_, this->master_address_, this->command_mode_read_, new_state);
    }
    commands.push_back(command);
  }

  if (new_state->fan != tcc_state.fan || (use_tu2c && new_state->fan_half != tcc_state.fan_half)) {
    ESP_LOGD(TAG, "Changing fan");
    auto command = DataFrame{};
    if (use_tu2c) {
      write_set_parameter_flags_tu2c(&command, this->remote_address_, this->tu2c_master_address_, new_state,
                                        COMMAND_SET_FAN);
    } else {
      write_set_parameter_flags(&command, this->remote_address_, this->master_address_, this->command_mode_read_, new_state, COMMAND_SET_FAN, this->is_hm_variant());
    }
    commands.push_back(command);
  }

  if (new_state->target_temp != tcc_state.target_temp) {
    ESP_LOGD(TAG, "Changing target temperature");
    auto command = DataFrame{};
    if (use_tu2c) {
      write_set_parameter_flags_tu2c(&command, this->remote_address_, this->tu2c_master_address_, new_state,
                                        COMMAND_SET_TEMP);
    } else {
      write_set_parameter_flags(&command, this->remote_address_, this->master_address_, this->command_mode_read_, new_state, COMMAND_SET_TEMP, this->is_hm_variant());
    }
    commands.push_back(command);
  }

  if (new_state->vent != tcc_state.vent) {
    ESP_LOGD(TAG, "Changing vent");
    auto command = DataFrame{};
    write_set_parameter_vent(&command, this->remote_address_, this->master_address_, this->command_mode_read_, new_state);
    commands.push_back(command);
  }

  return commands;
}

void ToshibaAbClimate::control(const climate::ClimateCall &call) {
  // First-generation Estia: the climate entity represents domestic hot water.
  // HEAT/OFF therefore maps to hot-water on/off, not space-heating auto mode.
  if (this->data_reader.frame_format() == FrameFormat::ESTIA) {
    if (call.get_mode().has_value()) {
      auto new_mode = call.get_mode().value();
      if (new_mode == climate::CLIMATE_MODE_HEAT) {
        this->send_estia_first_gen_dhw_on();
      } else if (new_mode == climate::CLIMATE_MODE_OFF) {
        this->send_estia_first_gen_dhw_off();
      }
    }
    if (call.get_target_temperature().has_value()) {
      this->send_estia_first_gen_dhw_setpoint(call.get_target_temperature().value());
    }
    return;
  }

  if (this->data_reader.frame_format() == FrameFormat::A0) {
    if (call.get_mode().has_value()) {
      ESP_LOGD(TAG, "Control: mode=%s", LOG_STR_ARG(climate::climate_mode_to_string(*call.get_mode())));
    }
    if (call.get_target_temperature().has_value()) {
      ESP_LOGD(TAG, "Control: DHW setpoint=%.1f°C", *call.get_target_temperature());
    }
    if (call.get_mode().has_value()) {
      auto new_mode = call.get_mode().value();
      if (new_mode == climate::CLIMATE_MODE_HEAT) {
        this->send_estia_dhw(true);
      } else if (new_mode == climate::CLIMATE_MODE_OFF) {
        this->send_estia_dhw(false);
      }
    }
    if (call.get_target_temperature().has_value()) {
      float temp = call.get_target_temperature().value();
      this->send_estia_dhw_setpoint(temp);
    }
    if (call.get_preset().has_value()) {
      switch (call.get_preset().value()) {
        case climate::CLIMATE_PRESET_NONE:
          this->send_estia_dhw_boost(false);
          break;
        case climate::CLIMATE_PRESET_BOOST:
          this->send_estia_dhw_boost(true);
          break;
        default:
          ESP_LOGW(TAG, "Unsupported Estia DHW climate preset requested");
          break;
      }
    }
    return;
  }

  if (this->setting_guard_applies_() && call.get_mode().has_value()) {
    // A power or mode request from HA overrides a pending restore, even
    // when the guard drops it; turning off counts as a commanded off.
    this->cancel_power_restore_("power/mode change from Home Assistant");
    if (*call.get_mode() == climate::CLIMATE_MODE_OFF) {
      this->commanded_off_seen_ = true;
      this->commanded_off_ms_ = millis();
    }
  }
  if (this->setting_guard_active_() && this->setting_guard_applies_()) {
    ESP_LOGW(TAG, "Setting mode active, command not sent");
    this->publish_state();  // Show the unit's actual state, not the dropped change.
    return;
  }

  TccState new_state = TccState{tcc_state};

  if (call.get_mode().has_value()) {
    ESP_LOGD(TAG, "Control mode");
    auto mode = call.get_mode().value();
    new_state.power = to_tcc_power(mode);
    new_state.mode = to_tcc_mode(mode);
  }

  if (call.get_fan_mode().has_value()) {
    ESP_LOGD(TAG, "Control fan");
    new_state.fan = to_tcc_fan(call.get_fan_mode().value());
    new_state.fan_half = false;
  } else if (this->uses_five_fan_levels_() && call.has_custom_fan_mode()) {
    const auto custom = call.get_custom_fan_mode();
    if (custom == TU2C_FAN_LOW_MEDIUM || custom == TU2C_FAN_MEDIUM_HIGH) {
      new_state.fan = custom == TU2C_FAN_LOW_MEDIUM ? FAN_PEED_LOW : FAN_PEED_MED;
      new_state.fan_half = true;
    }
  }

  if (call.get_target_temperature().has_value()) {
    ESP_LOGD(TAG, "Control target temperature");
    new_state.target_temp = call.get_target_temperature().value();
  }

#ifdef USE_TOSHIBA_AB_SETPOINT_LIMITS
  // Resulting mode and setpoint, whichever of them the call carried.
  bool limited_setpoint = false;
  {
    float limited = new_state.target_temp;
    const char *which = nullptr;
    if (this->clamp_setpoint_(new_state.power, new_state.mode, &limited, &which)) {
      ESP_LOGI(TAG, "Setpoint %.1f °C %s %s %.1f °C for mode %s; sending %.1f °C", new_state.target_temp,
               limited > new_state.target_temp ? "below" : "above", which, limited, limit_mode_name(new_state.mode),
               limited);
      new_state.target_temp = limited;
      limited_setpoint = true;
    }
  }
#endif
  send_new_state(&new_state);
#ifdef USE_TOSHIBA_AB_SETPOINT_LIMITS
  if (limited_setpoint) {
    // Snap HA's slider back to what was sent.
    this->target_temperature = new_state.target_temp;
    this->publish_state();
  }
#endif

  if (this->data_reader.frame_format() == FrameFormat::TU2C && call.get_preset().has_value()) {
    uint8_t tu2c_preset;
    switch (call.get_preset().value()) {
      case climate::CLIMATE_PRESET_NONE:
        tu2c_preset = TU2C_PRESET_NORMAL;
        break;
      case climate::CLIMATE_PRESET_BOOST:
        tu2c_preset = TU2C_PRESET_HI_POWER;
        break;
      case climate::CLIMATE_PRESET_ECO:
        tu2c_preset = TU2C_PRESET_ECO;
        break;
      case climate::CLIMATE_PRESET_SLEEP:
        tu2c_preset = TU2C_PRESET_QUIET;
        break;
      default:
        ESP_LOGW(TAG, "Unsupported TU2C climate preset requested");
        return;
    }

    auto command = DataFrame{};
    write_set_preset_tu2c(&command, this->remote_address_, this->tu2c_master_address_, tu2c_preset);
    this->send_command(command);
  }
}

void ToshibaAbClimate::control_estia_zone1(const climate::ClimateCall &call) {
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode: not controlling Estia Zone 1 thermostat");
    return;
  }
  if (this->data_reader.frame_format() == FrameFormat::ESTIA) {
    const climate::ClimateMode requested_mode = call.get_mode().value_or(
        this->estia_first_gen_pending_zone1_mode_.value_or(
            this->zone1_climate_ != nullptr ? this->zone1_climate_->mode : climate::CLIMATE_MODE_HEAT));
    if (call.get_mode().has_value()) {
      this->estia_first_gen_pending_zone1_mode_.reset();
      if (requested_mode == climate::CLIMATE_MODE_OFF) {
        this->send_estia_first_gen_zone1(false);
      } else if (requested_mode == climate::CLIMATE_MODE_AUTO || requested_mode == climate::CLIMATE_MODE_HEAT ||
                 requested_mode == climate::CLIMATE_MODE_COOL) {
        if (this->estia_first_gen_zone1_active_) {
          this->send_estia_first_gen_zone1_mode(requested_mode);
        } else {
          // Issue #90: mode commands can be missed during Zone 1 startup.
          this->estia_first_gen_pending_zone1_mode_ = requested_mode;
          this->send_estia_first_gen_zone1(true);
        }
      }
    }
    if (call.get_target_temperature().has_value()) {
      // Off hides the controller's selected mode, including weather compensation.
      const auto setpoint_mode = requested_mode != climate::CLIMATE_MODE_OFF
                                     ? requested_mode
                                     : (this->estia_first_gen_auto_mode_active_
                                            ? climate::CLIMATE_MODE_AUTO
                                            : (this->estia_first_gen_zone1_cooling_ ? climate::CLIMATE_MODE_COOL
                                                                                   : climate::CLIMATE_MODE_HEAT));
      if (setpoint_mode == climate::CLIMATE_MODE_AUTO) {
        ESP_LOGD(TAG, "Ignoring Zone 1 target temperature in Automatik mode; the heat pump calculates it");
      } else {
        this->send_estia_first_gen_zone1_setpoint(*call.get_target_temperature(), setpoint_mode);
      }
    }
    return;
  }
  if (call.get_mode().has_value()) {
    const climate::ClimateMode requested_mode = *call.get_mode();
    // Supersede any older deferred transition so a late ACK cannot turn the
    // system back on after a newer Off request.
    this->estia_mode_after_automatik_.reset();
    this->estia_zone1_on_pending_ = false;
    this->cancel_timeout("estia_poweron");
    if (requested_mode == climate::CLIMATE_MODE_OFF) {
      this->send_estia_zone1_operation(false);
    } else if (requested_mode == climate::CLIMATE_MODE_AUTO) {
      // Toshiba's Automatik is a heating-curve mode, not generic heat/cool.
      // Enable it first, then select heating and power on after its ACK.
      this->estia_mode_after_automatik_ = climate::CLIMATE_MODE_HEAT;
      this->send_estia_automatik_mode(true);
    } else if (requested_mode == climate::CLIMATE_MODE_HEAT || requested_mode == climate::CLIMATE_MODE_COOL) {
      // Fixed-temperature modes require Automatik to be disabled first.
      this->estia_mode_after_automatik_ = requested_mode;
      this->send_estia_automatik_mode(false);
    }
  }

  if (call.get_target_temperature().has_value()) {
    const climate::ClimateMode setpoint_mode = call.get_mode().value_or(
        this->zone1_climate_ != nullptr ? this->zone1_climate_->mode : climate::CLIMATE_MODE_HEAT);
    if (setpoint_mode == climate::CLIMATE_MODE_AUTO) {
      ESP_LOGD(TAG, "Ignoring Zone 1 target temperature in Automatik mode; the heat pump calculates it");
    } else {
      this->send_estia_setpoint(*call.get_target_temperature(), setpoint_mode);
    }
  }
}

// A0 offsets exclude the A0:00 prefix and the trailing two CRC bytes.
void ToshibaAbClimate::publish_estia_telemetry_(const DataFrame *frame) {
  if (frame->estia_size() < 11) return;
  const size_t payload_end = frame->estia_size() - 2;
  const auto has = [payload_end](size_t index) { return index < payload_end; };
  const auto publish = [](sensor::Sensor *sensor, float value) {
    if (sensor != nullptr) sensor->publish_state(value);
  };
  const auto temperature = [&](size_t index, sensor::Sensor *sensor, float offset, bool discharge = false) {
    if (!has(index)) return NAN;
    const uint8_t raw = frame->raw[index];
    if (raw == 0x00 || raw == 0xFF) return NAN;
    const float value = discharge && raw >= 161 ? raw - 104.0f : raw / 2.0f - offset;
    publish(sensor, value);
    return value;
  };
  const auto word_at = [&](size_t index, sensor::Sensor *sensor, float scale) {
    if (has(index + 1))
      publish(sensor, ((uint16_t(frame->raw[index]) << 8) | frame->raw[index + 1]) * scale);
  };
  const auto byte = [&](size_t index, sensor::Sensor *sensor) {
    if (has(index)) publish(sensor, frame->raw[index]);
  };
  if (!has(8)) return;
  const uint16_t dtype = (uint16_t(frame->raw[7]) << 8) | frame->raw[8];
  if (dtype == 0x03C6 && (frame->raw[0] == 0x58 || frame->raw[0] == 0x1C)) {
    const bool status = frame->raw[0] == 0x58;
    // The shorter 1C event places the applied flag at [15], not [19].
    const size_t setback_index = status ? 19 : 15;
    if (has(setback_index)) {
      this->estia_night_setback_applied_ = (frame->raw[setback_index] & 0x10) != 0;
      for (auto *zone : {this->zone1_climate_, this->zone2_climate_}) {
        if (zone == nullptr) continue;
        zone->report_night_setback(this->estia_night_setback_applied_);
      }
    }
    if (status) {
      temperature(25, this->water_inlet_temp_sensor_, 15.5f);
      const float dhw = temperature(24, nullptr, 15.5f);
      if (!std::isnan(dhw)) this->publish_dhw_current_temperature_(dhw);
      const float zone2 = temperature(26, this->zone2_water_temp_sensor_, 15.5f);
      if (!std::isnan(zone2)) this->publish_estia_zone_temperature_(2, zone2);
    }
    return;
  }
  if (frame->raw[0] != 0x18 || dtype != 0x00E8 || !has(9)) return;
  if (frame->raw[9] == 0xC0) {
    temperature(12, this->compressor_discharge_temp_sensor_, 24.0f, true);
    temperature(14, this->suction_temperature_sensor_, 24.0f);
    temperature(15, this->outdoor_coil_temperature_sensor_, 24.0f);
    temperature(16, this->outdoor_pipe_temperature_sensor_, 24.0f);
    temperature(17, this->outdoor_temp_sensor_, 24.0f);
    temperature(18, this->condenser_temp_sensor_, 23.5f);
    if (has(19) && frame->raw[19] != 0x00 && frame->raw[19] != 0xFF)
      publish(this->low_pressure_sensor_, (2.0f * frame->raw[19] - 59.0f) / 100.0f);
    temperature(20, this->water_inlet_temp_sensor_, 23.5f);
    const float zone1 = temperature(21, this->water_outlet_temp_sensor_, 23.5f);
    if (!std::isnan(zone1)) this->publish_estia_zone_temperature_(1, zone1);
    temperature(22, this->water_heater_outlet_temp_sensor_, 23.5f);
    const float zone2 = temperature(23, this->zone2_water_temp_sensor_, 23.5f);
    if (!std::isnan(zone2)) this->publish_estia_zone_temperature_(2, zone2);
    const float dhw = temperature(24, nullptr, 23.5f);
    if (!std::isnan(dhw)) this->publish_dhw_current_temperature_(dhw);
    word_at(26, this->water_flow_sensor_, 0.1f);
  } else if (frame->raw[9] == 0xC1) {
    word_at(14, this->dhw_compressor_hours_sensor_, 1.0f);
    word_at(18, this->compressor_hours_sensor_, 1.0f);  // heating only
    word_at(20, this->waterpump_hours_sensor_, 1.0f);
    word_at(26, this->backup_heater_hours_sensor_, 1.0f);
    byte(29, this->mixing_valve_position_sensor_);
    byte(31, this->compressor_frequency_sensor_);
    word_at(32, this->fan_speed_sensor_, 1.0f);
    byte(37, this->waterpump_duty_sensor_);
  }
}

void ToshibaAbClimate::publish_estia_zone_temperature_(uint8_t zone, float temperature) {
  auto *entity = zone == 2 ? this->zone2_climate_ : this->zone1_climate_;
  if (entity != nullptr && entity->current_temperature != temperature) {
    entity->current_temperature = temperature;
    entity->publish_state();
  }
}

void ToshibaAbClimate::control_estia_zone2(const climate::ClimateCall &call) {
  if (this->read_only_ || !this->is_estia_r32()) return;
  // Heating/cooling operation and Automatik are shared by both circuits.
  if (call.get_mode().has_value()) {
    auto mode_call = this->make_call();
    mode_call.set_mode(*call.get_mode());
    this->control_estia_zone1(mode_call);
  }
  if (call.get_target_temperature().has_value()) {
    const auto mode = call.get_mode().value_or(
        this->zone2_climate_ != nullptr ? this->zone2_climate_->mode : climate::CLIMATE_MODE_HEAT);
    if (mode != climate::CLIMATE_MODE_AUTO)
      this->send_estia_setpoint(*call.get_target_temperature(), mode, 2);
  }
}

void ToshibaAbClimate::publish_estia_zone_state_(ToshibaAbEstiaZoneClimate *zone, bool zone1_on,
                                                bool is_cooling, bool automatik, float setpoint) {
  if (zone == nullptr)
    return;
  climate::ClimateMode mode = climate::CLIMATE_MODE_OFF;
  if (zone1_on) {
    mode = automatik ? climate::CLIMATE_MODE_AUTO
                     : (is_cooling ? climate::CLIMATE_MODE_COOL : climate::CLIMATE_MODE_HEAT);
  }
  const float published_setpoint = mode == climate::CLIMATE_MODE_AUTO ? NAN : setpoint;
  const bool setpoint_changed = (std::isnan(published_setpoint) && !std::isnan(zone->target_temperature)) ||
                                (!std::isnan(published_setpoint) &&
                                 zone->target_temperature != published_setpoint);
  if (zone->mode != mode || setpoint_changed) {
    zone->mode = mode;
    zone->target_temperature = published_setpoint;
    zone->publish_state();
  }
}

void ToshibaAbClimate::publish_estia_zone1_state_(bool zone1_on, bool is_cooling, bool is_heating, bool automatik,
                                                  float setpoint) {
  if (zone1_on && !is_cooling && !is_heating)
    ESP_LOGV(TAG, "Zone 1 is powered without an explicit heat/cool status; retaining heat mode");
  if (zone1_on)
    this->estia_last_active_mode_ = is_cooling ? climate::CLIMATE_MODE_COOL : climate::CLIMATE_MODE_HEAT;
  this->publish_estia_zone_state_(this->zone1_climate_, zone1_on, is_cooling, automatik, setpoint);
}

void ToshibaAbClimate::set_read_only(bool en) {
  this->read_only_ = en;
  if (!en) return;

  this->write_queue_ = {};
  this->raw_write_queue_ = {};
  this->pending_head_ = 0;
  this->pending_count_ = 0;
  this->last_unconfirmed_command_.reset();
  this->last_unconfirmed_command_attempts_ = 0;
  this->last_unconfirmed_command_sent_ms_ = 0;
  this->estia_pending_cmd_.clear();
  this->estia_pending_ack_dtype_ = 0;
  this->estia_cmd_attempts_ = 0;
  this->estia_cmd_sent_ms_ = 0;
}

bool ToshibaAbClimate::enqueue_command_(const DataFrame &command) {
  if (this->read_only_) return false;

  std::queue<DataFrame> queued = this->write_queue_;
  const size_t command_size = command.size();
  while (!queued.empty()) {
    const DataFrame &queued_command = queued.front();
    if (queued_command.size() == command_size && std::memcmp(queued_command.raw, command.raw, command_size) == 0) {
      ESP_LOGV(TAG, "Dropping duplicate queued command");
      return false;
    }
    queued.pop();
  }

  this->write_queue_.push(command);
  return true;
}

bool ToshibaAbClimate::is_a0_controller_frame_(const std::vector<uint8_t> &raw) const {
  if (raw.size() < 13 || raw[0] != 0xA0 || raw[1] != 0x00) return false;
  const uint16_t source = (uint16_t(raw[5]) << 8) | raw[6];
  const uint16_t dtype = (uint16_t(raw[9]) << 8) | raw[10];
  // These frames belong to the independent 0–10 V interface, even when
  // the controller happens to use 0x0041 as well.
  if (source == 0x0041 && (dtype == 0x009F || dtype == 0x005F)) return false;
  return source == this->estia_source_address_;
}

void ToshibaAbClimate::send_estia_a0_ping_() {
  if (!this->ping_enabled_ || this->read_only_ || !this->remote_address_available_ ||
      this->is_initial_frame_send_block_active_(millis())) return;
  const uint16_t src = this->estia_source_address_, dst = this->estia_master_address_;
  // Remote PING request: dtype 000C, status selector 81 and the shared
  // remote keep-alive payload, wrapped in A0's 16-bit addressing and CRC.
  std::vector<uint8_t> raw{0xA0, 0x00, 0x15, 0x0C, 0x00,
    uint8_t(src >> 8), uint8_t(src), uint8_t(dst >> 8), uint8_t(dst),
    0x00, 0x0C, 0x81, 0x00, 0x00, 0x48, 0x00, 0x00, 0x00};
  const uint16_t crc = estia_crc16(raw.data(), raw.size() - 2);
  raw[raw.size() - 2] = crc >> 8;
  raw.back() = crc;
  this->enqueue_raw_frame_(raw);
}

bool ToshibaAbClimate::enqueue_raw_frame_(const std::vector<uint8_t> &raw_frame) {
  if (!this->remote_address_available_ && this->is_a0_controller_frame_(raw_frame)) return false;
  if (this->read_only_) return false;
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  if (this->scan_.active) return false;  // raw frames could ask for anything, and be taken for the scan's answer
#endif

  std::queue<std::vector<uint8_t>> queued = this->raw_write_queue_;
  while (!queued.empty()) {
    if (queued.front() == raw_frame) {
      ESP_LOGV(TAG, "Dropping duplicate queued raw frame");
      return false;
    }
    queued.pop();
  }

  this->raw_write_queue_.push(raw_frame);
  return true;
}

void ToshibaAbClimate::send_command(const struct DataFrame command) {
  // Read-only mode: do not send any commands
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode enabled: dropping command");
    return;
  }
  const FrameFormat format = this->data_reader.frame_format();
  if ((format == FrameFormat::NORMAL || format == FrameFormat::HM || format == FrameFormat::TU2C ||
       format == FrameFormat::ESTIA) &&
      (this->is_initial_frame_send_block_active_(millis()) || !this->remote_address_available_)) {
    return;
  }
  if (this->autonomous_ && format == FrameFormat::TU2C && !this->announce_ack_received_ &&
      !this->is_tu2c_registration_query_(command)) {
    ESP_LOGW(TAG, "Dropping TU2C command while awaiting registration ACK (autonomous mode)");
    return;
  }

  if ((format == FrameFormat::NORMAL || format == FrameFormat::HM) && this->awaiting_registration_()) {
    const bool is_announce = command.source == this->remote_address_ && command.dest == TOSHIBA_BROADCAST &&
                             command.opcode1 == OPCODE_ERROR_HISTORY && command.data_length == 2 &&
                             command.data[1] == 0x0D;
    if (!is_announce) {
      ESP_LOGW(TAG, "Dropping Normal/HM command while awaiting announce ACK or boot grace period");
      return;
    }
  }

  if (!this->enqueue_command_(command)) {
    return;
  }

  if (command.is_tu2c()) {
    log_tu2c_data_frame("Enqueue command", &command);
  } else {
    log_data_frame("Enqueue command", &command);
  }
}

bool ToshibaAbClimate::send_raw_frame_from_text(const std::string &frame_text) {
  std::vector<uint8_t> raw_frame;
  raw_frame.reserve(frame_text.size() / 2 + 1);

  auto is_hex = [](char c) { return std::isxdigit(static_cast<unsigned char>(c)) != 0; };

  size_t i = 0;
  while (i < frame_text.size()) {
    while (i < frame_text.size() && std::isspace(static_cast<unsigned char>(frame_text[i])) != 0) {
      i++;
    }

    if (i >= frame_text.size()) {
      break;
    }

    if (i + 1 >= frame_text.size() || !is_hex(frame_text[i]) || !is_hex(frame_text[i + 1])) {
      ESP_LOGW(TAG, "Invalid raw frame format at position %u: %s", static_cast<unsigned>(i), frame_text.c_str());
      return false;
    }

    const std::string byte_str = frame_text.substr(i, 2);
    raw_frame.push_back(static_cast<uint8_t>(std::strtoul(byte_str.c_str(), nullptr, 16)));
    i += 2;

    while (i < frame_text.size() && std::isspace(static_cast<unsigned char>(frame_text[i])) != 0) {
      i++;
    }

    if (i < frame_text.size()) {
      if (frame_text[i] != ':') {
        ESP_LOGW(TAG, "Invalid raw frame separator at position %u: %s", static_cast<unsigned>(i), frame_text.c_str());
        return false;
      }
      i++;
    }
  }

  if (raw_frame.empty()) {
    ESP_LOGW(TAG, "Raw frame is empty, nothing queued");
    return false;
  }

  std::string payload;
  payload.reserve(raw_frame.size() * 3 - 1);
  char buf[3];
  for (size_t idx = 0; idx < raw_frame.size(); idx++) {
    if (idx > 0) {
      payload += ':';
    }
    std::snprintf(buf, sizeof(buf), "%02X", raw_frame[idx]);
    payload += buf;
  }

  const bool queued = this->enqueue_raw_frame_(raw_frame);
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  this->raw_frame_from_yaml_(queued, payload.c_str());
#endif
  if (!queued) return false;
  ESP_LOGI(TAG, "Queue raw frame from HA: %s", payload.c_str());
  return true;
}

// ── Estia A0-protocol: build and enqueue raw frame ──

static uint16_t estia_crc16(const uint8_t *data, size_t len) { return crc16_mcrf4xx(data, len); }

void ToshibaAbClimate::send_estia_tracked_(const uint8_t *frame, size_t len, uint16_t ack_dtype) {
  std::vector<uint8_t> raw(frame, frame + len);
  if (!this->enqueue_raw_frame_(raw)) return;
  // Track for ACK/retry (only for commands, not heartbeats/requests)
  if (ack_dtype != 0) {
    estia_pending_cmd_ = std::move(raw);
    estia_pending_ack_dtype_ = ack_dtype;
    estia_cmd_attempts_ = 1;
    estia_cmd_sent_ms_ = millis();
  }
}

void ToshibaAbClimate::send_estia_setpoint(float target_temp, climate::ClimateMode mode, uint8_t zone) {
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode: not sending Estia setpoint");
    return;
  }

  // Visual limits are frontend preferences; validate against the full water target range.
  if (!std::isfinite(target_temp) || target_temp < 7.0f || target_temp > 65.0f) {
    ESP_LOGW(TAG, "Ignoring Estia water target outside 7–65 °C");
    return;
  }

  // Encode temperature: val = (°C + 16) * 2
  uint8_t encoded = static_cast<uint8_t>((target_temp + 16.0f) * 2.0f);
  uint16_t src = this->estia_source_address_;
  uint16_t dst = this->estia_master_address_;

  // Sub-command: 0x02 = heating setpoint, 0x01 = cooling setpoint
  uint8_t subcmd = zone == 2 ? 0x04 : ((mode == climate::CLIMATE_MODE_COOL) ? 0x01 : 0x02);

  // Command frame: A0:00:11:0C:00:SRC_H:SRC_L:08:00:03:C1:SUBCMD:TEMP:00:00:00
  uint8_t frame[] = {
    0xA0, 0x00,                         // prefix
    0x11,                               // type: command
    0x0C,                               // length: 12
    0x00,                               // fixed
    (uint8_t)(src >> 8), (uint8_t)(src & 0xFF),  // source
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),  // dest: master
    0x03, 0xC1,                         // command type: setpoint
    subcmd,                             // 0x02=heat, 0x01=cool
    encoded,                            // target temperature
    0x00, 0x00, 0x00,                   // padding
    0x00, 0x00                          // CRC placeholder
  };

  size_t crc_len = sizeof(frame) - 2;
  uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len]     = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;

  ESP_LOGD(TAG, "TX: setpoint=%.1f°C (0x%02X) subcmd=0x%02X", target_temp, encoded, subcmd);
  log_raw_data("Estia TX", frame, sizeof(frame));

  this->send_estia_tracked_(frame, sizeof(frame), 0x03C1);  // ACK: 00:A1:03:C1
}

void ToshibaAbClimate::send_estia_dhw_setpoint(float target_temp) {
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode: not sending Estia DHW setpoint");
    return;
  }

  // Captured from the R32 wired remote: marker 0x08 selects DHW, and the encoded
  // target occupies the fourth value position; the other positions are zero.
  uint8_t encoded = static_cast<uint8_t>(std::round((target_temp + 16.0f) * 2.0f));
  uint16_t src = this->estia_source_address_;
  uint16_t dst = this->estia_master_address_;
  uint8_t frame[] = {
    0xA0, 0x00, 0x11, 0x0C, 0x00,
    (uint8_t)(src >> 8), (uint8_t)(src & 0xFF),
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),
    0x03, 0xC1, 0x08, 0x00, 0x00, encoded, 0x00,
    0x00, 0x00
  };
  size_t crc_len = sizeof(frame) - 2;
  uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len] = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;
  ESP_LOGD(TAG, "TX: DHW setpoint=%.1f°C (0x%02X)", target_temp, encoded);
  log_raw_data("Estia TX", frame, sizeof(frame));
  this->send_estia_tracked_(frame, sizeof(frame), 0x03C1);  // ACK: 00:A1:03:C1
}

void ToshibaAbClimate::send_estia_zone1_operation(bool on) {
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode: not sending Estia Zone 1 operation command");
    return;
  }

  uint16_t src = this->estia_source_address_;
  uint16_t dst = this->estia_master_address_;
  uint8_t operation_cmd = on ? 0x23 : 0x22;

  // Heating/cooling operation command, captured from the wired remote. This
  // toggles status bit 0 only. DHW is controlled independently by commands
  // 2C/28 and status bit 1, and is therefore left unchanged here.
  uint8_t frame[] = {
    0xA0, 0x00,                         // prefix
    0x11,                               // type: command
    0x08,                               // length: 8
    0x00,                               // fixed
    (uint8_t)(src >> 8), (uint8_t)(src & 0xFF),  // source
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),  // dest: master
    0x00, 0x41,                         // dtype: operation switches
    operation_cmd,                      // 0x23=Zone 1 ON, 0x22=Zone 1 OFF
    0x00, 0x00                          // CRC placeholder
  };

  size_t crc_len = sizeof(frame) - 2;
  uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len]     = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;

  ESP_LOGD(TAG, "TX: Zone 1 operation %s (cmd=0x%02X; DHW unchanged)", on ? "ON" : "OFF", operation_cmd);
  log_raw_data("Estia TX", frame, sizeof(frame));

  this->send_estia_tracked_(frame, sizeof(frame), 0x0041);  // ACK: 00:A1:00:41
}

void ToshibaAbClimate::send_estia_dhw(bool on) {
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode: not sending Estia DHW command");
    return;
  }

  // Captured from the R32 wired remote. DHW shares dtype 00:41 with system
  // power but uses its own command bytes: 0x2C=on and 0x28=off.
  uint16_t src = this->estia_source_address_;
  uint16_t dst = this->estia_master_address_;
  uint8_t command = on ? 0x2C : 0x28;
  uint8_t frame[] = {
    0xA0, 0x00, 0x11, 0x08, 0x00,
    (uint8_t)(src >> 8), (uint8_t)(src & 0xFF),
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),
    0x00, 0x41, command, 0x00, 0x00
  };
  size_t crc_len = sizeof(frame) - 2;
  uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len] = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;
  ESP_LOGD(TAG, "TX: DHW %s (cmd=0x%02X)", on ? "ON" : "OFF", command);
  log_raw_data("Estia TX", frame, sizeof(frame));
  this->send_estia_tracked_(frame, sizeof(frame), 0x0041);  // ACK: 00:A1:00:41
}

void ToshibaAbClimate::send_estia_dhw_boost(bool on) {
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode: not sending Estia DHW boost command");
    return;
  }

  // Captured from the R32 wired remote in issue #197. The first payload byte
  // selects DHW boost and the second enables (0x10) or disables (0x00) it.
  uint16_t src = this->estia_source_address_;
  uint16_t dst = this->estia_master_address_;
  uint8_t frame[] = {
    0xA0, 0x00, 0x11, 0x0B, 0x00,
    (uint8_t)(src >> 8), (uint8_t)(src & 0xFF),
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),
    0x03, 0xC4, 0x10, on ? (uint8_t) 0x10 : (uint8_t) 0x00, 0x00, 0x00,
    0x00, 0x00
  };
  size_t crc_len = sizeof(frame) - 2;
  uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len] = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;
  ESP_LOGD(TAG, "TX: DHW boost %s", on ? "ON" : "OFF");
  log_raw_data("Estia TX", frame, sizeof(frame));
  this->send_estia_tracked_(frame, sizeof(frame), 0x03C4);  // ACK: 00:A1:03:C4
}

// R32 commands captured in issue #197 use independent 03:C4 selectors.
// Report state only when the master confirms it in a 03:C6 status frame.
void ToshibaAbClimate::send_estia_feature_(uint8_t selector, uint8_t enabled_value, bool on, const char *name) {
  if (this->read_only_ || this->data_reader.frame_format() != FrameFormat::A0) {
    ESP_LOGW(TAG, "Not sending Estia %s command: requires writable A0 protocol", name);
    return;
  }
  const uint16_t src = this->estia_source_address_;
  const uint16_t dst = this->estia_master_address_;
  uint8_t frame[] = {
    0xA0, 0x00, 0x11, 0x0B, 0x00,
    (uint8_t)(src >> 8), (uint8_t)(src & 0xFF),
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),
    0x03, 0xC4, selector, static_cast<uint8_t>(on ? enabled_value : 0x00), 0x00, 0x00,
    0x00, 0x00
  };
  const size_t crc_len = sizeof(frame) - 2;
  const uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len] = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;
  ESP_LOGD(TAG, "TX: %s %s", name, on ? "ON" : "OFF");
  log_raw_data("Estia TX", frame, sizeof(frame));
  this->send_estia_tracked_(frame, sizeof(frame), 0x03C4);
}

void ToshibaAbClimate::send_estia_antibacteria(bool on) {
  this->send_estia_feature_(0x60, 0x20, on, "Anti Bacteria");
}

void ToshibaAbClimate::send_estia_frost_protection(bool on) {
  this->send_estia_feature_(0x02, 0x02, on, "Frost Protection");
}

void ToshibaAbClimate::send_estia_night_setback(bool on) {
  this->send_estia_feature_(0x88, 0x08, on, "Night Setback");
}

void ToshibaAbClimate::publish_estia_feature_states_(uint8_t mode) {
  // Both periodic 0x58 and immediate 0x1C 03:C6 frames carry these bits.
  if (this->antibacteria_switch_) this->antibacteria_switch_->publish_state((mode & 0x80) != 0);
  if (this->frost_protection_switch_) this->frost_protection_switch_->publish_state((mode & 0x08) != 0);
  if (this->night_setback_switch_) this->night_setback_switch_->publish_state((mode & 0x20) != 0);
}

void ToshibaAbClimate::send_estia_mode(uint8_t mode_cmd) {
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode: not sending Estia mode command");
    return;
  }

  uint16_t src = this->estia_source_address_;
  uint16_t dst = this->estia_master_address_;

  // Mode command: A0:00:11:08:00:SRC:08:00:03:C0:CMD:CRC
  // 0x02=heating, 0x01=cooling
  uint8_t frame[] = {
    0xA0, 0x00,                         // prefix
    0x11,                               // type: command
    0x08,                               // length: 8
    0x00,                               // fixed
    (uint8_t)(src >> 8), (uint8_t)(src & 0xFF),  // source
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),  // dest: master
    0x03, 0xC0,                         // dtype: mode control
    mode_cmd,                           // 0x02=heat, 0x01=cool
    0x00, 0x00                          // CRC placeholder
  };

  size_t crc_len = sizeof(frame) - 2;
  uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len]     = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;

  ESP_LOGD(TAG, "TX: mode=%s (cmd=0x%02X)", mode_cmd == 0x01 ? "COOL" : "HEAT", mode_cmd);
  log_raw_data("Estia TX", frame, sizeof(frame));

  this->send_estia_tracked_(frame, sizeof(frame), 0x03C0);  // ACK: 00:A1:03:C0
}

void ToshibaAbClimate::send_estia_automatik_mode(bool on) {
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode: not sending Estia Automatik mode command");
    return;
  }

  const uint16_t src = this->estia_source_address_;
  // Captured from the wired remote's Automatik button. Dtype 03:C4 with
  // payload 01:01:00:00 enables heating-curve control; 01:00:00:00 disables it.
  uint8_t frame[] = {
    0xA0, 0x00, 0x11, 0x0B, 0x00,
    (uint8_t) (src >> 8), (uint8_t) (src & 0xFF),
    0x08, 0x00, 0x03, 0xC4, 0x01, on ? (uint8_t) 0x01 : (uint8_t) 0x00,
    0x00, 0x00, 0x00, 0x00
  };
  const size_t crc_len = sizeof(frame) - 2;
  const uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len] = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;
  ESP_LOGD(TAG, "TX: Automatik mode=%s", on ? "ON" : "OFF");
  log_raw_data("Estia TX", frame, sizeof(frame));
  this->send_estia_tracked_(frame, sizeof(frame), 0x03C4);
}

void ToshibaAbClimate::set_estia_zone1_operating_mode_(climate::ClimateMode mode) {
  const auto *zone = this->zone1_climate_ != nullptr ? this->zone1_climate_ : this->zone2_climate_;
  if (zone != nullptr && zone->mode == climate::CLIMATE_MODE_OFF) {
    const climate::ClimateMode last_mode = this->estia_last_active_mode_;
    if (mode != last_mode) {
      this->estia_pending_mode_cmd_ = mode == climate::CLIMATE_MODE_COOL ? 0x01 : 0x02;
      this->estia_zone1_on_pending_ = true;
      this->estia_mode_retries_ = 0;
      this->send_estia_mode(this->estia_pending_mode_cmd_);
      this->set_timeout("estia_poweron", 3000, [this]() { this->estia_mode_retry_timeout_(); });
    } else {
      this->send_estia_zone1_operation(true);
    }
  } else {
    this->send_estia_mode(mode == climate::CLIMATE_MODE_COOL ? 0x01 : 0x02);
  }
}

void ToshibaAbClimate::estia_mode_retry_timeout_() {
  if (!this->estia_zone1_on_pending_) return;

  estia_mode_retries_++;
  if (estia_mode_retries_ < 3) {
    ESP_LOGW(TAG, "No mode ACK, retry %d/3", estia_mode_retries_);
    this->send_estia_mode(estia_pending_mode_cmd_);
    this->set_timeout("estia_poweron", 3000, [this]() {
      this->estia_mode_retry_timeout_();
    });
  } else {
    ESP_LOGW(TAG, "No mode ACK after 3 retries, sending power on anyway");
    this->estia_zone1_on_pending_ = false;
    this->send_estia_zone1_operation(true);
  }
}

void ToshibaAbClimate::update_estia_demand_(uint8_t ai1, uint8_t ai2, uint8_t ai3) {
  if (ai1 > 15 || ai2 > 15 || ai3 > 15) {
    ESP_LOGW(TAG, "Ignoring invalid demand channels: %u/%u/%u", ai1, ai2, ai3);
    return;
  }
  if (this->demand_sensor_) this->demand_sensor_->publish_state(ai1);
  // Do not let an older echo replace a demand command still awaiting its ACK.
  if (!this->estia_pending_cmd_.empty() && this->estia_pending_ack_dtype_ == 0x005F) return;
  this->estia_demand_value_ = ai1;
  this->estia_demand_ai2_ = ai2;
  this->estia_demand_ai3_ = ai3;
  ESP_LOGV(TAG, "Demand state: AI1=%u AI2=%u AI3=%u", ai1, ai2, ai3);
}

void ToshibaAbClimate::send_estia_demand(uint8_t demand) {
  if (!this->is_estia_r32()) return;
  if (this->read_only_) {
    ESP_LOGW(TAG, "Read-only mode: not sending Estia demand command");
    return;
  }
  if (demand > 15) demand = 15;
  estia_demand_value_ = demand;
  uint16_t dst = this->estia_master_address_;

  // 0-10V demand command: A0:00:11:0A:00:00:41:08:00:00:5F:DD:00:00:CRC
  // Uses source address 0x0041 (0-10V interface address)
  uint8_t frame[] = {
    0xA0, 0x00,                         // prefix
    0x11,                               // type: command
    0x0A,                               // length: 10
    0x00,                               // fixed
    0x00, 0x41,                         // source: 0-10V interface address
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),  // dest: master
    0x00, 0x5F,                         // dtype: demand control
    demand,                             // demand value (0..15)
    this->estia_demand_ai2_, this->estia_demand_ai3_,  // Retain the other demand channels.
    0x00, 0x00                          // CRC placeholder
  };

  size_t crc_len = sizeof(frame) - 2;
  uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len]     = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;

  ESP_LOGV(TAG, "TX: demand=%u/15", demand);
  log_raw_data("Estia TX", frame, sizeof(frame));

  this->send_estia_tracked_(frame, sizeof(frame), 0x005F);  // ACK: 00:A1:00:5F
}

void ToshibaAbClimate::send_estia_demand_heartbeat() {
  if (!this->is_estia_r32() || this->read_only_ || !this->demand_enabled_ ||
      !this->estia_demand_value_.has_value() || this->is_initial_frame_send_block_active_(millis())) return;
  // Emulate 0-10V interface periodic status (0x55 from 0x0041)
  // Captured: 55:0C:00:00:41:08:00:00:9F:00:DD:14:00:00:CRC
  // raw[10]=AI1, raw[11]=constant 0x14, raw[12:13]=AI2/AI3.
  uint16_t dst = this->estia_master_address_;
  uint8_t frame[] = {
    0xA0, 0x00,                         // prefix
    0x55,                               // type: remote status
    0x0C,                               // length: 12
    0x00,                               // fixed
    0x00, 0x41,                         // source: 0-10V interface address
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),  // dest: master
    0x00, 0x9F,                         // dtype: 0-10V status
    0x00, *estia_demand_value_,          // 0x00 + known demand value
    0x14,                               // Observed constant, meaning unverified.
    this->estia_demand_ai2_, this->estia_demand_ai3_,
    0x00, 0x00                          // CRC placeholder
  };

  size_t crc_len = sizeof(frame) - 2;
  uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len]     = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;

  ESP_LOGV(TAG, "TX: demand heartbeat (demand=%u/15)", *estia_demand_value_);
  log_raw_data("Estia TX", frame, sizeof(frame));

  std::vector<uint8_t> raw(frame, frame + sizeof(frame));
  this->enqueue_raw_frame_(raw);
}

void ToshibaAbClimate::send_estia_data_request(uint8_t subtype) {
  uint16_t src = this->estia_source_address_;
  uint16_t dst = this->estia_master_address_;

  // Data request frame: A0:00:15:0A:00:SRC:DST:00:E8:Cx:01:00:CRC
  // Mirrors what KNX gateway sends as 0x15 request
  uint8_t frame[] = {
    0xA0, 0x00,                         // prefix
    0x15,                               // type: data request
    0x0A,                               // length: 10
    0x00,                               // fixed
    (uint8_t)(src >> 8), (uint8_t)(src & 0xFF),  // source
    (uint8_t)(dst >> 8), (uint8_t)(dst & 0xFF),  // dest: master
    0x00, 0xE8,                         // data type
    subtype,                            // C0=temperatures, C1=counters
    0x01, 0x00,                         // request params
    0x00, 0x00                          // CRC placeholder
  };

  size_t crc_len = sizeof(frame) - 2;
  uint16_t crc = estia_crc16(frame, crc_len);
  frame[crc_len]     = (crc >> 8) & 0xFF;
  frame[crc_len + 1] = crc & 0xFF;

  ESP_LOGV(TAG, "TX: data request E8:%02X", subtype);
  log_raw_data("Estia TX", frame, sizeof(frame));

  std::vector<uint8_t> raw(frame, frame + sizeof(frame));
  this->enqueue_raw_frame_(raw);
}

bool ToshibaAbClimate::control_vent(bool state) {
  if (!tcc_state.power) {
    ESP_LOGW(TAG, "Can't control vent when powered off");
    return false;
  }
  ESP_LOGD(TAG, "Control vent: %d", state);
  TccState new_state = TccState{tcc_state};
  new_state.vent = state;
  return send_new_state(&new_state) > 0;
}

static uint8_t estia_first_gen_raw_checksum(const uint8_t *raw, size_t raw_len) {
  uint16_t sum = 0;
  if (raw_len < 2) return 0;
  for (size_t i = 0; i < raw_len - 1; i++) sum += raw[i];
  return static_cast<uint8_t>(sum & 0xFF);
}

static DataFrame make_estia_first_gen_frame(uint8_t src, uint8_t dst, const uint8_t *payload, size_t payload_len) {
  DataFrame frame{};
  const size_t inner_size = payload_len + 4;
  frame.raw[0] = static_cast<uint8_t>(payload_len + 7);
  frame.raw[1] = src;
  frame.raw[2] = dst;
  for (size_t i = 0; i < payload_len; i++) frame.raw[3 + i] = payload[i];
  frame.raw[inner_size - 1] = estia_first_gen_raw_checksum(frame.raw, inner_size);
  // Do not assign frame.data_length here: it aliases raw[3], which is the
  // first-generation Estia payload marker (typically 0xE0). DataFrame::size()
  // derives TU2C/first-generation Estia length from raw[0].
  frame.set_tu2c(true);
  return frame;
}

void ToshibaAbClimate::send_estia_first_gen_zone1(bool on) {
  if (this->read_only_) return;
  const uint8_t payload[] = {0xE0, 0x01, 0x21, static_cast<uint8_t>(on ? 0x03 : 0x02)};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_dhw_on() {
  if (this->read_only_) return;
  const uint8_t payload[] = {0xE0, 0x01, 0x21, 0x0C};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_dhw_off() {
  if (this->read_only_) return;
  const uint8_t payload[] = {0xE0, 0x01, 0x21, 0x08};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_dhw_boost(bool on) {
  if (this->read_only_) return;
  const uint8_t payload[] = {0xE0, 0x01, 0x24, 0x10, static_cast<uint8_t>(on ? 0x10 : 0x00)};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_antibacteria(bool on) {
  if (this->read_only_) return;
  const uint8_t payload[] = {0xE0, 0x01, 0x24, 0x60, static_cast<uint8_t>(on ? 0x20 : 0x00)};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_frost_protection(bool on) {
  if (this->read_only_) return;
  const uint8_t payload[] = {0xE0, 0x01, 0x24, 0x02, static_cast<uint8_t>(on ? 0x02 : 0x00)};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_auto_mode(bool on) {
  if (this->read_only_) return;
  const uint8_t payload[] = {0xE0, 0x01, 0x24, 0x01, static_cast<uint8_t>(on ? 0x01 : 0x00)};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_night_setback(bool on) {
  if (this->read_only_) return;
  const uint8_t payload[] = {0xE0, 0x01, 0x24, 0x88, static_cast<uint8_t>(on ? 0x08 : 0x00)};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_silent_mode(bool on) {
  if (this->read_only_ || !this->is_estia_first_gen()) return;
  const uint8_t payload[] = {0xE0, 0x01, 0x24, 0x04, static_cast<uint8_t>(on ? 0x04 : 0x00)};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_dhw_setpoint(float target_temp) {
  if (this->read_only_) return;
  uint8_t encoded = static_cast<uint8_t>(std::round((target_temp + 16.0f) * 2.0f));
  const uint8_t payload[] = {0xE0, 0x01, 0x23, 0x08, 0x00, 0x00, encoded, 0x00};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_zone1_mode(climate::ClimateMode mode) {
  if (this->read_only_) return;
  if (mode != climate::CLIMATE_MODE_HEAT && mode != climate::CLIMATE_MODE_COOL && mode != climate::CLIMATE_MODE_AUTO)
    return;
  if (!this->estia_first_gen_pump_state_known_) {
    this->estia_first_gen_pending_zone1_mode_ = mode;
    return;
  }
  this->send_estia_first_gen_auto_mode(mode == climate::CLIMATE_MODE_AUTO);
  // Series 5 captures: preserve configured DHW availability in both mode bytes.
  const uint8_t mode_byte = (mode == climate::CLIMATE_MODE_COOL ? 0x01 : 0x02) |
                           (this->estia_first_gen_dhw_available_ ? 0x04 : 0x00);
  const uint8_t payload[] = {0xE0, 0x01, 0x22, mode_byte, mode_byte};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_zone1_setpoint(float target_temp, climate::ClimateMode mode) {
  if (this->read_only_) return;
  if (mode != climate::CLIMATE_MODE_HEAT && mode != climate::CLIMATE_MODE_COOL) return;
  const bool cooling = mode == climate::CLIMATE_MODE_COOL;
  const float minimum = cooling ? 7.0f : 20.0f;
  const float maximum = cooling ? 25.0f : 65.0f;
  if (!std::isfinite(target_temp) || target_temp < minimum || target_temp > maximum) {
    ESP_LOGW(TAG, "Ignoring invalid first-generation Estia Zone 1 setpoint %.1f°C", target_temp);
    return;
  }
  const uint8_t encoded = static_cast<uint8_t>(std::round((target_temp + 16.0f) * 2.0f));
  // Keep PR #243's heating layout; cooling follows an accepted R410A remote capture.
  const uint8_t payload[] = {0xE0, 0x01, 0x23, static_cast<uint8_t>(cooling ? 0x01 : 0x02),
                             encoded, static_cast<uint8_t>(cooling ? encoded : 0x66), 0xA2, encoded};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_request_data(uint8_t request_code) {
  if (this->read_only_) return;
  const uint8_t payload[] = {0xE0, 0x41, 0x5C, 0x70, request_code};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

DataFrame ToshibaAbClimate::make_estia_first_gen_fault_query_() const {
  // Captured R410A request: E0:61:29, followed by a broadcast E0:A0:29 reply.
  const uint8_t payload[] = {0xE0, 0x61, 0x29};
  return make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload));
}

void ToshibaAbClimate::send_estia_first_gen_ping_() {
  if (!this->is_estia_first_gen() || !this->ping_enabled_ || !this->master_address_confirmed_) return;
  const uint8_t payload[] = {0xE0, 0x41, 0x0C, 0x81, 0x00, 0x00, 0x48, 0x00};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::send_estia_first_gen_header_status_() {
  // Only the physical Header (0x60) was observed sending this announcement.
  if (!this->is_estia_first_gen() || !this->ping_enabled_ ||
      this->remote_address_ != TOSHIBA_ESTIA_REMOTE_DEFAULT || !this->master_address_confirmed_) return;
  const uint8_t payload[] = {0xE0, 0x61, 0x31, 0x00};
  this->send_command(make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

bool ToshibaAbClimate::read_estia_first_gen_dn(uint8_t code, EstiaDnReadCallback callback) {
  if (this->read_only_ || !this->is_estia_first_gen() || this->estia_dn_pending_ ||
      this->is_initial_frame_send_block_active_(millis())) return false;
  // F5 reads this code; F1/F2 navigate to the next/previous code.
  const uint8_t payload[] = {0xE0, 0x41, 0x1A, 0xF5, code, 0x00};
  auto frame = make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload));
  if (!this->enqueue_command_(frame)) return false;
  this->estia_dn_pending_ = true;
  this->estia_dn_sent_ = false;
  this->estia_dn_code_ = code;
  this->estia_dn_source_ = this->remote_address_;
  this->estia_dn_dest_ = this->master_address_;
  this->estia_dn_callback_ = std::move(callback);
  return true;
}

bool ToshibaAbClimate::write_estia_first_gen_dn(uint8_t code, uint8_t value) {
  if (this->read_only_ || !this->is_estia_first_gen() ||
      this->is_initial_frame_send_block_active_(millis())) return false;
  const uint8_t payload[] = {0xE0, 0x01, 0x1C, code, value};
  return this->enqueue_command_(
      make_estia_first_gen_frame(this->remote_address_, this->master_address_, payload, sizeof(payload)));
}

void ToshibaAbClimate::set_curve_shift(int shift) {
  if (shift < -5 || shift > 5) return;
  if (this->write_estia_first_gen_dn(ESTIA_DN_CURVE_SHIFT, static_cast<uint8_t>(shift)))
    this->curve_shift_refresh_ = true;
}

void ToshibaAbClimate::update_estia_dn_() {
  const uint32_t now = millis();
  if (this->estia_dn_pending_ && this->estia_dn_sent_ && now - this->estia_dn_sent_ms_ >= ESTIA_DN_READ_TIMEOUT_MILLIS) {
    this->estia_dn_pending_ = false;
    auto callback = std::move(this->estia_dn_callback_);
    this->estia_dn_callback_ = {};
    if (callback) callback(false, 0);
  }
  if (this->curve_shift_select_ == nullptr ||
      (!this->curve_shift_refresh_ && now - this->last_curve_shift_poll_ms_ < ESTIA_CURVE_SHIFT_POLL_MILLIS)) return;
  if (this->read_estia_first_gen_dn(ESTIA_DN_CURVE_SHIFT, [this](bool success, uint8_t value) {
        if (!success) return;
        const int shift = value < 128 ? value : int(value) - 256;
        if (shift < -5 || shift > 5) {
          ESP_LOGW(TAG, "Ignoring out-of-range curve shift %d", shift);
          return;
        }
        this->curve_shift_select_->publish_state(std::to_string(shift));
      })) {
    this->curve_shift_refresh_ = false;
    this->last_curve_shift_poll_ms_ = now;
  }
}

void ToshibaAbClimate::decode_estia_first_gen_dn_(const DataFrame *frame) {
  // Called only after checksum validation. Require a complete DN response,
  // addressed to this request, and the exact code: unsupported codes may alias.
  if (!this->estia_dn_pending_ || !this->estia_dn_sent_ ||
      millis() - this->estia_dn_sent_ms_ >= ESTIA_DN_READ_TIMEOUT_MILLIS || frame->raw[0] != 0x0C ||
      frame->raw[1] != this->estia_dn_dest_ || frame->raw[2] != this->estia_dn_source_ ||
      frame->raw[3] != 0xE0 || frame->raw[4] != 0x80 || frame->raw[5] != 0x1A ||
      frame->raw[6] != this->estia_dn_code_) return;
  this->estia_dn_pending_ = false;
  auto callback = std::move(this->estia_dn_callback_);
  this->estia_dn_callback_ = {};
  if (callback) callback(true, frame->raw[7]);
}

void ToshibaAbClimate::estia_first_gen_reset_remote_error_() {
  if (!this->begin_remote_error_autoreset_()) return;
  ESP_LOGI(TAG, "Estia first-gen remote error reset: resending last known DHW state (%s)",
           this->estia_first_gen_dhw_active_ ? "on" : "off");
  if (this->estia_first_gen_dhw_active_) {
    this->send_estia_first_gen_dhw_on();
  } else {
    this->send_estia_first_gen_dhw_off();
  }
}

void ToshibaAbClimate::process_received_data_estia_first_gen_(const DataFrame *frame) {
  if (frame == nullptr) return;
  const uint8_t len = frame->raw[0];
  const uint8_t raw_len = len > 3 ? len - 3 : 0;
  if (len < 7 || raw_len > DATA_FRAME_MAX_SIZE) return;

  const uint8_t src = frame->raw[1];
  const bool has_master_status_signature = frame->raw[3] == 0xE0 && frame->raw[5] == 0x31;
  const bool has_master_keepalive_signature = len == 0x0A && frame->raw[5] == 0x3A;
  const bool has_remote_ping_signature = frame->raw[3] == 0xE0 && frame->raw[4] == 0x41 && frame->raw[5] == 0x0C;
  const bool is_remote_source = src == this->remote_address_ || (src >= 0x60 && src <= TOSHIBA_ESTIA_REMOTE_MAX);
  const bool is_possible_master_source = !is_remote_source;
  const bool is_master_source = src == this->master_address_ ||
                                (this->master_address_auto_ && !this->master_address_confirmed_ &&
                                 is_possible_master_source && has_master_keepalive_signature);
  auto unknown_label = [&]() -> std::string {
    char buf[40];
    if (is_master_source) {
      return "unknown data from master";
    }
    if (is_remote_source) {
      std::snprintf(buf, sizeof(buf), "unknown data from remote %02X", src);
      return buf;
    }
    std::snprintf(buf, sizeof(buf), "unknown data from source %02X", src);
    return buf;
  };
  auto frame_label = [&]() -> std::string {
    if (is_master_source && has_master_keepalive_signature) {
      return "Master keepalive";
    }
    if (is_master_source && has_master_status_signature) {
      return "Master status";
    }
    if (is_master_source && frame->raw[4] == 0x80 && frame->raw[5] == 0x5C) {
      return "Master reporting data/sensor value";
    }
    if (is_master_source && frame->raw[4] == 0x80 && frame->raw[5] == 0xA2) {
      return "Master reporting data/sensor not available";
    }
    if (is_master_source && len == 0x0A && frame->raw[4] == 0x80 && frame->raw[5] == 0xA1) {
      return "Master acknowledging remote command";
    }
    if (is_master_source && frame->raw[4] == 0x80 && frame->raw[5] == 0x0C) {
      return "Master ackowledging remote PING";
    }
    if (is_master_source) {
      return unknown_label();
    }
    if (is_remote_source && len == 0x0C && frame->raw[4] == 0x41 && frame->raw[5] == 0x5C) {
      char buf[40];
      std::snprintf(buf, sizeof(buf), "remote data/sensor 0x%02X query", frame->raw[6]);
      return buf;
    }
    if (is_remote_source && has_remote_ping_signature) {
      return "Remote PING";
    }
    if (is_remote_source && frame->raw[3] == 0xE0 && frame->raw[4] == 0x01 && frame->raw[5] == 0x21) {
      return "Remote command";
    }
    if (is_remote_source && frame->raw[3] == 0xE0 && frame->raw[4] == 0x01 && frame->raw[5] == 0x23) {
      return "Remote command: setpoint change";
    }
    if (is_remote_source && frame->raw[3] == 0xE0 && frame->raw[5] == 0x31) {
      if (frame->raw[6] == 0x00) {
        return "Remote status OK";
      }
      char buf[40];
      std::snprintf(buf, sizeof(buf), "Remote status error 0x%02X", frame->raw[6]);
      return buf;
    }
    return unknown_label();
  };
  const std::string label = frame_label();
  log_tu2c_data_frame(label, frame);

  if (frame->raw[raw_len - 1] != estia_first_gen_raw_checksum(frame->raw, raw_len)) {
    ESP_LOGD(TAG, "Estia first-gen checksum fail for %s", label.c_str());
    return;
  }
  // Detect recovery before decoding a fault carried by this very frame, even
  // if RX resumes before loop() observes the timeout. API reconnects do not
  // affect these AB-master timestamps or the pending refresh.
  if (src == this->master_address_ && this->estia_first_gen_master_online_ &&
      millis() - this->last_master_alive_millis_ > LAST_ALIVE_TIMEOUT_MILLIS) {
    this->invalidate_estia_first_gen_fault_();
    this->estia_first_gen_fault_refresh_pending_ = true;
  }
  this->decode_estia_first_gen_dn_(frame);
  // Captured fault announcements (C0:29) and replies to another controller's
  // status requests (A0:29). Both are broadcasts; zero is an explicit clear.
  // raw[6] is an uninterpreted payload byte, not a fault-family selector.
  if (len == 0x0C && src == this->master_address_ && frame->raw[2] == 0xFF &&
      frame->raw[3] == 0xE0 && (frame->raw[4] == 0xC0 || frame->raw[4] == 0xA0) && frame->raw[5] == 0x29) {
    this->update_estia_first_gen_fault_(frame->raw[7]);
  }
  if (has_master_keepalive_signature && is_possible_master_source)
    this->record_discovered_address_(src, false);
  if (has_remote_ping_signature && is_remote_source) this->record_discovered_address_(src, true);
  if (has_master_keepalive_signature && is_possible_master_source) {
    if (this->master_address_auto_ && !this->master_address_confirmed_ && src != this->master_address_) {
      ESP_LOGI(TAG, "Estia first-gen master keepalive from 0x%02X; switching master address from 0x%02X",
               src, this->master_address_);
      this->master_address_ = src;
    }
    if (src == this->master_address_ && !this->master_address_confirmed_) {
      this->master_address_confirmed_ = true;
      ESP_LOGI(TAG, "Estia first-gen master address confirmed: 0x%02X", this->master_address_);
    }
    if (src == this->master_address_ && frame->raw[2] == 0xFF && frame->raw[3] == 0xFF && frame->raw[4] == 0x00)
      this->last_master_keepalive_ms_ = millis();
  }
  if (is_remote_source && frame->raw[3] == 0xE0 && frame->raw[5] == 0x31) {
    if (frame->raw[6] == 0x00) {
      this->update_remote_error_(false);
    } else {
      ESP_LOGW(TAG, "Estia first-gen remote status error: 0x%02X", frame->raw[6]);
      if (frame->raw[6] == 0x49) {
        this->update_remote_error_(true);
        if (this->autoreset_errors_) {
          this->estia_first_gen_reset_remote_error_();
        } else {
          ESP_LOGD(TAG, "Ignoring Estia first-gen remote error reset because autoreset_errors is disabled");
        }
      }
    }
  }
  if (is_remote_source) {
    this->handle_remote_address_collision_(src, "Estia remote-address collision from decoded remote frame");
  }
  if (src == this->master_address_) {
    this->estia_first_gen_master_online_ = true;
    this->last_master_alive_millis_ = millis();
    if (this->connected_binary_sensor_) this->connected_binary_sensor_->publish_state(true);
  }
  if (src == this->master_address_ && frame->raw[3] == 0xE0 && frame->raw[5] == 0x31 && raw_len >= 12) {
    // A complete status includes raw[10] and its checksum. Learn availability
    // before sending a mode deferred until Zone 1 becomes active.
    const bool dhw_available = (frame->raw[6] & 0x80) != 0;
    if (!this->estia_first_gen_pump_state_known_ || dhw_available != this->estia_first_gen_dhw_available_) {
      ESP_LOGD(TAG, "ESTIA DHW detected: %s (Heat 0x%02X, Cool 0x%02X)",
               dhw_available ? "present" : "not present", dhw_available ? 0x06 : 0x02, dhw_available ? 0x05 : 0x01);
    }
    this->estia_first_gen_dhw_available_ = dhw_available;
    this->estia_first_gen_pump_state_known_ = true;
    this->estia_first_gen_zone1_active_ = frame->raw[6] & 0x01;
    this->estia_first_gen_zone1_cooling_ = (frame->raw[6] & 0x60) == 0x20;
    if (this->estia_first_gen_zone1_active_ && this->estia_first_gen_pending_zone1_mode_.has_value()) {
      const auto pending_mode = *this->estia_first_gen_pending_zone1_mode_;
      this->estia_first_gen_pending_zone1_mode_.reset();
      this->send_estia_first_gen_zone1_mode(pending_mode);
    }
    this->estia_first_gen_dhw_active_ = frame->raw[6] & 0x02;
    this->estia_first_gen_dhw_boost_active_ = frame->raw[7] & 0x40;
    this->estia_first_gen_antibacteria_enabled_ = frame->raw[7] & 0x80;
    this->estia_first_gen_auto_mode_active_ = frame->raw[7] & 0x04;
    this->estia_first_gen_dhw_resistor_active_ = frame->raw[8] & 0x04;
    this->estia_first_gen_dhw_compressor_active_ = frame->raw[8] & 0x08;
    this->estia_first_gen_dhw_encoded_ = frame->raw[9];
    this->estia_first_gen_zone1_encoded_ = frame->raw[10];
    this->mode = this->estia_first_gen_dhw_active_ ? climate::CLIMATE_MODE_HEAT : climate::CLIMATE_MODE_OFF;
    this->target_temperature = static_cast<float>(frame->raw[9]) / 2.0f - 16.0f;
    this->publish_state();
    if (this->zone1_switch_) this->zone1_switch_->publish_state(this->estia_first_gen_zone1_active_);
    if (this->dhw_boost_switch_) this->dhw_boost_switch_->publish_state(this->estia_first_gen_dhw_boost_active_);
    if (this->antibacteria_switch_) this->antibacteria_switch_->publish_state(this->estia_first_gen_antibacteria_enabled_);
    if (this->dhw_compressor_active_binary_sensor_)
      this->dhw_compressor_active_binary_sensor_->publish_state(this->estia_first_gen_dhw_compressor_active_);
    if (this->dhw_resistor_active_binary_sensor_)
      this->dhw_resistor_active_binary_sensor_->publish_state(this->estia_first_gen_dhw_resistor_active_);
    if (this->waterpump_active_binary_sensor_)
      this->waterpump_active_binary_sensor_->publish_state((frame->raw[8] & 0x10) != 0);
    if (this->heating_cooling_compressor_active_binary_sensor_)
      this->heating_cooling_compressor_active_binary_sensor_->publish_state((frame->raw[8] & 0x02) != 0);
    if (this->heating_resistor_active_binary_sensor_)
      this->heating_resistor_active_binary_sensor_->publish_state((frame->raw[8] & 0x01) != 0);
    if (this->heating_external_booster_active_binary_sensor_)
      this->heating_external_booster_active_binary_sensor_->publish_state((frame->raw[8] & 0x80) != 0);
    if (this->frost_protection_switch_)
      this->frost_protection_switch_->publish_state((frame->raw[7] & 0x08) != 0);
    if (this->silent_mode_switch_)
      this->silent_mode_switch_->publish_state((frame->raw[7] & 0x10) != 0);
    if (this->night_setback_switch_)
      this->night_setback_switch_->publish_state((frame->raw[7] & 0x20) != 0);
    if (this->test_mode_active_binary_sensor_)
      this->test_mode_active_binary_sensor_->publish_state((frame->raw[6] & 0x04) != 0);
    if (this->zone1_target_temperature_sensor_) this->zone1_target_temperature_sensor_->publish_state(static_cast<float>(frame->raw[10]) / 2.0f - 16.0f);
    const bool has_status_temperatures = frame->raw[0] == 0x15 && len > 18;
    // Zero means no DHW sensor on heating-only systems, not -16 degrees.
    if (has_status_temperatures && frame->raw[12] != 0x00)
      this->publish_dhw_current_temperature_(static_cast<float>(frame->raw[12]) / 2.0f - 16.0f);
    // First-generation models can report Zone 1 in either slot. Keep the
    // existing byte-14 mapping when populated; #242 captures use byte 13 with
    // byte 14 empty in the same 0x15 status layout. Length alone cannot select it.
    const uint8_t zone1_temperature_offset = has_status_temperatures && frame->raw[14] != 0x00 ? 14 : 13;
    const bool has_zone1_temperature = has_status_temperatures && frame->raw[zone1_temperature_offset] != 0x00;
    const float zone1_temperature = has_zone1_temperature
                                        ? static_cast<float>(frame->raw[zone1_temperature_offset]) / 2.0f - 16.0f
                                        : NAN;
    if (has_zone1_temperature && this->zone1_water_temp_sensor_)
      this->zone1_water_temp_sensor_->publish_state(zone1_temperature);
    if (has_status_temperatures) {
      ESP_LOGD(TAG, "Estia first-gen status temperatures: Zone 1=%.1f°C (byte %u; raw 13=0x%02X, raw 14=0x%02X)",
               zone1_temperature, zone1_temperature_offset, frame->raw[13], frame->raw[14]);
    }
    if (this->zone1_climate_ != nullptr) {
      this->zone1_climate_->mode = !this->estia_first_gen_zone1_active_
                                      ? climate::CLIMATE_MODE_OFF
                                      : (this->estia_first_gen_auto_mode_active_ ? climate::CLIMATE_MODE_AUTO
                                                                               : ((frame->raw[6] & 0x60) == 0x20
                                                                                      ? climate::CLIMATE_MODE_COOL
                                                                                      : climate::CLIMATE_MODE_HEAT));
      this->zone1_climate_->target_temperature = static_cast<float>(frame->raw[10]) / 2.0f - 16.0f;
      if (has_zone1_temperature) {
        this->zone1_climate_->current_temperature = zone1_temperature;
      }
      this->zone1_climate_->publish_state();
    }
  } else if (src == this->master_address_ &&
             (frame->raw[2] == this->remote_address_ || frame->raw[2] == 0xFF) &&
             frame->raw[4] == 0x80 && frame->raw[5] == 0x5C && len > 8) {
    const uint16_t value = encode_uint16(frame->raw[6], frame->raw[7]);
    bool published_polled_sensor = false;
    if (this->last_sensor_query_id_ != 0xFF) {
      for (auto &ps : this->polled_sensors_) {
        if (ps.is(this->last_sensor_query_id_)) {
          // 0x5C carries signed 16-bit values; -1 C and -2 C are valid
          // temperatures and must not be treated as sentinels.
          const float sensor_value = static_cast<float>(static_cast<int16_t>(value)) * ps.scale;
          if (ps.sensor != nullptr) {
            ps.sensor->publish_state(sensor_value);
          }
          published_polled_sensor = true;
          ESP_LOGD(TAG, "Estia first-gen sensor: id=0x%02X raw=0x%04X", this->last_sensor_query_id_, value);
          break;
        }
      }
      this->sensor_query_outstanding_ = false;
      this->last_sensor_query_id_ = 0xFF;
    }
    if (!published_polled_sensor) {
      ESP_LOGW(TAG, "Ignoring unmatched Estia sensor reply 0x5C raw=0x%04X", value);
    }
  } else if (src == this->master_address_ &&
             (frame->raw[2] == this->remote_address_ || frame->raw[2] == 0xFF) &&
             frame->raw[4] == 0x80 && frame->raw[5] == 0xA2) {
    if (this->sensor_query_outstanding_ || this->last_sensor_query_id_ != 0xFF) {
      ESP_LOGD(TAG, "Estia first-gen sensor not available: id=0x%02X", this->last_sensor_query_id_);
    }
    this->sensor_query_outstanding_ = false;
    this->last_sensor_query_id_ = 0xFF;
  } else {
    log_raw_data("Estia first-gen", frame->raw, len);
  }
}

void ToshibaAbEstiaZone1Switch::write_state(bool state) {
  this->climate_->send_estia_first_gen_zone1(state);
}

void ToshibaAbEstiaDhwBoostSwitch::write_state(bool state) {
  this->climate_->send_estia_first_gen_dhw_boost(state);
}

void ToshibaAbEstiaAntibacteriaSwitch::write_state(bool state) {
  if (this->climate_->is_estia_first_gen())
    this->climate_->send_estia_first_gen_antibacteria(state);
  else
    this->climate_->send_estia_antibacteria(state);
}

void ToshibaAbEstiaFrostProtectionSwitch::write_state(bool state) {
  if (this->climate_->is_estia_first_gen())
    this->climate_->send_estia_first_gen_frost_protection(state);
  else
    this->climate_->send_estia_frost_protection(state);
}

void ToshibaAbEstiaNightSetbackSwitch::write_state(bool state) {
  if (this->climate_->is_estia_first_gen())
    this->climate_->send_estia_first_gen_night_setback(state);
  else
    this->climate_->send_estia_night_setback(state);
}

void ToshibaAbEstiaSilentModeSwitch::write_state(bool state) {
  this->climate_->send_estia_first_gen_silent_mode(state);
}

void ToshibaAbVentSwitch::write_state(bool state) {
  if (this->climate_->control_vent(state)) {
    // don't publish state. wait for the unit to report it's state
  }
}

void ToshibaAbReadOnlySwitch::write_state(bool state) {
  // Toggle read-only mode on the climate component
  this->climate_->set_read_only(state);
  // Publish the new state so Home Assistant UI reflects the change immediately
  this->publish_state(state);
}

void ToshibaAbClimate::set_master_address(uint8_t address) {
  this->last_master_keepalive_ms_.reset();
  this->master_address_ = address;
  this->tu2c_master_address_ = address;
  // A0 uses a two-byte destination: mode byte 0x08 followed by the same
  // one-byte master address supplied in YAML (for example 0x00 -> 0x0800).
  this->estia_master_address_ = 0x0800 | address;
  this->master_address_auto_ = false;
  this->master_address_confirmed_ = false;
}

}  // namespace toshiba_ab
}  // namespace esphome
