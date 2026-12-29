#pragma once

#include "esphome/core/defines.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/climate/climate.h"
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/select/select.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/uart/uart.h"
#include <algorithm>
#include <array>
#include <bitset>
#include <cctype>
#include <cmath>
#include <queue>
#include <functional>
#include <vector>
#ifdef USE_TOSHIBA_AB_INTERRUPTIBLE_TX
#include <SoftwareSerial.h>
#endif

namespace esphome {
namespace toshiba_ab {

class ToshibaAbClimate;

// Supported A0/R32 service codes (DN) and the numeric domain printed in the
// Toshiba service manual DN table. The device's fresh min/max narrows this
// further on every write, because some limits are model-dependent.
struct EstiaR32DnSpec {
  uint16_t code;
  int min_value;
  int max_value;
  bool is_signed;
};

enum class EstiaR32DnWriteResult : uint8_t {
  OK,                 // ACKed and a fresh readback matches the written byte.
  RANGE,              // Value outside the configured/device range; no write sent.
  TIMEOUT,            // ACK or readback did not complete within the bounded attempts.
  READBACK_MISMATCH,  // ACKed, but the readback never matched; the write is not retried.
  CANCELLED,          // Address reassignment, read-only mode, or queue teardown.
};

struct EstiaR32DnWriteOutcome {
  EstiaR32DnWriteResult result;
  uint8_t raw_value{0};
  bool has_raw_value{false};
  int device_min{0};
  int device_max{0};
  bool has_device_range{false};
};

using EstiaR32DnWriteCallback = std::function<void(const EstiaR32DnWriteOutcome &)>;

class ToshibaAbWallMountedLouvreSelect : public select::Select {
 public:
  explicit ToshibaAbWallMountedLouvreSelect(ToshibaAbClimate *parent) : parent_(parent) {}

 protected:
  void control(const std::string &value) override;
  ToshibaAbClimate *parent_;
};

class ToshibaAbEstiaCurveShiftSelect : public select::Select {
 public:
  explicit ToshibaAbEstiaCurveShiftSelect(ToshibaAbClimate *parent) : parent_(parent) {}
 protected:
  void control(const std::string &value) override;
  ToshibaAbClimate *parent_;
};

#ifdef USE_NUMBER
// Opt-in Home Assistant number for one A0/R32 service code (DN). It never
// scans the DN space and is only created when a `number: platform: toshiba_ab`
// entry is configured. Reads once after boot; writes are verified by the
// parent's serialized range-read/ACK/readback transaction. Periodic refresh is
// opt-in via update_interval.
class ToshibaAbEstiaDnNumber : public number::Number, public PollingComponent {
 public:
  explicit ToshibaAbEstiaDnNumber(ToshibaAbClimate *parent) : parent_(parent) {}
  void set_dn_code(uint16_t code) { this->dn_code_ = code; }
  void setup() override;
  void update() override;
  void dump_config() override;

 protected:
  void control(float value) override;
  void request_read_();
  void schedule_read_retry_();
  float decode_value_(uint8_t value) const;

  ToshibaAbClimate *parent_;
  uint16_t dn_code_{0};
  uint8_t read_retry_attempts_{0};
};
#endif

class ToshibaAbEstiaZoneClimate : public climate::Climate {
 public:
  explicit ToshibaAbEstiaZoneClimate(ToshibaAbClimate *parent, uint8_t zone = 1) : parent_(parent), zone_(zone) {}
  climate::ClimateTraits traits() override;
  void control(const climate::ClimateCall &call) override;
  void set_supports_heat(bool value) { supports_heat_ = value; }
  void set_supports_cool(bool value) { supports_cool_ = value; }
  void set_supports_auto(bool value) { supports_auto_ = value; }
  void report_night_setback(bool applied) {
    if (applied) {
      this->preset.reset();
      this->set_custom_preset_("Night setback");
    } else {
      this->clear_custom_preset_();
      this->preset = climate::CLIMATE_PRESET_NONE;
    }
    this->publish_state();
  }

 protected:
  ToshibaAbClimate *parent_;
  uint8_t zone_;
  bool supports_heat_{true};
  bool supports_cool_{true};
  bool supports_auto_{true};
};

const uint32_t ALIVE_MESSAGE_PERIOD_MILLIS = 5000;
const uint32_t MASTER_KEEPALIVE_SILENCE_MILLIS = 500;
const uint32_t MASTER_KEEPALIVE_SILENCE_END_MILLIS = 6000;
const uint32_t LAST_ALIVE_TIMEOUT_MILLIS = ALIVE_MESSAGE_PERIOD_MILLIS * 3 +1000;

const uint32_t PACKET_MIN_WAIT_MILLIS = 200;
const uint32_t FRAME_SEND_MILLIS_FROM_LAST_RECEIVE = 500;
const uint32_t FRAME_SEND_MILLIS_FROM_LAST_SEND = 500;
const uint32_t INITIAL_FRAME_SEND_BLOCK_MILLIS = 40000;
const uint32_t REMOTE_REANNOUNCE_TIMEOUT_MILLIS = 30000;
const uint32_t BUS_DISCOVERY_PERIOD_MILLIS = 180000;
const uint32_t ESTIA_DN_READ_TIMEOUT_MILLIS = 10000;
const uint32_t ESTIA_CURVE_SHIFT_POLL_MILLIS = 60000;
const uint8_t ESTIA_DN_CURVE_SHIFT = 0x27;

// const uint8_t TOSHIBA_MASTER = 0x00;  replaced by master_address_ which is set up in yaml
const uint8_t TOSHIBA_MASTER_DEFAULT = 0x00;
const uint8_t TOSHIBA_REMOTE_DEFAULT = 0x40;
const uint8_t TOSHIBA_REMOTE_MAX = 0x49;
const uint8_t TOSHIBA_TU2C_REMOTE_DEFAULT = 0x50;
const uint8_t TOSHIBA_TU2C_REMOTE_MAX = 0x59;
const uint8_t TOSHIBA_TU2C_TEMP_SENSOR = 0x52;
const uint8_t TOSHIBA_TU2C_MASTER_DEFAULT = 0x90;
const uint8_t TOSHIBA_ESTIA_REMOTE_DEFAULT = 0x60;
const uint8_t TOSHIBA_ESTIA_REMOTE_MAX = 0x69;
const uint8_t TOSHIBA_ESTIA_MASTER_DEFAULT = 0x70;
const uint8_t TOSHIBA_TEMP_SENSOR = 0x42;
const uint8_t TOSHIBA_BROADCAST = 0xF0;
const uint8_t TOSHIBA_REPORT = 0x52;

const uint8_t OPCODE_PING = 0x10;  
const uint8_t OPCODE_PARAMETER = 0x11;
const uint8_t OPCODE_ERROR_HISTORY = 0x15;
const uint8_t OPCODE_SENSOR_QUERY = 0x17;
const uint8_t OPCODE_ACK = 0x18;
const uint8_t OPCODE_SENSOR_VALUE = 0x1A;
const uint8_t OPCODE_STATUS = 0x1C;
const uint8_t OPCODE_TEMPERATURE = 0x55;
const uint8_t OPCODE_EXTENDED_STATUS = 0x58;

// Classic TCC-Link STATUS / EXTENDED_STATUS data byte offsets.
const uint8_t STATUS_DATA_MODEPOWER_BYTE = 2;
const uint8_t STATUS_DATA_POWER_MASK = 0b00000001;
const uint8_t STATUS_DATA_MODE_MASK = 0b11100000;
const uint8_t STATUS_DATA_MODE_SHIFT_BITS = 5;
const uint8_t STATUS_DATA_FLAGS_BYTE = 4;
// const uint8_t STATUS_DATA_COOLING_MASK = 0b00001000; // e.g. 48 in
// 01:52:11:04:80:86:48:01:09 const uint8_t STATUS_DATA_COOLING_SHIFT_BITS = 3;
// const uint8_t STATUS_DATA_HEATING_MASK = 0b00000001; // e.g. 81 in
// 01:52:11:04:80:86:81:01:C0. Also in DRY mode
const uint8_t STATUS_DATA_FANVENT_BYTE = 3;
const uint8_t STATUS_DATA_FAN_MASK = 0b11100000;
const uint8_t STATUS_DATA_FAN_SHIFT_BITS = 5;
const uint8_t TU2C_STATUS_FAN_HALF_MASK = 0x10;
static const char *const TU2C_FAN_LOW_MEDIUM = "Low-Medium";
static const char *const TU2C_FAN_MEDIUM_HIGH = "Medium-High";
const uint8_t STATUS_DATA_VENT_MASK = 0b00000100;
const uint8_t STATUS_DATA_VENT_SHIFT_BITS = 2;
const uint8_t STATUS_DATA_TARGET_TEMP_BYTE = 6;
// TU2C's regular and extended status payloads place the preset at different
// offsets. Extended status inserts room-temperature/status fields before it.
const uint8_t TU2C_STATUS_DATA_PRESET_BYTE = 8;
const uint8_t TU2C_EXTENDED_STATUS_DATA_PRESET_BYTE = 11;

const uint8_t COMMAND_MODE_READ = 0x08;
const uint8_t COMMAND_MODE_WRITE = 0x80;

const uint8_t COMMAND_SET_TEMP = 0b00001000;
const uint8_t COMMAND_SET_FAN = 0b00010000;

const uint8_t COMMAND_MODE_FLAGS_TEMP = 0b00001000;
const uint8_t COMMAND_MODE_FLAGS_FAN = 0b00010000;

const uint8_t OPCODE2_READ_STATUS = 0x81;
const uint8_t OPCODE2_READ_ALIVE = 0x8A;
const uint8_t OPCODE2_PARAM_ACK = 0xA1;
const uint8_t OPCODE2_READ_MODE = 0x86;
const uint8_t OPCODE2_PING_PONG = 0x0C;
const uint8_t OPCODE2_SET_POWER = 0x41;
const uint8_t OPCODE2_SET_MODE = 0x42;
const uint8_t OPCODE2_SET_TEMP_WITH_FAN = 0x4C;
const uint8_t OPCODE2_SET_VENT = 0x52;
const uint8_t OPCODE2_SAVE = 0x54;
const uint8_t OPCODE2_SENSOR_QUERY = 0x80;
const uint8_t OPCODE2_SENSOR_ROOM_TEMP = 0x81;

const uint8_t TEMPERATURE_DATA_MASK = 0xFF; // Changed from 0b11111110 to keep the .5 degrees precision
const float TEMPERATURE_CONVERSION_RATIO = 2.0;
const float TEMPERATURE_CONVERSION_OFFSET = 35.0;

const uint8_t EMPTY_DATA = 0x00;

const uint8_t POWER_ON = 0x01;
const uint8_t POWER_OFF = 0x00;

const uint8_t TU2C_PRESET_NORMAL = 0x00;
const uint8_t TU2C_PRESET_HI_POWER = 0x01;
const uint8_t TU2C_PRESET_ECO = 0x03;
const uint8_t TU2C_PRESET_QUIET = 0x10;

const uint8_t MODE_MASK = 0x07;
const uint8_t MODE_HEAT = 0x01;
const uint8_t MODE_COOL = 0x02;
const uint8_t MODE_FAN_ONLY = 0x03;
const uint8_t MODE_DRY = 0x04;
const uint8_t MODE_AUTO = 0x05;

const uint8_t FAN_PEED_AUTO = 0x02;
const uint8_t FAN_PEED_LOW = 0x05;
const uint8_t FAN_PEED_MED = 0x04;
const uint8_t FAN_PEED_HIGH = 0x03;

const uint8_t SET_PARAMETER_PAYLOAD_HEADER_SIZE = 2;

const uint8_t DATA_FRAME_MAX_SIZE = 128;
const uint8_t DATA_MAX_SIZE = DATA_FRAME_MAX_SIZE - 4;  // exclude crc
const uint8_t DATA_MIN_SIZE = 2;

const uint8_t DATA_OFFSET_FROM_START = 4;

const uint8_t DATA_FRAME_SOURCE = 0;
const uint8_t DATA_FRAME_DEST = 1;
const uint8_t DATA_FRAME_OPCODE1 = 2;
const uint8_t DATA_FRAME_DATA_LENGTH = 3;
const uint8_t DATA_FRAME_READWRITE_FLAGS = 5;
const uint8_t DATA_FRAME_OPCODE2 = 2;

// Sensor addresses for central unit
constexpr uint8_t SENSOR_ID_CURRENT = 0x6A;  // Electrical current x10
constexpr float CURRENT_SCALE = 0.1f;        // 123 -> 12.3 A
const uint8_t SENSOR_ADDRESS_OUT_TEMP = 0x02;   // Outdoor temperature sensor
const uint8_t SENSOR_ADDRESS_IN_TEMP = 0x03;    // Indoor temperature sensor

// adds all the sensors configured in yaml to the component
struct PolledSensor {
  uint8_t id;                     // sensor ID (address) for 0x17 query
  float scale;                    // scale factor to apply to value
  uint32_t interval_ms;           // polling interval
  sensor::Sensor *sensor;         // target sensor to publish into
};

// CRC-16/MCRF4XX: poly 0x8408 (reflected 0x1021), init 0xFFFF, no final XOR.
// Used by A0/Estia frames and by the trailer of HM frames, both over the
// complete frame including the A0:00 prefix. Pass a previous result as `crc`
// to continue over non-contiguous data.
inline uint16_t crc16_mcrf4xx(const uint8_t *data, size_t len, uint16_t crc = 0xFFFF) {
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 1)
        crc = (crc >> 1) ^ 0x8408;
      else
        crc >>= 1;
    }
  }
  return crc;
}


struct DataFrame {
  union {
    uint8_t raw[DATA_FRAME_MAX_SIZE];
    struct {
      uint8_t source;
      uint8_t dest;
      uint8_t opcode1;
      uint8_t data_length;
      uint8_t data[DATA_MAX_SIZE];
    };
  };

  /**
   * Get size of the raw data (needs data_length set).
   * Returns 0 if not present.
   */
  size_t size() const {
    if (tu2c_) {
      // TU2C/first-generation Estia frames store their wrapped length in raw[0].
      // raw[3] is a protocol byte (for first-generation Estia this is commonly
      // 0xE0), so do not use the data_length union member because it aliases
      // raw[3] and would corrupt the frame.
      if (raw[0] <= 3 || raw[0] > DATA_FRAME_MAX_SIZE + 3)
        return 0;

      return raw[0] - 3;
    }

    if (!validate_bounds())
      return 0;

    return DATA_OFFSET_FROM_START + data_length + 1;  // 1 for CRC byte end the end
  }

  /**
   * Check if data frame looks good size wise
   */
  bool validate_bounds() const { return data_length >= DATA_MIN_SIZE && data_length <= DATA_MAX_SIZE; }

  /**
   * Check if CRC in data matches calcualted CRC.
   */
  bool validate_crc() const {
    if (!validate_bounds())
      return false;

    return crc() == calculate_crc();
  }

  /**
   * Get CRC byte at the end of the data.
   * Returns 0 if not yet available
   */
  uint8_t crc() const {
    if (!validate_bounds())
      return 0;

    return raw[size() - 1];
  }

  void set_tu2c(bool tu2c) { tu2c_ = tu2c; }
  bool is_tu2c() const { return tu2c_; }

  void set_estia(bool estia) { estia_ = estia; }
  bool is_estia() const { return estia_; }
  void set_estia_len(uint8_t len) { estia_len_ = len; }
  uint8_t estia_len() const { return estia_len_; }

  // HM A0:00-wrapped frames end in a CRC-16/MCRF4XX trailer that the reader
  // checks before canonicalisation removes the wrapper. Keep the result here,
  // outside the union, so receive_data_frame() can reject a mismatch.
  void set_hm_crc16(uint16_t received, uint16_t calculated) {
    hm_crc16_checked_ = true;
    hm_crc16_received_ = received;
    hm_crc16_calculated_ = calculated;
  }
  void clear_hm_crc16() { hm_crc16_checked_ = false; }
  bool hm_crc16_checked() const { return hm_crc16_checked_; }
  uint16_t hm_crc16_received() const { return hm_crc16_received_; }
  uint16_t hm_crc16_calculated() const { return hm_crc16_calculated_; }
  bool validate_hm_crc16() const { return hm_crc16_checked_ && hm_crc16_received_ == hm_crc16_calculated_; }

  // Estia A0-protocol: raw[] stores bytes AFTER the A0:00 prefix
  // raw[0]=Type, raw[1]=Len(LL), raw[2]=0x00, raw[3:4]=Src, raw[5:6]=Dst, raw[7:8]=DataType, ..., CRC16
  // Bytes in raw[] = LL + 4 (type + len + 0x00 + src/dst/dtype header + payload + CRC)
  size_t estia_size() const {
    if (!estia_ || estia_len_ < 4) return 0;
    return estia_len_ + 4;  // TT + LL + LL_payload + CRC(2)
  }

  uint16_t estia_crc_received() const {
    size_t s = estia_size();
    if (s < 6) return 0;
    return (raw[s - 2] << 8) | raw[s - 1];
  }

  uint16_t calculate_estia_crc() const {
    size_t s = estia_size();
    if (s < 6) return 0;

    // A0:00 prefix is NOT stored in raw[] but IS part of the CRC
    static const uint8_t PREFIX[] = {0xA0, 0x00};
    // Then the frame data (excluding the 2-byte CRC at the end)
    return crc16_mcrf4xx(raw, s - 2, crc16_mcrf4xx(PREFIX, sizeof(PREFIX)));
  }

  bool validate_estia_crc() const {
    return estia_crc_received() == calculate_estia_crc();
  }

  /**
   * Calculates CRC on the current data by creating an XOR sum
   */
  uint8_t calculate_crc() const {
    if (!validate_bounds())
      return 0;

    uint8_t result = 0;
    size_t len = size() - 1;  // exclude CRC byte and the end
    for (size_t i = 0; i < len; i++) {
      result ^= raw[i];
    }
    return result;
  }

  void reset() {
    for (size_t i = 0; i < DATA_FRAME_MAX_SIZE; i++) {
      raw[i] = 0;
    }
  }

  std::vector<uint8_t> get_data() const { return std::vector<uint8_t>(raw, raw + size()); }

 private:
  bool tu2c_{false};
  bool estia_{false};
  uint8_t estia_len_{0};  // LL byte from A0-protocol (not in union, won't be clobbered)
  bool hm_crc16_checked_{false};
  uint16_t hm_crc16_received_{0};
  uint16_t hm_crc16_calculated_{0};
};

enum class FrameFormat : uint8_t {
  NORMAL = 0,
  TU2C = 1,
  A0 = 2,
  HM = 3,
  ESTIA = 4,
};
constexpr FrameFormat NORMAL = FrameFormat::NORMAL;
constexpr FrameFormat TU2C = FrameFormat::TU2C;
constexpr FrameFormat A0 = FrameFormat::A0;
constexpr FrameFormat HM = FrameFormat::HM;
constexpr FrameFormat ESTIA = FrameFormat::ESTIA;

struct DataFrameReader {
  // Reads a data frame byte by byte, accumulating bytes until a complete frame is received
  // Returns true when a complete frame is received, false otherwise
  // The frame is stored in the `frame` member variable
  DataFrame frame;

  bool crc_valid{false};
  bool complete{false};
  uint8_t  data_index_{0};
  uint16_t expected_total_{0};  // header(4) + payload(len) + crc(1)
  bool tu2c_{false};
  uint8_t prefix_match_{0};
  bool tu2c_len_pending_{false};
  uint16_t tu2c_expected_total_{0};  // total bytes after length byte
  uint16_t tu2c_bytes_seen_{0};
  bool filter_frames_{true};
  bool allow_same_source_dest_{false};
  FrameFormat frame_format_{FrameFormat::NORMAL};
  bool estia_{false};
  uint16_t estia_expected_total_{0};
  struct NormalRestartCandidate {
    uint8_t marker_index{0};
    std::array<uint8_t, 3> header{{0, 0, 0}};
    std::array<uint8_t, 4> follow{{0, 0, 0, 0}};
    uint8_t follow_count{0};
  };
  static const uint8_t NORMAL_RESTART_CANDIDATE_MAX = 4;
  std::array<NormalRestartCandidate, NORMAL_RESTART_CANDIDATE_MAX> normal_restart_candidates_{};
  uint8_t normal_restart_candidate_count_{0};
  std::array<uint8_t, 4> normal_restart_lookahead_{{0, 0, 0, 0}};
  uint8_t normal_restart_lookahead_count_{0};
  std::array<uint8_t, DATA_FRAME_MAX_SIZE> normal_replay_{{0}};
  uint8_t normal_replay_count_{0};
  uint32_t estia_last_byte_ms_{0};
  static const uint32_t ESTIA_BYTE_TIMEOUT_MS = 20;  // inter-byte timeout: ~4 byte-times at 2400 baud
  uint32_t reset_count_{0};

  // Clear reader state. Successful frame completion and configuration changes
  // pass false so only recovery/error resets contribute to the diagnostic rate.
  void reset(bool count_as_error) {
    if (count_as_error) count_reset();
    reset_frame_state_();
    tu2c_      = false;
    prefix_match_ = 0;
    tu2c_len_pending_ = false;
    tu2c_expected_total_ = 0;
    tu2c_bytes_seen_ = 0;
    estia_ = false;
    estia_expected_total_ = 0;
    reset_normal_restart_state_();
    normal_replay_count_ = 0;
  }

  bool put(uint8_t byte) {
    if (normal_replay_count_ == 0) {
      return put_byte_(byte);
    }

    enqueue_normal_replay_(byte);
    while (normal_replay_count_ > 0) {
      const uint8_t replay_byte = normal_replay_[0];
      for (uint8_t i = 1; i < normal_replay_count_; i++) {
        normal_replay_[i - 1] = normal_replay_[i];
      }
      normal_replay_count_--;
      if (put_byte_(replay_byte)) {
        return true;
      }
    }
    return false;
  }

  bool put_byte_(uint8_t byte) {
    const bool use_estia = frame_format_ == FrameFormat::A0;

    // ── Estia A0-protocol: prefix A0:00, then Type:Len:...:CRC16 ──
    if (use_estia) {
      // Timeout: if collecting a frame takes too long, a byte was lost — resync
      if (estia_ && (millis() - estia_last_byte_ms_) > ESTIA_BYTE_TIMEOUT_MS) {
        ESP_LOGV("READER", "Estia inter-byte timeout after %ums gap (%u/%u bytes); resync",
                 (unsigned)(millis() - estia_last_byte_ms_), data_index_, estia_expected_total_);
        reset(true);
        // Don't return — process this byte as potential new frame start below
      }
      // Wait for A0 prefix
      if (!estia_ && prefix_match_ == 0) {
        if (byte == 0xA0) {
          prefix_match_ = 1;
        }
        return false;
      }
      // Wait for 0x00 after A0
      if (!estia_ && prefix_match_ == 1) {
        if (byte == 0x00) {
          estia_ = true;
          prefix_match_ = 0;
          reset_frame_state_();
          frame.set_estia(true);
          data_index_ = 0;
          estia_expected_total_ = 0;
          estia_last_byte_ms_ = millis();
          return false;
        }
        prefix_match_ = 0;
        return false;
      }
      // Reading frame bytes (after A0:00 prefix)
      if (estia_) {
        estia_last_byte_ms_ = millis();  // update inter-byte timer
        if (data_index_ < DATA_FRAME_MAX_SIZE) {
          frame.raw[data_index_] = byte;
        } else {
          ESP_LOGV("READER", "Estia frame buffer overflow; resetting");
          reset(true);
          return false;
        }

        // Byte 1 = LL (length). After A0:00 prefix, frame = LL + 4 bytes
        if (data_index_ == 1) {
          estia_expected_total_ = byte + 4;
          frame.set_estia_len(byte);  // store outside union so raw[3] won't clobber it
          if (estia_expected_total_ < 6 || estia_expected_total_ > DATA_FRAME_MAX_SIZE) {
            ESP_LOGV("READER", "Invalid Estia length 0x%02X; resetting", byte);
            reset(true);
            return false;
          }
        }

        data_index_++;

        // Check if frame complete
        if (estia_expected_total_ > 0 && data_index_ >= estia_expected_total_) {
          crc_valid = frame.validate_estia_crc();
          complete = true;
          data_index_ = 0;
          estia_ = false;
          estia_expected_total_ = 0;
          return true;
        }
      }
      return false;
    }

    const bool use_tu2c = frame_format_ == FrameFormat::TU2C || frame_format_ == FrameFormat::ESTIA;
    if (data_index_ == 0 && use_tu2c && !tu2c_) {
      if (prefix_match_ == 1) {
        if (byte == 0xF0) {
          tu2c_ = true;
          prefix_match_ = 0;
          reset_frame_state_();
          frame.set_tu2c(true);
          tu2c_len_pending_ = true;
          return false;
        } else {
        ESP_LOGVV("READER", "Ignoring second byte != F0, resetting");
        }
        prefix_match_ = 0;
        return false;
      }
      if (byte == 0xF0) {
        prefix_match_ = 1;
      } else {
      ESP_LOGVV("READER", "Ignoring first byte != F0, resetting");
      }
      return false;
    }
    if (!use_tu2c) {
      tu2c_ = false;
      prefix_match_ = 0;
    }

    uint8_t current_byte = byte;
    if (use_tu2c && tu2c_) {
      if (tu2c_len_pending_) {
        ESP_LOGV("READER", "Receiving TU2C frame...");
        // TU2C frames: third byte is the length, and it includes the 3 wrapping bytes.
        // The total length includes the two 0xF0 prefix bytes, the length byte itself,
        // and the trailing 0xA0. We therefore expect (len - 3) bytes after consuming
        // the length byte here, with the final one being 0xA0.
        tu2c_expected_total_ = current_byte > 3 ? current_byte - 3 : 0;
        tu2c_bytes_seen_ = 0;
        tu2c_len_pending_ = false;
        if (tu2c_expected_total_ < 1 || (tu2c_expected_total_ - 1) > DATA_FRAME_MAX_SIZE) {
          ESP_LOGV("READER", "Invalid TU2C length 0x%02X; resetting reader", current_byte);
          reset(true);
          return false;
        }
        frame.raw[data_index_] = current_byte;
        data_index_++;
        return false;
      }

      tu2c_bytes_seen_++;

      if (tu2c_expected_total_ > 0 && tu2c_bytes_seen_ == tu2c_expected_total_) {
        if (current_byte != 0xA0) {
          ESP_LOGV("READER", "TU2C frame ended without 0xA0 (seen=%u expected=%u); resetting",
                   tu2c_bytes_seen_, tu2c_expected_total_);
          reset(true);
          return false;
        }
        // Do not assign frame.data_length for TU2C/first-generation Estia frames:
        // data_length is unioned with raw[3], which is an on-wire protocol byte.
        // The frame size is derived from raw[0] by DataFrame::size().
        crc_valid = false;
        complete  = true;

        data_index_     = 0;
        expected_total_ = 0;
        tu2c_        = false;
        tu2c_expected_total_ = 0;
        tu2c_bytes_seen_ = 0;

        return true;
      }

      if (tu2c_expected_total_ > 0 && tu2c_bytes_seen_ > tu2c_expected_total_) {
        ESP_LOGV("READER", "TU2C frame exceeded expected length; resetting");
        reset(true);
        return false;
      }
    }

    // Optionally filter obvious invalid source values at frame start.
    if (!use_tu2c && data_index_ == 0 && filter_frames_ && current_byte > 0xA0) {
      ESP_LOGV("READER", "Ignoring packet with out-of-range source: 0x%02X", current_byte);
      reset(true);
      return false;
    }
    if (frame_format_ == FrameFormat::NORMAL && handle_normal_restart_candidates_(current_byte)) {
      return complete;
    }

    // In classic TCC-Link, some units restart a frame in-place and mark the
    // abandoned frame by sending 0x00 from the 5th byte onward. A 0x00 can
    // also be valid payload or CRC data, so only treat it as a candidate when
    // the four-byte proof still fits inside this frame. Otherwise a legitimate
    // late-frame 0x00 (common in 0x1A sensor values/CRC bytes) would defer
    // completion until the next packet and then be reset as a timeout.
    const bool normal_restart_candidate = frame_format_ == FrameFormat::NORMAL && data_index_ >= 4 &&
                                          expected_total_ > 0 && (data_index_ + 4) < expected_total_ &&
                                          current_byte == 0x00;
    const bool normal_restart_lookahead_byte = frame_format_ == FrameFormat::NORMAL &&
                                               normal_restart_candidate_count_ > 0 && expected_total_ > 0 &&
                                               data_index_ >= expected_total_;

    // Store byte
    if (normal_restart_lookahead_byte) {
      enqueue_normal_restart_lookahead_(current_byte);
    } else {
      frame.raw[data_index_] = current_byte;
    }
    if (normal_restart_candidate) {
      add_normal_restart_candidate_();
    }

    if (!use_tu2c && data_index_ == 1) {
      // Reject equal-address header candidates, but retain the second byte:
      // it may be the source of a valid frame after a stray leading byte.
      if (!allow_same_source_dest_ && frame.raw[0] == frame.raw[1]) {
          ESP_LOGV("READER", "Rejecting header candidate %02X:%02X (source == dest); retaining possible source",
                   frame.raw[0], frame.raw[1]);
          const uint8_t candidate_source = frame.raw[1];
          reset(true);
          frame.raw[0] = candidate_source;
          data_index_ = 1;
          return false;
      }
    }

    // When the length byte arrives (raw[3]), compute the expected total size
    if (!use_tu2c && data_index_ == 3) {
      frame.data_length = frame.raw[3];  // keep DataFrame fields in sync
      if (!frame.validate_bounds()) {    // early length sanity check
        ESP_LOGV("READER", "Invalid length 0x%02X; resetting reader", frame.data_length);
        // Resync
        reset(true);
        return false;
      }
      // 4 + len + crc; A0:00-wrapped HM frames end in a 2-byte CRC-16.
      expected_total_ = DATA_OFFSET_FROM_START + frame.data_length + (is_hm_wrapped_frame_() ? 2 : 1);
    }

    if (!normal_restart_lookahead_byte) {
      data_index_++;
    }

    if (frame_format_ == FrameFormat::NORMAL && normal_restart_candidate_count_ == 0 && expected_total_ > 0 &&
        data_index_ >= expected_total_) {
      replay_normal_restart_lookahead_();
    }

    // If we know how many bytes we expect, finish only when we have them all
    if (expected_total_ > 0 && data_index_ >= expected_total_ && normal_restart_candidate_count_ == 0) {
      if (!use_tu2c) {
        // We have the whole frame (header + payload + CRC).
        //
        // HM dialect: master broadcasts and remote→master frames arrive
        // with an A0:00 sync delimiter and a 6-byte interlude that
        // embeds the real source/dest at wire offsets 6 and 8. Canonicalise
        // in place so the rest of the pipeline sees the classic layout
        // `src dst opcode len mode opcode2 payload ... crc`. HM buses also
        // carry classic frames (no A0:00 prefix), which are passed through
        // unchanged.
        //
        // HM splits the classic mode byte in two: the source mode at wire
        // offset 5 and the destination mode at offset 7, combined as
        // (src_mode << 4) | dst_mode. The 6-byte wrapper (wire offsets
        // 4..9) is replaced by that one byte, so LEN shrinks by 5 and the
        // payload lands at the same data[] offsets as in classic TCC-Link.
        //
        // Wrapped frames end in a CRC-16/MCRF4XX (high byte first) over
        // the whole wire frame including A0:00, so validate it before the
        // wrapper is removed.
        frame.clear_hm_crc16();
        if (is_hm_wrapped_frame_()) {
          const uint16_t crc_offset = expected_total_ - 2;
          frame.set_hm_crc16((frame.raw[crc_offset] << 8) | frame.raw[crc_offset + 1],
                             crc16_mcrf4xx(frame.raw, crc_offset));
          crc_valid = frame.validate_hm_crc16();
          if (frame.data_length >= 7) {
            DataFrameReader::canonicalize_hm_frame(&frame, expected_total_);
          }
        } else {
          crc_valid = frame.validate_crc();
        }
        complete  = true;

        // Prepare reader for the next frame
        data_index_     = 0;
        expected_total_ = 0;

        return true;
      }
    }

    // Guard against runaway input
    if (data_index_ == DATA_FRAME_MAX_SIZE) {
      ESP_LOGW("READER", "Went over buffer; resetting");
      reset(true);
    }

    return false;
  }


  static bool canonicalize_hm_frame(DataFrame *hm_frame, uint16_t total) {
    if (hm_frame == nullptr || total < 12 || hm_frame->raw[0] != 0xA0 || hm_frame->raw[1] != 0x00 ||
        hm_frame->data_length < 7) {
      return false;
    }
    const uint8_t new_src = hm_frame->raw[6];
    const uint8_t new_dst = hm_frame->raw[8];
    const uint8_t new_data_length = hm_frame->data_length - 5;
    const uint8_t mode = static_cast<uint8_t>((hm_frame->raw[5] << 4) | hm_frame->raw[7]);
    const uint8_t opcode2 = hm_frame->raw[10];
    const uint8_t tail_len = hm_frame->data_length - 7;
    for (uint8_t i = 0; i < tail_len; i++) {
      hm_frame->raw[DATA_OFFSET_FROM_START + 2 + i] = hm_frame->raw[11 + i];
    }
    hm_frame->raw[DATA_OFFSET_FROM_START + 0] = mode;
    hm_frame->raw[DATA_OFFSET_FROM_START + 1] = opcode2;
    hm_frame->raw[0] = new_src;
    hm_frame->raw[1] = new_dst;
    hm_frame->raw[3] = new_data_length;
    hm_frame->data_length = new_data_length;
    // The wire trailer does not cover the canonical bytes (the HM reader
    // validates it beforehand), so store the classic XOR checksum to keep
    // the canonical frame self-consistent.
    hm_frame->raw[DATA_OFFSET_FROM_START + new_data_length] = hm_frame->calculate_crc();
    return true;
  }

  void set_filter_frames(bool filter_frames) { filter_frames_ = filter_frames; }
  bool filter_frames() const { return filter_frames_; }
  void set_allow_same_source_dest(bool allow_same) { allow_same_source_dest_ = allow_same; }
  void set_frame_format(FrameFormat format) {
    frame_format_ = format;
    reset(false);
  }
  FrameFormat frame_format() const { return frame_format_; }
  void count_reset() { reset_count_++; }
  uint32_t consume_reset_count() {
    const uint32_t count = reset_count_;
    reset_count_ = 0;
    return count;
  }

private:
  // Valid once the first two bytes are buffered.
  bool is_hm_wrapped_frame_() const {
    return frame_format_ == FrameFormat::HM && frame.raw[0] == 0xA0 && frame.raw[1] == 0x00;
  }

  void reset_normal_restart_state_() {
    for (auto &candidate : normal_restart_candidates_) {
      candidate.marker_index = 0;
      candidate.header = {{0, 0, 0}};
      candidate.follow = {{0, 0, 0, 0}};
      candidate.follow_count = 0;
    }
    normal_restart_candidate_count_ = 0;
    normal_restart_lookahead_ = {{0, 0, 0, 0}};
    normal_restart_lookahead_count_ = 0;
  }

  void enqueue_normal_replay_(uint8_t byte) {
    if (normal_replay_count_ >= normal_replay_.size()) {
      ESP_LOGW("READER", "Normal replay buffer overflow; dropping byte 0x%02X", byte);
      return;
    }
    normal_replay_[normal_replay_count_++] = byte;
  }

  void enqueue_normal_restart_lookahead_(uint8_t byte) {
    if (normal_restart_lookahead_count_ >= normal_restart_lookahead_.size()) {
      ESP_LOGW("READER", "Normal restart lookahead overflow; dropping byte 0x%02X", byte);
      return;
    }
    normal_restart_lookahead_[normal_restart_lookahead_count_++] = byte;
  }

  void replay_normal_restart_lookahead_() {
    for (uint8_t i = 0; i < normal_restart_lookahead_count_; i++) {
      enqueue_normal_replay_(normal_restart_lookahead_[i]);
    }
    normal_restart_lookahead_count_ = 0;
  }

  void remove_normal_restart_candidate_(uint8_t index) {
    if (index >= normal_restart_candidate_count_) {
      return;
    }
    for (uint8_t i = index + 1; i < normal_restart_candidate_count_; i++) {
      normal_restart_candidates_[i - 1] = normal_restart_candidates_[i];
    }
    normal_restart_candidate_count_--;
    normal_restart_candidates_[normal_restart_candidate_count_] = NormalRestartCandidate{};
  }

  void add_normal_restart_candidate_() {
    if (normal_restart_candidate_count_ >= normal_restart_candidates_.size()) {
      ESP_LOGW("READER", "Too many overlapping normal restart candidates; dropping marker at byte %u",
               static_cast<unsigned>(data_index_ + 1));
      return;
    }
    auto &candidate = normal_restart_candidates_[normal_restart_candidate_count_++];
    candidate.marker_index = data_index_;
    candidate.header[0] = frame.raw[0];
    candidate.header[1] = frame.raw[1];
    candidate.header[2] = frame.raw[2];
    candidate.follow = {{0, 0, 0, 0}};
    candidate.follow_count = 0;
  }

  bool handle_normal_restart_candidates_(uint8_t current_byte) {
    for (uint8_t i = 0; i < normal_restart_candidate_count_;) {
      auto &candidate = normal_restart_candidates_[i];
      candidate.follow[candidate.follow_count++] = current_byte;
      if (candidate.follow_count < candidate.follow.size()) {
        i++;
        continue;
      }

      const bool confirmed_restart = candidate.follow[0] == candidate.header[0] &&
                                     candidate.follow[1] == candidate.header[1] &&
                                     candidate.follow[2] == candidate.header[2];
      if (confirmed_restart) {
        ESP_LOGV("READER", "Normal TCC-Link frame restart marker at byte %u confirmed by header %02X:%02X:%02X",
                 static_cast<unsigned>(candidate.marker_index + 1), candidate.header[0], candidate.header[1],
                 candidate.header[2]);
        const std::array<uint8_t, 4> restarted_header = candidate.follow;
        reset_frame_state_();
        frame.raw[0] = restarted_header[0];
        frame.raw[1] = restarted_header[1];
        frame.raw[2] = restarted_header[2];
        frame.raw[3] = restarted_header[3];
        frame.data_length = restarted_header[3];
        data_index_ = 4;
        if (!frame.validate_bounds()) {
          ESP_LOGV("READER", "Invalid restarted frame length 0x%02X; resetting reader", frame.data_length);
          reset(true);
        } else {
          expected_total_ = DATA_OFFSET_FROM_START + frame.data_length + 1;
        }
        return true;
      }

      remove_normal_restart_candidate_(i);
    }

    return false;
  }

  void reset_frame_state_() {
    frame.reset();
    frame.set_tu2c(false);
    frame.set_estia(false);
    frame.clear_hm_crc16();
    crc_valid       = false;
    complete        = false;
    data_index_     = 0;
    expected_total_ = 0;
    tu2c_len_pending_ = false;
    tu2c_expected_total_ = 0;
    tu2c_bytes_seen_ = 0;
    reset_normal_restart_state_();
  }
};

struct TccState {
  uint8_t mode;
  uint8_t fan;
  bool fan_half{false};
  uint8_t vent;
  float room_temp = NAN;
  float target_temp = NAN;
  uint8_t power;
  uint8_t preset = TU2C_PRESET_NORMAL;
  uint8_t cooling;
  uint8_t heating;
  uint8_t preheating;
  bool filter_alert = false;


  TccState(){};

  TccState(const struct TccState *src) {
    mode = src->mode;
    fan = src->fan;
    fan_half = src->fan_half;
    vent = src->vent;
    room_temp = src->room_temp;
    target_temp = src->target_temp;
    power = src->power;
    preset = src->preset;
    cooling = src->cooling;
    heating = src->heating;
    preheating = src->preheating;
    filter_alert = src->filter_alert;
  };
};

class ToshibaAbClimate : public Component, public uart::UARTDevice, public climate::Climate {
 public:
  ToshibaAbClimate();

  void set_wall_mounted_louvre_select(ToshibaAbWallMountedLouvreSelect *louvre) {
    wall_mounted_louvre_select_ = louvre;
  }
  bool control_wall_mounted_louvre(uint8_t position);
  void decode_wall_mounted_louvre_(const DataFrame *frame);

  void dump_config() override;
  void setup() override;
  void loop() override;

  uint8_t master_address_ = TOSHIBA_MASTER_DEFAULT;
  bool master_address_confirmed_{false};
  uint8_t remote_address_{TOSHIBA_REMOTE_DEFAULT};
  bool remote_address_auto_{true};
  std::bitset<256> occupied_remote_addresses_;
  bool remote_address_available_{true};
  bool master_address_auto_{true};
  uint8_t tu2c_master_address_{TOSHIBA_TU2C_MASTER_DEFAULT};
  bool filter_frames_{true};
  void set_master_address(uint8_t address);
  void set_remote_address(uint8_t address) {
    remote_address_ = std::min(address, static_cast<uint8_t>(TOSHIBA_ESTIA_REMOTE_MAX));
    // A0 represents the same YAML remote address as a two-byte address with
    // a zero mode byte (for example 0x40 becomes 0x0040).
    estia_source_address_ = remote_address_;
    remote_address_auto_ = false;
    remote_address_available_ = true;
  }
  bool get_master_address_auto() const { return master_address_auto_; }
  void set_filter_frames(bool filter_frames) {
    filter_frames_ = filter_frames;
    data_reader.set_filter_frames(filter_frames);
  }
  bool get_filter_frames() const { return filter_frames_; }
  void set_packet_min_wait(uint32_t millis) { packet_min_wait_millis_ = millis; }
  void set_command_mode_read(uint8_t value) { command_mode_read_ = value; }
  void set_command_mode_write(uint8_t value) { command_mode_write_ = value; }
  void set_filter_alert_sensor(binary_sensor::BinarySensor *sensor) { filter_alert_sensor_ = sensor; }
  void set_outdoor_temp_sensor(sensor::Sensor *sensor) { outdoor_temp_sensor_ = sensor; }
  void set_dhw_setpoint_sensor(sensor::Sensor *sensor) { dhw_setpoint_sensor_ = sensor; }
  void set_zone1_setpoint_sensor(sensor::Sensor *sensor) { zone1_setpoint_sensor_ = sensor; }
  void set_zone2_setpoint_sensor(sensor::Sensor *sensor) { zone2_setpoint_sensor_ = sensor; }
  void set_temp1_sensor(sensor::Sensor *sensor) { temp1_sensor_ = sensor; }
  void set_temp2_sensor(sensor::Sensor *sensor) { temp2_sensor_ = sensor; }
  void set_temp3_sensor(sensor::Sensor *sensor) { temp3_sensor_ = sensor; }
  void set_temp4_sensor(sensor::Sensor *sensor) { temp4_sensor_ = sensor; }
  void set_temp5_sensor(sensor::Sensor *sensor) { temp5_sensor_ = sensor; }
  void set_temp6_sensor(sensor::Sensor *sensor) { temp6_sensor_ = sensor; }
  void set_compressor_hours_sensor(sensor::Sensor *sensor) { compressor_hours_sensor_ = sensor; }
  void set_waterpump_hours_sensor(sensor::Sensor *sensor) { waterpump_hours_sensor_ = sensor; }
  void set_backup_heater_hours_sensor(sensor::Sensor *sensor) { backup_heater_hours_sensor_ = sensor; }
  void set_suction_temperature_sensor(sensor::Sensor *sensor) { suction_temperature_sensor_ = sensor; }
  void set_outdoor_coil_temperature_sensor(sensor::Sensor *sensor) { outdoor_coil_temperature_sensor_ = sensor; }
  void set_outdoor_pipe_temperature_sensor(sensor::Sensor *sensor) { outdoor_pipe_temperature_sensor_ = sensor; }
  void set_low_pressure_sensor(sensor::Sensor *sensor) { low_pressure_sensor_ = sensor; }
  void set_water_flow_sensor(sensor::Sensor *sensor) { water_flow_sensor_ = sensor; }
  void set_compressor_frequency_sensor(sensor::Sensor *sensor) { compressor_frequency_sensor_ = sensor; }
  void set_fan_speed_sensor(sensor::Sensor *sensor) { fan_speed_sensor_ = sensor; }
  void set_mixing_valve_position_sensor(sensor::Sensor *sensor) { mixing_valve_position_sensor_ = sensor; }
  void set_waterpump_duty_sensor(sensor::Sensor *sensor) { waterpump_duty_sensor_ = sensor; }
  void set_dhw_compressor_hours_sensor(sensor::Sensor *sensor) { dhw_compressor_hours_sensor_ = sensor; }
  void set_demand_sensor(sensor::Sensor *sensor) { demand_sensor_ = sensor; }
  void set_zone1_water_temp_sensor(sensor::Sensor *sensor) { zone1_water_temp_sensor_ = sensor; }
  void set_zone1_target_temperature_sensor(sensor::Sensor *sensor) { zone1_target_temperature_sensor_ = sensor; }
  void set_dhw_current_temp_sensor(sensor::Sensor *sensor) { dhw_current_temp_sensor_ = sensor; }
  void set_compressor_discharge_temp_sensor(sensor::Sensor *sensor) { compressor_discharge_temp_sensor_ = sensor; }
  void set_condenser_temp_sensor(sensor::Sensor *sensor) { condenser_temp_sensor_ = sensor; }
  void set_water_inlet_temp_sensor(sensor::Sensor *sensor) { water_inlet_temp_sensor_ = sensor; }
  void set_water_outlet_temp_sensor(sensor::Sensor *sensor) { water_outlet_temp_sensor_ = sensor; }
  void set_water_heater_outlet_temp_sensor(sensor::Sensor *sensor) { water_heater_outlet_temp_sensor_ = sensor; }
  void set_zone2_water_temp_sensor(sensor::Sensor *sensor) { zone2_water_temp_sensor_ = sensor; }
  bool is_estia_r32() const { return data_reader.frame_format() == FrameFormat::A0; }
  bool is_read_only() const { return read_only_; }
  void set_zone2_climate(ToshibaAbEstiaZoneClimate *zone) { zone2_climate_ = zone; }
  void control_estia_zone2(const climate::ClimateCall &call);
  void set_zone1_climate(ToshibaAbEstiaZoneClimate *zone1_climate) { zone1_climate_ = zone1_climate; }
  void set_waterpump_active_binary_sensor(binary_sensor::BinarySensor *sensor) { waterpump_active_binary_sensor_ = sensor; }
  void set_heating_cooling_compressor_active_binary_sensor(binary_sensor::BinarySensor *sensor) {
    heating_cooling_compressor_active_binary_sensor_ = sensor;
  }
  void set_dhw_compressor_active_binary_sensor(binary_sensor::BinarySensor *sensor) {
    dhw_compressor_active_binary_sensor_ = sensor;
  }
  void set_dhw_resistor_active_binary_sensor(binary_sensor::BinarySensor *sensor) {
    dhw_resistor_active_binary_sensor_ = sensor;
  }
  void set_heating_resistor_active_binary_sensor(binary_sensor::BinarySensor *sensor) {
    heating_resistor_active_binary_sensor_ = sensor;
  }
  void set_heating_external_booster_active_binary_sensor(binary_sensor::BinarySensor *sensor) {
    heating_external_booster_active_binary_sensor_ = sensor;
  }
  void set_test_mode_active_binary_sensor(binary_sensor::BinarySensor *sensor) {
    test_mode_active_binary_sensor_ = sensor;
  }
  // Retained C++ aliases for integrations using the older DHW setter names.
  void set_hotwater_pump_heating_binary_sensor(binary_sensor::BinarySensor *sensor) {
    this->set_dhw_compressor_active_binary_sensor(sensor);
  }
  void set_hotwater_resistor_heating_binary_sensor(binary_sensor::BinarySensor *sensor) {
    this->set_dhw_resistor_active_binary_sensor(sensor);
  }
  void set_frame_format(FrameFormat format) {
    this->last_master_keepalive_ms_.reset();
    data_reader.set_frame_format(format);
    frame_format_auto_ = false;
    frame_format_confirmed_ = true;
    if (remote_address_auto_) {
      remote_address_ = format == FrameFormat::TU2C ? TOSHIBA_TU2C_REMOTE_DEFAULT
                        : format == FrameFormat::ESTIA ? TOSHIBA_ESTIA_REMOTE_DEFAULT
                                                     : TOSHIBA_REMOTE_DEFAULT;
    }
    this->apply_default_master_address_for_frame_format_();
  }
  void set_frame_format_auto() {
    this->last_master_keepalive_ms_.reset();
    data_reader.set_frame_format(FrameFormat::NORMAL);
    frame_format_auto_ = true;
    frame_format_confirmed_ = false;
  }
 private:
  void apply_default_master_address_for_frame_format_() {
    if (!this->master_address_auto_ || this->master_address_confirmed_) {
      return;
    }

    switch (this->data_reader.frame_format()) {
      case FrameFormat::ESTIA:
        this->master_address_ = TOSHIBA_ESTIA_MASTER_DEFAULT;
        break;
      case FrameFormat::TU2C:
        this->master_address_ = TOSHIBA_TU2C_MASTER_DEFAULT;
        this->tu2c_master_address_ = TOSHIBA_TU2C_MASTER_DEFAULT;
        break;
      case FrameFormat::NORMAL:
      case FrameFormat::HM:
      case FrameFormat::A0:
      default:
        this->master_address_ = TOSHIBA_MASTER_DEFAULT;
        break;
    }
  }

 public:
  void set_fan_levels(uint8_t levels) { fan_levels_ = levels; }
  bool uses_five_fan_levels_() const {
    return data_reader.frame_format() == FrameFormat::TU2C && fan_levels_ == 5;
  }
  bool is_hm_variant() const { return data_reader.frame_format() == FrameFormat::HM; }
  bool is_estia_first_gen() const { return data_reader.frame_format() == FrameFormat::ESTIA; }

  // ESP8266 only: receive on the hardware UART0 using `pin` (auto-detected for
  // GPIO13, or explicitly configured for GPIO3/GPIO13) instead of ESPHome's
  // software serial. The software-serial RX ISR
  // busy-waits ~1 char time per byte and starves Wi-Fi enough to trip the
  // watchdog on busy buses; the hardware UART has a FIFO and no busy-wait. TX
  // stays on the configured uart tx_pin (software serial). No effect elsewhere.
  void set_hardware_uart_rx_pin(uint8_t pin) {
    this->hw_uart_rx_pin_ = pin;
    this->hw_uart_rx_enabled_ = true;
  }
  void set_hardware_uart_parity(uint8_t parity) { this->hw_uart_parity_ = parity; }
#ifdef USE_TOSHIBA_AB_INTERRUPTIBLE_TX
  void set_interruptible_tx_pin(InternalGPIOPin *pin) { this->interruptible_tx_pin_ = pin; }
  void set_interruptible_tx_config(EspSoftwareSerial::Config config) { this->interruptible_tx_config_ = config; }
#endif

  climate::ClimateTraits traits() override;
  void control(const climate::ClimateCall &call) override;

  void set_connected_binary_sensor(binary_sensor::BinarySensor *connected_binary_sensor) {
    connected_binary_sensor_ = connected_binary_sensor;
  }

  void set_vent_switch(switch_::Switch *vent_switch) { vent_switch_ = vent_switch; }

  void set_read_only_switch(switch_::Switch *read_only_switch) { read_only_switch_ = read_only_switch; }
  void set_zone1_switch(switch_::Switch *zone1_switch) { zone1_switch_ = zone1_switch; }
  void set_dhw_boost_switch(switch_::Switch *dhw_boost_switch) { dhw_boost_switch_ = dhw_boost_switch; }
  void set_frost_protection_switch(switch_::Switch *sw) { frost_protection_switch_ = sw; }
  void set_night_setback_switch(switch_::Switch *sw) { night_setback_switch_ = sw; }
  void set_silent_mode_switch(switch_::Switch *sw) { silent_mode_switch_ = sw; }
  void set_antibacteria_switch(switch_::Switch *antibacteria_switch) { antibacteria_switch_ = antibacteria_switch; }

  void set_failed_crcs_sensor(sensor::Sensor *failed_crcs_sensor) { this->failed_crcs_sensor_ = failed_crcs_sensor; }
  void set_noise_rate_sensor(sensor::Sensor *sensor) { this->noise_rate_sensor_ = sensor; }
  void set_crc_failures_5min_sensor(sensor::Sensor *sensor) { this->crc_failures_5min_sensor_ = sensor; }
  void set_indoor_unit_count_text_sensor(text_sensor::TextSensor *sensor) { this->indoor_unit_count_text_sensor_ = sensor; }
  void set_indoor_units_text_sensor(text_sensor::TextSensor *sensor) { this->indoor_units_text_sensor_ = sensor; }
  void set_remote_count_text_sensor(text_sensor::TextSensor *sensor) { this->remote_count_text_sensor_ = sensor; }
  void set_remote_addresses_text_sensor(text_sensor::TextSensor *sensor) { this->remote_addresses_text_sensor_ = sensor; }


  void send_command(struct DataFrame command);
  bool send_raw_frame_from_text(const std::string &frame_text);
  
  // Autonomous mode **********************************
  
  void set_autonomous(bool v) { autonomous_ = v; }
  void send_ping();
  void send_estia_a0_ping_();
  bool is_a0_controller_frame_(const std::vector<uint8_t> &raw) const;
  void send_read_block(uint8_t opcode2, uint16_t start, uint16_t length);
  void remote_announce();
  void tu2c_remote_announce();
  void tu2c_send_ping();
  void send_regular_remote_temperature_();
  void set_always_report_temperature(bool enabled) { always_report_temperature_ = enabled; }
  void set_intake_air_temperature_sensor(sensor::Sensor *sensor) { intake_air_temperature_sensor_ = sensor; }
  bool is_tu2c_registration_ack_(const DataFrame *frame) const;
  bool is_tu2c_registration_query_(const DataFrame &frame) const;
  bool is_announce_ack_frame_(const DataFrame *frame) const;
  bool is_remote_announce_frame_(const DataFrame *frame) const;
  void handle_remote_address_collision_(uint8_t address, const char *reason);
  void set_read_only(bool en);
  void set_ping_enabled(bool en) { ping_enabled_ = en; }
  void set_autoreset_errors(bool en) { autoreset_errors_ = en; }
  void set_remote_error_binary_sensor(binary_sensor::BinarySensor *sensor) { remote_error_binary_sensor_ = sensor; }
  void set_fault_code_text_sensor(text_sensor::TextSensor *sensor) { fault_code_text_sensor_ = sensor; }
  void set_fault_active_binary_sensor(binary_sensor::BinarySensor *sensor) { fault_active_binary_sensor_ = sensor; }
  void set_estia_source_address(uint16_t addr) { estia_source_address_ = addr; }
  void send_estia_setpoint(float target_temp, climate::ClimateMode mode, uint8_t zone = 1);
  void control_estia_zone1(const climate::ClimateCall &call);
  void send_estia_dhw_setpoint(float target_temp);
  // A0 heating/cooling operation switch (00:41, 23/22). This is independent
  // from the DHW switch (00:41, 2C/28), so turning Zone 1 off leaves DHW on.
  void send_estia_zone1_operation(bool on);
  void send_estia_dhw(bool on);
  void send_estia_dhw_boost(bool on);
  void send_estia_antibacteria(bool on);
  void send_estia_frost_protection(bool on);
  void send_estia_night_setback(bool on);
  void send_estia_mode(uint8_t mode_cmd);  // 0x02=heat, 0x01=cool
  void send_estia_automatik_mode(bool on);
  void send_estia_demand(uint8_t demand);  // 0-10V demand (0..15)
  void send_estia_demand_heartbeat();      // periodic 0x55 as 0x0041
  void set_demand_enabled(bool en) { demand_enabled_ = en; }
  void send_estia_data_request(uint8_t subtype);
  void send_estia_first_gen_dhw_setpoint(float target_temp);
  void send_estia_first_gen_zone1_setpoint(float target_temp,
                                         climate::ClimateMode mode = climate::CLIMATE_MODE_HEAT);
  void send_estia_first_gen_zone1_mode(climate::ClimateMode mode);
  void send_estia_first_gen_zone1(bool on);
  void send_estia_first_gen_dhw_on();
  void send_estia_first_gen_dhw_off();
  void send_estia_first_gen_dhw_boost(bool on);
  void send_estia_first_gen_antibacteria(bool on);
  void send_estia_first_gen_frost_protection(bool on);
  void send_estia_first_gen_night_setback(bool on);
  void send_estia_first_gen_silent_mode(bool on);
  void send_estia_first_gen_auto_mode(bool on);
  void send_estia_first_gen_request_data(uint8_t request_code);
  void send_estia_first_gen_ping_();
  void send_estia_first_gen_header_status_();
  // One DN read at a time. Callback receives (success, raw value); timeout is 10s
  // from transmission. False means the request was not accepted.
  using EstiaDnReadCallback = std::function<void(bool, uint8_t)>;
  bool read_estia_first_gen_dn(uint8_t code, EstiaDnReadCallback callback);
  bool write_estia_first_gen_dn(uint8_t code, uint8_t value);
  // A0/R32 service-code (DN) read/write. The read callback receives
  // (success, current, maximum, minimum) raw bytes; interpret them as signed
  // where the DN is known to use a signed range. Read and write use the ESP's
  // current A0 source and master addresses. One read is outstanding at a time;
  // the timeout is 10s from queueing. False means the request was rejected.
  //
  // Writes are serialized: the current range/limit is read first, the value is
  // checked against the intersection of the configured/manual bounds and the
  // fresh device bounds, then the write is transmitted. The ACK starts a fresh
  // readback; success is reported only when that readback matches. A write is
  // never retried after its ACK, and never published optimistically.
  using EstiaR32DnReadCallback = std::function<void(bool, uint8_t, uint8_t, uint8_t)>;
  bool read_estia_r32_dn(uint16_t code, EstiaR32DnReadCallback callback);
  bool write_estia_r32_dn(uint16_t code, int value, EstiaR32DnWriteCallback callback = {});
  bool write_estia_r32_dn(uint16_t code, int value, int configured_min, int configured_max,
                          EstiaR32DnWriteCallback callback = {});
  static bool is_estia_r32_dn_writable(uint16_t code);
  static bool is_estia_r32_dn_signed(uint16_t code);
  void set_curve_shift_select(select::Select *entity) { curve_shift_select_ = entity; }
  void set_curve_shift(int shift);
  void send_estia_tracked_(const uint8_t *frame, size_t len, uint16_t ack_dtype);
  
  // Reporting external sensor temperature to AC *************************

  std::string ext_temp_sensor_name_;

  void set_ext_temp_source(sensor::Sensor *s) { ext_temp_sensor_ = s; }
  void set_ext_temp_interval(uint32_t ms) { ext_temp_interval_ms_ = ms; }
  void set_ext_temp_enabled(bool en) { ext_temp_enabled_ = en; }
  void send_remote_temp(float temp_c);  // builds & enqueues remote-temp frame
  void set_ext_temp_sensor_name(const std::string &name) { this->ext_temp_sensor_name_ = name; }
  
  // AC sensors polling ************************************

  void set_current_sensor(sensor::Sensor *s) { current_sensor_ = s; } // Sensor for current, x10 A
  void send_sensor_query(uint8_t sensor_id); // Send sensor query for a specific sensor ID
  void add_polled_sensor(uint8_t id, float scale, uint32_t interval_ms, sensor::Sensor *sensor);

//*************************************
  bool control_vent(bool state);

  bool receive_data(const std::vector<uint8_t> data);
  bool receive_data_frame(const struct DataFrame *frame);

  void add_on_data_received_callback(std::function<void(const struct DataFrame *frame)> &&callback) {
    this->set_data_received_callback_.add(std::move(callback));
  }

 protected:
  climate::ClimateTraits traits_;

  // Hardware-UART-RX mode (see set_hardware_uart_rx_pin). Disabled by default
  // unless final validation detects the ESP8266 GPIO13 RX/software-TX case.
  bool hw_uart_rx_enabled_{false};
  uint8_t hw_uart_rx_pin_{0};
  // 0 = none, 1 = even, 2 = odd. Mirrors the ESPHome UART hub parity setting
  // so hardware-UART RX mode does not force the bus to 8E1.
  uint8_t hw_uart_parity_{0};
#ifdef USE_TOSHIBA_AB_INTERRUPTIBLE_TX
  InternalGPIOPin *interruptible_tx_pin_{nullptr};
  EspSoftwareSerial::Config interruptible_tx_config_{EspSoftwareSerial::SWSERIAL_8E1};
  EspSoftwareSerial::UART *interruptible_tx_{nullptr};
#endif
  void write_bus_frame_(const uint8_t *bytes, size_t size);

  DataFrameReader data_reader;
  TccState tcc_state;

  void process_received_data(const struct DataFrame *frame);
  void process_received_data_tu2c_(const struct DataFrame *frame);
  void process_received_data_estia_first_gen_(const DataFrame *frame);
  bool is_ack_for_pending_command_(const DataFrame *frame) const;
  bool is_tu2c_command_ack_frame_(const DataFrame *frame) const;
  bool should_track_tu2c_command_ack_(const DataFrame &frame) const;
  bool should_track_command_ack_(const DataFrame &frame) const;
  void handle_pending_command_ack_(const DataFrame *frame);
  size_t send_new_state(const struct TccState *new_state);
  void sync_from_received_state();
  void autoreset_remote_error_();
  void estia_first_gen_reset_remote_error_();
  void update_estia_dn_();
  void decode_estia_first_gen_dn_(const DataFrame *frame);
  select::Select *curve_shift_select_{nullptr};
  bool curve_shift_refresh_{true};
  uint32_t last_curve_shift_poll_ms_{0};
  bool estia_dn_pending_{false};
  bool estia_dn_sent_{false};
  uint8_t estia_dn_code_{0};
  uint8_t estia_dn_source_{0};
  uint8_t estia_dn_dest_{0};
  uint32_t estia_dn_sent_ms_{0};
  EstiaDnReadCallback estia_dn_callback_;
  bool estia_r32_dn_pending_{false};
  bool estia_r32_dn_sent_{false};
  uint16_t estia_r32_dn_code_{0};
  uint32_t estia_r32_dn_queued_ms_{0};
  std::vector<uint8_t> estia_r32_dn_request_;
  EstiaR32DnReadCallback estia_r32_dn_callback_;

  enum class EstiaR32DnWriteStage : uint8_t {
    IDLE,
    RANGE_READ,
    AWAIT_TX,
    AWAIT_ACK,
    READBACK,
  };
  struct EstiaR32DnWriteRequest {
    uint16_t code{0};
    int value{0};
    int configured_min{0};
    int configured_max{0};
    uint32_t queued_ms{0};
    EstiaR32DnWriteCallback callback;
  };
  static const uint8_t ESTIA_R32_DN_WRITE_QUEUE_MAX = 4;
  static const uint8_t ESTIA_R32_DN_WRITE_TX_ATTEMPTS = 2;
  static const uint8_t ESTIA_R32_DN_READBACK_ATTEMPTS = 2;
  static const uint32_t ESTIA_R32_DN_WRITE_ACK_TIMEOUT_MILLIS = 3000;
  static const uint32_t ESTIA_R32_DN_WRITE_QUEUE_TIMEOUT_MILLIS = 45000;
  static const EstiaR32DnSpec *estia_r32_dn_spec_(uint16_t code);
  bool is_estia_r32_dn_request_(const std::vector<uint8_t> &raw) const;
  bool has_recent_estia_r32_raw_dn_tx_() const;
  bool begin_estia_r32_dn_read_(uint16_t code, EstiaR32DnReadCallback callback);
  EstiaR32DnReadCallback take_estia_r32_dn_read_();
  bool write_estia_r32_dn_impl_(uint16_t code, int value, int configured_min, int configured_max,
                                EstiaR32DnWriteCallback callback);
  void start_next_estia_r32_dn_write_();
  void handle_estia_r32_dn_range_read_(bool success, uint8_t current, uint8_t maximum, uint8_t minimum);
  void handle_estia_r32_dn_write_ack_();
  void start_estia_r32_dn_readback_();
  void handle_estia_r32_dn_readback_(bool success, uint8_t current);
  void finish_estia_r32_dn_write_(EstiaR32DnWriteResult result, uint8_t raw_value, bool has_raw_value);
  void cancel_estia_r32_dn_transaction_(const char *reason);
  void send_estia_r32_dn_write_frame_();
  optional<uint32_t> estia_r32_last_raw_dn_tx_ms_;
  EstiaR32DnWriteStage estia_r32_dn_write_stage_{EstiaR32DnWriteStage::IDLE};
  std::vector<EstiaR32DnWriteRequest> estia_r32_dn_write_queue_;
  EstiaR32DnWriteCallback estia_r32_dn_write_callback_;
  std::vector<uint8_t> estia_r32_dn_write_frame_;
  uint16_t estia_r32_dn_write_code_{0};
  int estia_r32_dn_write_value_{0};
  int estia_r32_dn_write_configured_min_{0};
  int estia_r32_dn_write_configured_max_{0};
  uint8_t estia_r32_dn_write_tx_attempts_{0};
  uint8_t estia_r32_dn_readback_attempts_{0};
  uint32_t estia_r32_dn_write_sent_ms_{0};
  uint32_t estia_r32_dn_write_ready_ms_{0};
  uint8_t estia_r32_dn_write_last_readback_{0};
  bool estia_r32_dn_write_has_readback_{false};
  int estia_r32_dn_write_device_min_{0};
  int estia_r32_dn_write_device_max_{0};
  bool estia_r32_dn_write_has_device_range_{false};
  bool begin_remote_error_autoreset_();
  void update_remote_error_(bool active);
  void update_estia_demand_(uint8_t ai1, uint8_t ai2, uint8_t ai3);
  void update_estia_first_gen_fault_(uint8_t code);
  void invalidate_estia_first_gen_fault_();
  DataFrame make_estia_first_gen_fault_query_() const;
  bool is_own_tx_echo_(const DataFrame *f) const; //used to filter echo after sending frame
  void remember_tx_frame_for_echo_(const uint8_t *bytes, size_t size, bool tu2c);
  void update_frame_validation_();
  void record_crc_failure_();
  void publish_reader_diagnostics_();
  void record_discovered_address_(uint8_t address, bool remote);
  void publish_bus_inventory_();
  bool is_initial_frame_send_block_active_(uint32_t now) const;
  bool has_bus_quiet_time_elapsed_(uint32_t now) const;
  bool is_master_keepalive_silence_active_(uint32_t now) const;
  bool has_tu2c_quiet_time_elapsed_(uint32_t now) const;
  bool should_auto_detect_frame_format_() const { return frame_format_auto_ && !frame_format_confirmed_; }
  void confirm_frame_format_(FrameFormat format, const char *reason);
  void watch_auto_frame_format_byte_(uint8_t byte);
  bool maybe_auto_detect_hm_frame_(DataFrame *frame);
  bool is_hm_wire_frame_from_master_(const DataFrame *frame) const;


  std::vector<DataFrame> create_commands(const struct TccState *new_state);

  // callbacks
  CallbackManager<void(const struct DataFrame *frame)> set_data_received_callback_{};

  // sensors  ******************************************
  binary_sensor::BinarySensor *filter_alert_sensor_{nullptr};
  bool filter_alert_state_{false}; 
  binary_sensor::BinarySensor *connected_binary_sensor_{nullptr};
  ToshibaAbWallMountedLouvreSelect *wall_mounted_louvre_select_{nullptr};
  optional<uint8_t> wall_mounted_louvre_mode_;
  void send_estia_feature_(uint8_t selector, uint8_t enabled_value, bool on, const char *name);
  void publish_estia_feature_states_(uint8_t mode);
  switch_::Switch *vent_switch_{nullptr};
  switch_::Switch *read_only_switch_{nullptr};
  switch_::Switch *zone1_switch_{nullptr};
  switch_::Switch *dhw_boost_switch_{nullptr};
  switch_::Switch *frost_protection_switch_{nullptr};
  switch_::Switch *night_setback_switch_{nullptr};
  switch_::Switch *silent_mode_switch_{nullptr};
  switch_::Switch *antibacteria_switch_{nullptr};
  sensor::Sensor *failed_crcs_sensor_{nullptr};
  sensor::Sensor *noise_rate_sensor_{nullptr};
  sensor::Sensor *crc_failures_5min_sensor_{nullptr};
  text_sensor::TextSensor *indoor_unit_count_text_sensor_{nullptr};
  text_sensor::TextSensor *indoor_units_text_sensor_{nullptr};
  text_sensor::TextSensor *remote_count_text_sensor_{nullptr};
  text_sensor::TextSensor *remote_addresses_text_sensor_{nullptr};
  std::bitset<256> discovered_indoor_units_{};
  std::bitset<256> discovered_remotes_{};
  uint32_t crc_failure_count_{0};
  uint32_t last_diagnostics_publish_ms_{0};
  static const uint8_t CRC_HISTORY_SIZE = 10;
  std::array<uint32_t, CRC_HISTORY_SIZE> crc_history_counts_{{0}};
  uint8_t crc_history_next_{0};

  sensor::Sensor *current_sensor_{nullptr}; // Sensor for current, x10 A

  // Estia sensors
  sensor::Sensor *outdoor_temp_sensor_{nullptr};
  sensor::Sensor *dhw_setpoint_sensor_{nullptr};
  sensor::Sensor *zone1_setpoint_sensor_{nullptr};
  sensor::Sensor *zone2_setpoint_sensor_{nullptr};
  sensor::Sensor *temp1_sensor_{nullptr};
  sensor::Sensor *temp2_sensor_{nullptr};
  sensor::Sensor *temp3_sensor_{nullptr};
  sensor::Sensor *temp4_sensor_{nullptr};
  sensor::Sensor *temp5_sensor_{nullptr};
  sensor::Sensor *temp6_sensor_{nullptr};
  sensor::Sensor *compressor_hours_sensor_{nullptr};
  sensor::Sensor *waterpump_hours_sensor_{nullptr};
  sensor::Sensor *backup_heater_hours_sensor_{nullptr};
  sensor::Sensor *suction_temperature_sensor_{nullptr};
  sensor::Sensor *outdoor_coil_temperature_sensor_{nullptr};
  sensor::Sensor *outdoor_pipe_temperature_sensor_{nullptr};
  sensor::Sensor *low_pressure_sensor_{nullptr};
  sensor::Sensor *water_flow_sensor_{nullptr};
  sensor::Sensor *compressor_frequency_sensor_{nullptr};
  sensor::Sensor *fan_speed_sensor_{nullptr};
  sensor::Sensor *mixing_valve_position_sensor_{nullptr};
  sensor::Sensor *waterpump_duty_sensor_{nullptr};
  sensor::Sensor *dhw_compressor_hours_sensor_{nullptr};
  sensor::Sensor *demand_sensor_{nullptr};  // 0-10V interface demand (0..15)
  sensor::Sensor *zone1_water_temp_sensor_{nullptr};
  sensor::Sensor *zone1_target_temperature_sensor_{nullptr};
  sensor::Sensor *dhw_current_temp_sensor_{nullptr};
  sensor::Sensor *compressor_discharge_temp_sensor_{nullptr};
  sensor::Sensor *condenser_temp_sensor_{nullptr};
  sensor::Sensor *water_inlet_temp_sensor_{nullptr};
  sensor::Sensor *water_outlet_temp_sensor_{nullptr};
  sensor::Sensor *water_heater_outlet_temp_sensor_{nullptr};
  sensor::Sensor *zone2_water_temp_sensor_{nullptr};
  ToshibaAbEstiaZoneClimate *zone1_climate_{nullptr};
  ToshibaAbEstiaZoneClimate *zone2_climate_{nullptr};
  void publish_estia_telemetry_(const DataFrame *frame);
  void publish_estia_zone_temperature_(uint8_t zone, float temperature);
  void publish_estia_zone_state_(ToshibaAbEstiaZoneClimate *zone, bool zone1_on, bool is_cooling,
                                 bool automatik, float setpoint);
  bool estia_night_setback_applied_{false};
  binary_sensor::BinarySensor *dhw_compressor_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *dhw_resistor_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *waterpump_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *heating_cooling_compressor_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *heating_resistor_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *heating_external_booster_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *test_mode_active_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *remote_error_binary_sensor_{nullptr};
  text_sensor::TextSensor *fault_code_text_sensor_{nullptr};
  binary_sensor::BinarySensor *fault_active_binary_sensor_{nullptr};
  optional<uint8_t> estia_first_gen_fault_code_;
  bool estia_first_gen_fault_refresh_pending_{true};
  bool estia_first_gen_master_online_{false};
  bool remote_error_active_{false};
  uint8_t remote_error_autoreset_attempts_{0};
  bool remote_error_autoreset_give_up_logged_{false};

  // rx handler for 0x1A (sensor) replies (called from process_received_data)
  void process_sensor_value_(const DataFrame *frame);
  void publish_dhw_current_temperature_(float temperature);
  void publish_estia_zone1_state_(bool zone1_on, bool is_cooling, bool is_heating, bool automatik,
                                  float setpoint);
  std::vector<PolledSensor> polled_sensors_;
  void publish_polled_sensor_value_(uint8_t id, uint16_t raw, bool signed_value = false);
  bool always_report_temperature_{false};
  float intake_air_temperature_{NAN};
  sensor::Sensor *intake_air_temperature_sensor_{nullptr};
  uint8_t tu2c_monitor_query_id_{0xFF};
  uint8_t tu2c_monitor_requester_{0xFF};



  // Tracks the last sensor ID we queried via 0x17 (for short 0x1A replies)
  uint8_t last_sensor_query_id_{0xFF};     // 0xFF = invalid / none
  bool    sensor_query_outstanding_{false}; // true after send, cleared on reply
  uint32_t last_sensor_query_ms_{0};
  uint32_t sensor_query_timeout_ms_{2500};  // Give busy HM buses time to answer before releasing the guard.
  uint32_t sensor_query_timeouts_{0};       // (optional) stats

  // Pending-query ring buffer. Periodic intervals push sensor IDs here;
  // the loop drains one at a time once the previous query has been
  // answered (or timed out). Strict serialisation prevents the response
  // misattribution that occurs when multiple short-form 0x1A replies
  // (which carry no sensor ID) collide with a back-to-back set of 0x17
  // queries. Capacity is a power of two so head advancement uses a
  // bitmask instead of modulo. Fixed std::array (vs std::deque) keeps
  // it on the object — zero heap, ~18 bytes total.
  static constexpr size_t MAX_PENDING_SENSOR_QUERIES = 16;
  static_assert((MAX_PENDING_SENSOR_QUERIES & (MAX_PENDING_SENSOR_QUERIES - 1)) == 0,
                "MAX_PENDING_SENSOR_QUERIES must be a power of two");
  std::array<uint8_t, MAX_PENDING_SENSOR_QUERIES> pending_sensor_queries_{};
  uint8_t pending_head_{0};
  uint8_t pending_count_{0};
  // TX back-pressure threshold reused from the original sensor-query
  // gating; sensor queries are throttled when the write queue is this
  // deep so we don't pile commands behind a slow bus.
  static constexpr size_t WRITE_QUEUE_THROTTLE = 3;
  bool enqueue_sensor_query_(uint8_t id);
  void drain_sensor_query_queue_();

  // room temperature sensor reporting to AC  ******************************
  sensor::Sensor *ext_temp_sensor_{nullptr};
  uint32_t ext_temp_interval_ms_{300000};  // 5 min default
  bool ext_temp_enabled_{false};
  // Flag set when a broadcast announce ACK containing 0x0D is received
  bool announce_ack_received_{false};
  // Keep announcing after an automatic address change until the newly selected
  // address is registered. The normal boot-time announce window may already
  // have elapsed by the time an existing wall remote is first observed.
  bool remote_reannounce_pending_{false};
  uint32_t remote_reannounce_started_ms_{0};
  uint8_t fan_levels_{5};
  bool fan_modes_registered_{false};
  // If true, component will not send any commands to the central unit
  // (useful for read-only deployments). Default: false
  bool read_only_{false};
  bool ping_enabled_{true};
  bool autoreset_errors_{false};

  //autonomous mode **********************************
  bool autonomous_ = true;
  uint32_t ping_interval_ms_ = 30000;  // default ping interval
  uint32_t read08_interval_ms = 60000;  // interval to send 40:00:15:06:08:E8:00:01:00:9E:2C, not sure what it does, but it is sent every minute by remote in the logs
  uint8_t command_mode_read_{COMMAND_MODE_READ};
  uint8_t command_mode_write_{COMMAND_MODE_WRITE};

 private:
  uint32_t loops_without_reads_ = 0;
  uint32_t loops_with_reads_ = 0;
  uint32_t last_read_millis_ = 0;
  uint32_t last_sent_millis_ = 0;
  uint32_t packet_min_wait_millis_{PACKET_MIN_WAIT_MILLIS};
  uint32_t last_received_millis_ = 0;
  bool can_read_packet = false;

  bool frame_format_auto_{true};
  bool frame_format_confirmed_{false};
  uint8_t auto_a0_prefix_match_{0};
  bool auto_a0_collecting_{false};
  uint8_t auto_a0_buffer_[DATA_FRAME_MAX_SIZE + 2]{};
  uint16_t auto_a0_index_{0};
  uint16_t auto_a0_expected_total_{0};
  uint32_t auto_a0_last_byte_ms_{0};

  uint32_t last_received_frame_millis_ = 0;
  uint32_t last_sent_frame_millis_ = 0;
  uint32_t boot_millis_{0};
  bool initial_frame_send_block_logged_{false};
  uint32_t last_tu2c_received_frame_millis_ = 0;
  uint32_t last_tu2c_sent_frame_millis_ = 0;
  bool enqueue_command_(const DataFrame &command);
  bool enqueue_raw_frame_(const std::vector<uint8_t> &raw_frame);
  std::queue<DataFrame> write_queue_;
  std::queue<std::vector<uint8_t>> raw_write_queue_;
  optional<DataFrame> last_unconfirmed_command_;
  uint8_t last_unconfirmed_command_attempts_{0};
  uint32_t last_unconfirmed_command_sent_ms_{0};
  optional<DataFrame> last_tx_frame_for_echo_;
  uint32_t last_tx_frame_millis_{0};
  static const uint32_t ECHO_MATCH_WINDOW_MS = 1500;

  static const uint8_t MAX_COMMAND_SEND_ATTEMPTS = 5;
  static const uint32_t COMMAND_ACK_TIMEOUT_MS = 200;
  bool command_ack_timeout_elapsed_(uint32_t now) const {
    return this->last_unconfirmed_command_.has_value() &&
           (now - this->last_unconfirmed_command_sent_ms_) >= COMMAND_ACK_TIMEOUT_MS;
  }
  static const uint32_t TU2C_FRAME_SEND_MILLIS_FROM_LAST_RECEIVE = 500;
  static const uint32_t TU2C_FRAME_SEND_MILLIS_FROM_LAST_SEND = 500;

  // Estia raw command ACK tracking
  std::vector<uint8_t> estia_pending_cmd_;        // last sent raw command (for retry)
  uint16_t estia_pending_ack_dtype_{0};            // expected ACK dtype (e.g. 0x03C0, 0x03C1, 0x0041, 0x005F)
  uint8_t estia_cmd_attempts_{0};
  uint32_t estia_cmd_sent_ms_{0};
  static const uint8_t ESTIA_MAX_CMD_ATTEMPTS = 3;
  static const uint32_t ESTIA_CMD_ACK_TIMEOUT_MS = 3000;

  uint32_t last_master_alive_millis_ = 0;
  // Only periodic keep-alives set the phase; ordinary status/ACK traffic does not.
  optional<uint32_t> last_master_keepalive_ms_;
  bool estia_was_connected_{false};
  uint16_t estia_source_address_{0x0040};  // default: mimic remote controller
  uint16_t estia_master_address_{0x0800};  // A0 master mode byte 0x08 + YAML master address
  climate::ClimateMode estia_last_active_mode_{climate::CLIMATE_MODE_HEAT};  // last known mode while powered on
  bool estia_zone1_on_pending_{false};  // waiting for mode ACK before enabling Zone 1 operation
  uint8_t estia_pending_mode_cmd_{0};   // mode command to retry (0x01=cool, 0x02=heat)
  uint8_t estia_mode_retries_{0};       // retry counter for mode command
  void estia_mode_retry_timeout_();
  void set_estia_zone1_operating_mode_(climate::ClimateMode mode);
  optional<climate::ClimateMode> estia_mode_after_automatik_;
  uint32_t estia_last_e8c0_ms_{0};
  uint32_t estia_last_e8c1_ms_{0};
  static const uint32_t ESTIA_E8C0_INTERVAL_MS = 30000;
  static const uint32_t ESTIA_E8C1_INTERVAL_MS = 60000;
  static const uint32_t ESTIA_DEMAND_HEARTBEAT_MS = 5000;  // 0-10V heartbeat every 5s
  bool demand_enabled_{false};
  optional<uint8_t> estia_demand_value_;  // Unknown until decoded or explicitly set (0..15).
  uint8_t estia_demand_ai2_{0};
  uint8_t estia_demand_ai3_{0};
  uint32_t estia_last_demand_heartbeat_ms_{0};

  bool estia_first_gen_pump_state_known_{false};
  bool estia_first_gen_dhw_available_{false};
  bool estia_first_gen_zone1_active_{false};
  bool estia_first_gen_zone1_cooling_{false};
  bool estia_first_gen_dhw_active_{false};
  bool estia_first_gen_dhw_boost_active_{false};
  bool estia_first_gen_antibacteria_enabled_{false};
  bool estia_first_gen_auto_mode_active_{false};
  bool estia_first_gen_dhw_compressor_active_{false};
  bool estia_first_gen_dhw_resistor_active_{false};
  uint8_t estia_first_gen_dhw_encoded_{0};
  uint8_t estia_first_gen_zone1_encoded_{0};
  optional<climate::ClimateMode> estia_first_gen_pending_zone1_mode_;
  uint32_t last_temp_log_time_ = 0;  // Counter for BME280 temperature logging
  float last_sent_temp_ = 1; // Last sent room temperature to the unit


};

class ToshibaAbVentSwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbVentSwitch(ToshibaAbClimate *climate) { climate_ = climate; }

  //   void setup() override;
  //   void dump_config() override;

  //   void loop() override;

  //   float get_setup_priority() const override;

 protected:
  //   bool assumed_state() override;

  void write_state(bool state) override;

  ToshibaAbClimate *climate_;
};

class ToshibaAbEstiaZone1Switch : public switch_::Switch, public Component {
 public:
  ToshibaAbEstiaZone1Switch(ToshibaAbClimate *climate) { climate_ = climate; }
 protected:
  void write_state(bool state) override;
  ToshibaAbClimate *climate_;
};

class ToshibaAbEstiaDhwBoostSwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbEstiaDhwBoostSwitch(ToshibaAbClimate *climate) { climate_ = climate; }
 protected:
  void write_state(bool state) override;
  ToshibaAbClimate *climate_;
};

class ToshibaAbEstiaAntibacteriaSwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbEstiaAntibacteriaSwitch(ToshibaAbClimate *climate) { climate_ = climate; }
 protected:
  void write_state(bool state) override;
  ToshibaAbClimate *climate_;
};

class ToshibaAbEstiaFrostProtectionSwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbEstiaFrostProtectionSwitch(ToshibaAbClimate *climate) { climate_ = climate; }
 protected:
  void write_state(bool state) override;
  ToshibaAbClimate *climate_;
};

class ToshibaAbEstiaNightSetbackSwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbEstiaNightSetbackSwitch(ToshibaAbClimate *climate) { climate_ = climate; }
 protected:
  void write_state(bool state) override;
  ToshibaAbClimate *climate_;
};

class ToshibaAbEstiaSilentModeSwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbEstiaSilentModeSwitch(ToshibaAbClimate *climate) { climate_ = climate; }
 protected:
  void write_state(bool state) override;
  ToshibaAbClimate *climate_;
};

class ToshibaAbReadOnlySwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbReadOnlySwitch(ToshibaAbClimate *climate) { climate_ = climate; }
 protected:
  void write_state(bool state) override;
  ToshibaAbClimate *climate_;
};

}  // namespace toshiba_ab


}  // namespace esphome
