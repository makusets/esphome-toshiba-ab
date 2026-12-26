#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/select/select.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/uart/uart.h"
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
#include "esphome/components/button/button.h"
#endif
#ifdef USE_TOSHIBA_AB_FUNCTIONS
#include "esphome/core/preferences.h"
#endif
// A scan's or snapshot's question goes after its own short quiet time.
#if defined(USE_TOSHIBA_AB_SNAPSHOT) || defined(USE_TOSHIBA_AB_SCAN_QUIET)
#define TOSHIBA_AB_QUIET_SEND
#endif
// Reads that only go to the log: watch.cpp, monitor_scan.cpp.
#if defined(USE_TOSHIBA_AB_MONITOR_SCAN) || defined(USE_TOSHIBA_AB_WATCH)
#define TOSHIBA_AB_READ_LINES
#endif
#include <algorithm>
#include <array>
#include <bitset>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <queue>
#include <functional>
#ifdef USE_TOSHIBA_AB_INTERRUPTIBLE_TX
#include <SoftwareSerial.h>
#endif

// The raw frame log (tag tcc_link.raw) logs at VERBOSE, so it is compiled
// only into firmware built with `logger: level: VERBOSE` or higher.
#define TOSHIBA_AB_RAW_LOG (ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE)
// Raw-log hooks are kept out of line when compiled in, so they do not enlarge
// the stack frames of the receive and transmit paths; otherwise they are empty
// and inline so they compile away.
#if TOSHIBA_AB_RAW_LOG
#define TOSHIBA_AB_RAW_HOOK __attribute__((noinline))
#else
#define TOSHIBA_AB_RAW_HOOK inline
#endif

namespace esphome {
namespace toshiba_ab {

class ToshibaAbClimate;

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
// STATUS_DATA_FLAGS_BYTE bits (0x80 filter is decoded inline).
// 0x02: pre-heat / defrost (hot start); the fan stops and louvres park.
const uint8_t STATUS_FLAG_PREHEATING = 0x02;
// 0x04: mode conflict: the requested mode differs from the outdoor unit's
// current operating mode. Cool and dry wait in standby; fan-only keeps running.
// Observed on a u-series VRF with heating priority: set about 20 s after
// selecting cool or dry and about 30 s after selecting fan-only.
const uint8_t STATUS_FLAG_MODE_CONFLICT = 0x04;
// Louvre position: bits 4..2 of STATUS_DATA_MODEPOWER_BYTE, mirrored in bits
// 6..4 of a later byte (data[8] in 0x1C, data[10] in 0x58, which carries room
// temperature and E9 at data[7..8]). 1 = swing; other codes are unit-specific.
const uint8_t STATUS_LOUVER_MIRROR_BYTE = 8;
const uint8_t EXTENDED_STATUS_LOUVER_MIRROR_BYTE = 10;
const uint8_t LOUVER_POSITION_SWING = 1;
// Fan half step: bit 0x04 of the byte four after the louvre mirror (data[12]
// in 0x1C, data[14] in 0x58) marks the step between two fan codes.
const uint8_t STATUS_FAN_HALF_OFFSET_FROM_MIRROR = 4;
const uint8_t STATUS_FAN_HALF_MASK = 0x04;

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

// RBC-AWSU52 frames the log names (no behaviour depends on them).
enum class RemoteCommandKind : uint8_t {
  OTHER = 0,
  FULL_STATE,
  FUNCTION,
  ENERGY_SAVING_PERCENT,
  MODE,
  POWER_ON,
  POWER_OFF,
  POWER_RESET,  // power consumption reset (inferred)
};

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

// Fan step 1-5 (0 = auto) from the status fan code and half-step flag, as
// verified on a u-series wall head by stepping its IR remote one bar at a time:
// low 1, low+half 2, medium 3, medium+half 4, high 5. Returns -1 for codes
// without a known step.
inline int status_fan_step(uint8_t fan_code, bool half) {
  switch (fan_code) {
    case FAN_PEED_AUTO:
      return 0;
    case FAN_PEED_LOW:
      return half ? 2 : 1;
    case FAN_PEED_MED:
      return half ? 4 : 3;
    case FAN_PEED_HIGH:
      return half ? -1 : 5;
    default:
      return -1;
  }
}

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
// How an HM 0x1A monitor value is scaled (YAML `scale:` on a `sensors:` entry).
// The service manual's "x10" means value = raw / 10, "x1/10" value = raw * 10.
enum class MonitorScale : uint8_t {
  AUTO = 0,     // by code (hm_monitor_default_scale), times the numeric `scale`
  RAW = 1,      // raw value
  TEMPERATURE,  // whole °F (or °C), published in °C
  DIV10,        // raw / 10
  MUL10,        // raw * 10
  MUL100,       // raw * 100
};

// What a `sensors:` entry reads. A question is a source and a number: the
// numbers of the sources overlap and mean different things.
enum class ReadSource : uint8_t {
  MONITOR = 0,  // 17 .. 2C 08 00 <n>, answered by 1A with marker 2C
  E8,           // 15 .. E8 00 01 00 <n>, answered by 18
  OUTDOOR_E8,   // 17 .. E8 00 00 00 <n>, answered by 1A with marker E8
};
constexpr uint8_t MARKER_MONITOR = 0x2C;
constexpr uint8_t MARKER_E8 = 0xE8;
// Reads the unit's memory: a 16-bit address and 1 or more bytes, both repeated by the answer.
constexpr uint8_t MARKER_MEMORY = 0x0C;

inline const char *read_source_log_name(ReadSource source) {
  return source == ReadSource::E8 ? "E8" : source == ReadSource::OUTDOOR_E8 ? "Outdoor E8" : "0x1A: sensor";
}

#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
// What the scan engine is running.
enum class ScanKind : uint8_t { MONITOR, E8, OUTDOOR_E8, SNAPSHOT, MEMORY };
// How the last scan or snapshot ended, for lambdas.
enum class ScanEnd : uint8_t { NONE, RUNNING, COMPLETE, STOPPED, REFUSED, ENDED_EARLY };
#endif

#ifdef TOSHIBA_AB_READ_LINES
enum class ReadStatus : uint8_t { VALUE, NOT_AVAILABLE, BUSY, NO_ANSWER };
void log_read_line(const char *tag, ReadSource source, uint16_t number, ReadStatus status, const uint8_t *bytes,
                   uint8_t len);
#endif

// `scale: temperature` of an E8 entry: one byte, in °C.
inline float e8_temperature(uint8_t raw) { return raw <= 160 ? raw / 2.0f - 24.0f : raw - 104.0f; }

// Back-off for a monitor code that keeps answering A2 ("not available").
struct MonitorBackoff {
  uint8_t misses{0};       // consecutive A2 replies (saturating)
  uint32_t last_poll_ms{0};  // last query allowed while backed off
};

struct PolledSensor {
  uint8_t id;                     // sensor ID (address) for 0x17 query
  MonitorScale mode;              // HM monitor scale
  MonitorBackoff backoff;
  float scale;                    // scale factor to apply to value
  uint32_t interval_ms;           // polling interval
  sensor::Sensor *sensor;         // target sensor to publish into
  float valid_min{NAN};           // optional valid_range (published units); NAN: open
  float valid_max{NAN};
  bool rejecting{false};  // a rejection was logged at INFO in this episode
  ReadSource source{ReadSource::MONITOR};
  uint8_t first_byte{0};  // E8: which bytes of the answer; count 0: all of it
  uint8_t byte_count{0};
  bool misfit_warned{false};  // an answer that didn't fit was logged

  bool is(uint8_t number, ReadSource from = ReadSource::MONITOR) const { return id == number && source == from; }
};

// HM monitor temperature codes answer FF E1 (-31 °F) when the unit has no
// reading, e.g. during a field-setting session: treated as not available.
static constexpr uint16_t MONITOR_TEMPERATURE_SENTINEL = 0xFFE1;
// TA plausibility: a step larger than this is held until the next reading
// confirms it within TA_JUMP_CONFIRM_C; the last good TA feeds the regular
// temperature report for TA_LAST_GOOD_MAX_AGE_MS.
static constexpr float TA_JUMP_HOLD_C = 8.0f;
static constexpr float TA_JUMP_CONFIRM_C = 1.0f;
static constexpr uint32_t TA_LAST_GOOD_MAX_AGE_MS = 10UL * 60UL * 1000UL;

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
    hm_flags_ |= HM_CRC16_CHECKED;
    hm_crc16_received_ = received;
    hm_crc16_calculated_ = calculated;
  }
  void clear_hm_crc16() { hm_flags_ &= ~HM_CRC16_CHECKED; }
  bool hm_crc16_checked() const { return hm_flags_ & HM_CRC16_CHECKED; }
  uint16_t hm_crc16_received() const { return hm_crc16_received_; }
  uint16_t hm_crc16_calculated() const { return hm_crc16_calculated_; }
  bool validate_hm_crc16() const { return hm_crc16_checked() && hm_crc16_received_ == hm_crc16_calculated_; }

  // HM buses carry both A0:00-wrapped frames and classic TCC-Link frames
  // (for example a wall head's 0x58 extended status). Set when this frame was
  // canonicalised from the HM wrapper. The converted frame has the classic
  // layout; this is for what still differs (checksum, how a monitor value is
  // scaled, the air handler's status block) and for logging.
  void set_hm_wrapped(bool wrapped) {
    hm_flags_ = wrapped ? (hm_flags_ | HM_WRAPPED) : (hm_flags_ & ~HM_WRAPPED);
  }
  bool is_hm_wrapped() const { return hm_flags_ & HM_WRAPPED; }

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
  // One byte for both HM flags keeps DataFrame (often a stack local) at its
  // previous size.
  static constexpr uint8_t HM_CRC16_CHECKED = 0x01;
  static constexpr uint8_t HM_WRAPPED = 0x02;
  uint8_t hm_flags_{0};
  uint16_t hm_crc16_received_{0};
  uint16_t hm_crc16_calculated_{0};
};

// HM 0x1A sensor replies carry the service-monitor value: a 16-bit integer in
// the units of the unit's service manual. On UL u-series VRF models every
// temperature is whole °F: outdoor air (0x19) returned 0x22 = 34 while the
// RBC-AWSU52's Monitor screen showed "outdoor 34 °F", and TA (0x02) 0x48 is
// 72 °F (22.2 °C). Non-UL manuals give whole °C instead (`celsius`, untested).
// The value is treated as signed; no negative reading has been observed yet.
// Status-frame temperatures (0x58, 0x55: raw / 2 - 35 °C) are unaffected.
// LEGACY (the default) keeps the component's original HM decode,
// raw / 2 - 15 °C, so configurations that don't choose a unit see no change.
enum class MonitorUnit : uint8_t { LEGACY = 0, FAHRENHEIT = 1, CELSIUS = 2 };

inline float hm_monitor_temperature(uint16_t raw, MonitorUnit unit) {
  const float value = static_cast<float>(static_cast<int16_t>(raw));
  switch (unit) {
    case MonitorUnit::FAHRENHEIT:
      return (value - 32.0f) / 1.8f;
    case MonitorUnit::CELSIUS:
      return value;
    default:
      return value / 2.0f - 15.0f;
  }
}

// Scale of an HM monitor code without a code table (monitor_code_table:
// none, the default): TA and TCJ are temperatures, everything else is raw,
// as the component has always decoded them.
inline MonitorScale hm_monitor_generic_scale(uint8_t id) {
  return id == 0x02 || id == 0x03 ? MonitorScale::TEMPERATURE : MonitorScale::RAW;
}

// Default scale of an HM monitor code, from the u-series (UL) service manual.
// Codes 0x02-0x1A and 0x62-0xBB (see docs/frame_formats.md) were read on a
// u-series VRF. Unknown codes are raw.
inline MonitorScale hm_monitor_default_scale(uint8_t id) {
  switch (id) {
    case 0x02:  // TA, indoor suction air
    case 0x03:  // TCJ, indoor coil
    case 0x04:  // TC2, indoor coil
    case 0x05:  // TC1, indoor coil
    case 0x06:  // TF, indoor discharge
    case 0x12:  // TD, compressor discharge
    case 0x14:  // TS1, suction
    case 0x16:  // TE, outdoor heat exchanger
    case 0x19:  // TO, outdoor air
    case 0x1A:  // TL1, liquid side
    case 0x6B:  // TH, inverter heat sink
    case 0x6D:  // fan inverter heat sink
      return MonitorScale::TEMPERATURE;
    case 0x0B:  // total indoor capacity, tons x10
    case 0x0D:  // total outdoor capacity, tons x10
    case 0x10:  // Pd, high pressure, psi x10
    case 0x11:  // Ps, low pressure, psi x10
    case 0x66:  // compressor current, A x10
    case 0x68:  // compressor speed, rps x10
      return MonitorScale::DIV10;
    case 0x08:  // indoor PMV opening, pulses x1/10
    case 0xB5:  // instantaneous power, W x1/10
      return MonitorScale::MUL10;
    case 0xB6:  // integrated energy, Wh x1/100
      return MonitorScale::MUL100;
    // Read on a u-series VRF, no scaling defined (use `scale:` to change):
    case 0x6F:  // outdoor unit capacity, tons x10 (`scale: div10` gives tons)
    case 0xB0:  // heat/cool recovery control, 0 normal, 1 recovery
    case 0xB8:  // termination resistor setting: indoor address, 9999 none
    case 0xB9:  // communications protocol, 0 TCC-LINK, 1 TU2C-LINK
    case 0xBA:  // U line speed, 0 9600 bps, 1 19200 bps
    case 0xBB:  // demand control, 0 off, 1 on
      return MonitorScale::RAW;
    default:
      return MonitorScale::RAW;
  }
}

inline float hm_monitor_value(MonitorScale scale, uint16_t raw, MonitorUnit unit) {
  switch (scale) {
    case MonitorScale::TEMPERATURE:
      return hm_monitor_temperature(raw, unit);
    case MonitorScale::DIV10:
      return static_cast<float>(raw) / 10.0f;
    case MonitorScale::MUL10:
      return static_cast<float>(raw) * 10.0f;
    case MonitorScale::MUL100:
      return static_cast<float>(raw) * 100.0f;
    default:
      return static_cast<float>(raw);
  }
}

// Value of an HM 0x1A sensor reply for `id` with its u-series default scale.
inline float hm_sensor_value(uint8_t id, uint16_t raw, MonitorUnit unit) {
  return hm_monitor_value(hm_monitor_default_scale(id), raw, unit);
}

// A code answering A2 this many times in a row is then polled at most every
// MONITOR_BACKOFF_INTERVAL_MS. Normal/HM sensor queries are spaced at least
// MONITOR_QUERY_SPACING_MS apart.
static constexpr uint8_t MONITOR_BACKOFF_MISSES = 3;
static constexpr uint32_t MONITOR_BACKOFF_INTERVAL_MS = 30UL * 60UL * 1000UL;
static constexpr uint32_t MONITOR_QUERY_SPACING_MS = 1000;
// On an HM u-series bus, selecting monitor code 0xFF on the AWSU52 clears the
// outdoor unit's check code (the display counts down and the error is gone):
// it is a command, and is never queried.
static constexpr uint8_t MONITOR_CODE_CLEAR_CHECK_CODE = 0xFF;

// monitor_scan: one query per code, none closer than MONITOR_QUERY_SPACING_MS.
static constexpr uint32_t MONITOR_SCAN_REPLY_TIMEOUT_MS = 5000;
static constexpr uint32_t MONITOR_SCAN_A3_RETRY_MS = 10000;
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
// max_pause: how long normal polling then runs, the longest it may take to ask
// what is still queued after that, and the fewest questions worth a break.
static constexpr uint32_t SCAN_BREAK_MS = 60000;
static constexpr uint32_t SCAN_BREAK_LIMIT_MS = 90000;
static constexpr uint16_t SCAN_BREAK_MIN_LEFT = 10;
#endif
#ifdef TOSHIBA_AB_SCAN_TEST_CLOCK
// Host tests only: a simulated clock and a copy of every scan log line.
extern uint32_t g_scan_clock_ms;
extern std::string *g_scan_log_capture;  // watch.cpp
inline uint32_t scan_millis() { return g_scan_clock_ms; }
#else
inline uint32_t scan_millis() { return millis(); }
#endif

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

// ── Raw frame log (tag tcc_link.raw) ──
// One line per bus event, with the bytes exactly as they were on the wire.
// Events are queued where they happen (inside the reader, for RX) and are
// formatted and logged later from loop(), so no logging runs inside put().

enum class RawCrc : uint8_t { NA, OK, BAD };

struct RawLogEvent {
  static constexpr uint8_t MAX_BYTES = 40;  // longest real frames; more is counted, not kept
  const char *discard_reason{nullptr};      // nullptr for a complete frame or TX
  uint32_t ms{0};                           // millis() when the event happened
  uint16_t total{0};                        // wire bytes in the event
  uint8_t stored{0};                        // bytes kept in `bytes`
  bool tx{false};
  bool echo{false};
  RawCrc crc{RawCrc::NA};
  FrameFormat format{FrameFormat::NORMAL};
  uint8_t bytes[MAX_BYTES]{};

  void append(const uint8_t *data, size_t len) {
    for (size_t i = 0; data != nullptr && i < len; i++) {
      if (stored < MAX_BYTES)
        bytes[stored++] = data[i];
    }
    total += len;
  }
};

// Fixed-size FIFO. When it is full, new events are counted as dropped rather
// than overwriting or blocking.
struct RawLogQueue {
  static constexpr uint8_t CAPACITY = 4;
  std::array<RawLogEvent, CAPACITY> events{};
  uint8_t head{0};
  uint8_t count{0};
  uint32_t dropped{0};

  // Wire bytes may come in up to three pieces because the reader strips
  // framing bytes (F0 F0, A0 00) from its buffer and some discards include a
  // byte it never stored. Consecutive discards with the same reason merge.
  // Returns false if the event was dropped.
  bool record(FrameFormat format, bool tx, const char *discard_reason, RawCrc crc, uint32_t ms, const uint8_t *prefix,
              size_t prefix_len, const uint8_t *data, size_t len, const uint8_t *suffix = nullptr,
              size_t suffix_len = 0) {
    RawLogEvent *event = nullptr;
    if (discard_reason != nullptr && count > 0) {
      RawLogEvent &last = events[(head + count - 1) % CAPACITY];
      if (!last.tx && last.format == format && last.discard_reason != nullptr &&
          std::strcmp(last.discard_reason, discard_reason) == 0)
        event = &last;
    }
    if (event == nullptr) {
      if (count == CAPACITY) {
        dropped++;
        return false;
      }
      event = &events[(head + count) % CAPACITY];
      *event = RawLogEvent{};
      event->discard_reason = discard_reason;
      event->ms = ms;
      event->tx = tx;
      event->crc = crc;
      event->format = format;
      count++;
    }
    event->append(prefix, prefix_len);
    event->append(data, len);
    event->append(suffix, suffix_len);
    return true;
  }
  const RawLogEvent *front() const { return count > 0 ? &events[head] : nullptr; }
  RawLogEvent *back() { return count > 0 ? &events[(head + count - 1) % CAPACITY] : nullptr; }
  void pop() {
    if (count == 0)
      return;
    head = (head + 1) % CAPACITY;
    count--;
  }
  void clear() {
    head = 0;
    count = 0;
    dropped = 0;
  }
};

inline const char *raw_log_format_name(FrameFormat format) {
  switch (format) {
    case FrameFormat::TU2C:
      return "tu2c";
    case FrameFormat::A0:
      return "a0";
    case FrameFormat::HM:
      return "hm";
    case FrameFormat::ESTIA:
      return "estia";
    default:
      return "normal";
  }
}

// Enough for the longest header (~50 chars) plus 40 bytes and a NUL.
static constexpr size_t RAW_LOG_LINE_SIZE = 176;

// Formats `event` into `out` (always NUL-terminated) and returns the length:
//   RX hm     n=39 crc=ok  gap=812ms A0 00 58 ... 53 B1
//   RX hm     discard(idle) n=1 gap=230ms 05
//   TX normal n=13 gap=640ms 40 03 17 ...
// Bytes that were not kept or do not fit are replaced by " ..+N".
inline size_t format_raw_log_line(char *out, size_t out_size, const RawLogEvent &event, uint32_t gap_ms) {
  if (out == nullptr || out_size == 0)
    return 0;
  const char *direction = event.tx ? "TX" : "RX";
  const char *format = raw_log_format_name(event.format);
  const unsigned total = event.total;
  const unsigned gap = gap_ms;
  int head;
  if (event.discard_reason != nullptr) {
    head = snprintf(out, out_size, "%s %-6s discard(%s) n=%u gap=%ums", direction, format, event.discard_reason, total,
                    gap);
  } else if (event.tx) {
    head = snprintf(out, out_size, "%s %-6s n=%u gap=%ums", direction, format, total, gap);
  } else {
    const char *crc = event.crc == RawCrc::OK ? "ok " : event.crc == RawCrc::BAD ? "bad" : "n/a";
    head = snprintf(out, out_size, "%s %-6s n=%u crc=%s%s gap=%ums", direction, format, total, crc,
                    event.echo ? " echo" : "", gap);
  }
  if (head < 0)
    head = 0;
  size_t pos = static_cast<size_t>(head) < out_size ? static_cast<size_t>(head) : out_size - 1;

  static const char HEX_DIGITS[] = "0123456789ABCDEF";
  constexpr size_t BYTE_CHARS = 3;  // " XX"
  size_t written = 0;
  for (; written < event.stored; written++) {
    // Keep room for " ..+N" if bytes would remain after this one.
    const unsigned remaining = total - (written + 1);
    const size_t reserve = remaining == 0 ? 0
                                          : 4 + (remaining < 10     ? 1
                                                 : remaining < 100  ? 2
                                                 : remaining < 1000 ? 3
                                                                    : 5);
    if (pos + BYTE_CHARS + reserve >= out_size)
      break;
    out[pos++] = ' ';
    out[pos++] = HEX_DIGITS[event.bytes[written] >> 4];
    out[pos++] = HEX_DIGITS[event.bytes[written] & 0x0F];
  }
  if (written < total) {
    const int more = snprintf(out + pos, out_size - pos, " ..+%u", static_cast<unsigned>(total - written));
    if (more > 0)
      pos = pos + static_cast<size_t>(more) < out_size ? pos + static_cast<size_t>(more) : out_size - 1;
  }
  out[pos] = '\0';
  return pos;
}

// Names an AWSU52 11/xx frame for the log and writes the decoded fields into
// `detail`. Returns OTHER (and an empty `detail`) for any other frame.
RemoteCommandKind describe_remote_command(const DataFrame *frame, char *detail, size_t size);
// The remote's `15 .. E8 00 01 00 9E` read (filter hours), for the log.
bool is_filter_hours_read(const DataFrame *frame, uint8_t command_mode_read);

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
  // Raw frame log: when a queue is attached, each complete frame (before
  // canonicalisation) and each discard is copied into it for the component to
  // log later. The queue lives outside the reader so it does not move other
  // members to larger offsets. Compiled out unless the firmware is built at VERBOSE.
#if TOSHIBA_AB_RAW_LOG
  RawLogQueue *raw_queue_{nullptr};
  bool raw_frame_queued_{false};  // the last completed frame is at the back of raw_queue_
#endif
  static constexpr uint8_t RAW_PREFIX_A0[2] = {0xA0, 0x00};
  static constexpr uint8_t RAW_PREFIX_F0[2] = {0xF0, 0xF0};

  // Clear reader state. Successful frame completion and configuration changes
  // pass false so only recovery/error resets contribute to the diagnostic rate.
  // Part of a frame is in: its rest is still to come, or the idle gap discards it.
  bool half_received() const { return !complete && (data_index_ > 0 || prefix_match_ > 0); }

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
        raw_discard_("timeout", 2, frame.raw, data_index_);
        reset(true);
        // Don't return — process this byte as potential new frame start below
      }
      // Wait for A0 prefix
      if (!estia_ && prefix_match_ == 0) {
        if (byte == 0xA0) {
          prefix_match_ = 1;
        } else {
          raw_discard_("sync", 0, nullptr, 0, byte);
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
        raw_discard_("sync", 1, nullptr, 0, byte);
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
          raw_discard_("overrun", 2, frame.raw, data_index_, byte);
          reset(true);
          return false;
        }

        // Byte 1 = LL (length). After A0:00 prefix, frame = LL + 4 bytes
        if (data_index_ == 1) {
          estia_expected_total_ = byte + 4;
          frame.set_estia_len(byte);  // store outside union so raw[3] won't clobber it
          if (estia_expected_total_ < 6 || estia_expected_total_ > DATA_FRAME_MAX_SIZE) {
            ESP_LOGV("READER", "Invalid Estia length 0x%02X; resetting", byte);
            raw_discard_("length", 2, frame.raw, data_index_ + 1);
            reset(true);
            return false;
          }
        }

        data_index_++;

        // Check if frame complete
        if (estia_expected_total_ > 0 && data_index_ >= estia_expected_total_) {
          crc_valid = frame.validate_estia_crc();
          raw_frame_(crc_valid ? RawCrc::OK : RawCrc::BAD, 2, data_index_);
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
        raw_discard_("sync", 1, nullptr, 0, byte);
        }
        prefix_match_ = 0;
        return false;
      }
      if (byte == 0xF0) {
        prefix_match_ = 1;
      } else {
      ESP_LOGVV("READER", "Ignoring first byte != F0, resetting");
      raw_discard_("sync", 0, nullptr, 0, byte);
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
          raw_discard_("length", 2, nullptr, 0, current_byte);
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
          raw_discard_("end", 2, frame.raw, data_index_, current_byte);
          reset(true);
          return false;
        }
        // Do not assign frame.data_length for TU2C/first-generation Estia frames:
        // data_length is unioned with raw[3], which is an on-wire protocol byte.
        // The frame size is derived from raw[0] by DataFrame::size().
        crc_valid = false;
        raw_tu2c_frame_(current_byte);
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
        raw_discard_("overrun", 2, frame.raw, data_index_, current_byte);
        reset(true);
        return false;
      }
    }

    // Optionally filter obvious invalid source values at frame start.
    if (!use_tu2c && data_index_ == 0 && filter_frames_ && current_byte > 0xA0) {
      ESP_LOGV("READER", "Ignoring packet with out-of-range source: 0x%02X", current_byte);
      raw_discard_("source", 0, nullptr, 0, current_byte);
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
          raw_discard_("header", 0, frame.raw, 1);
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
        raw_discard_("length", 0, frame.raw, 4);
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
        frame.set_hm_wrapped(false);
        if (is_hm_wrapped_frame_()) {
          const uint16_t crc_offset = expected_total_ - 2;
          frame.set_hm_crc16((frame.raw[crc_offset] << 8) | frame.raw[crc_offset + 1],
                             crc16_mcrf4xx(frame.raw, crc_offset));
          crc_valid = frame.validate_hm_crc16();
          raw_frame_(crc_valid ? RawCrc::OK : RawCrc::BAD, 0, expected_total_);
          if (frame.data_length >= 7) {
            DataFrameReader::canonicalize_hm_frame(&frame, expected_total_);
          }
        } else {
          crc_valid = frame.validate_crc();
          // Classic frames, including those on an HM bus, end in an XOR
          // checksum that receive_data_frame() enforces.
          raw_frame_(crc_valid ? RawCrc::OK : RawCrc::BAD, 0, expected_total_);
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
      raw_discard_("overrun", 0, frame.raw, data_index_);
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
    uint8_t new_data_length = hm_frame->data_length - 5;
    const uint8_t mode = static_cast<uint8_t>((hm_frame->raw[5] << 4) | hm_frame->raw[7]);
    const uint8_t opcode2 = hm_frame->raw[10];
    uint8_t tail = 11;
    uint8_t tail_len = hm_frame->data_length - 7;
    // HM has a 00 after the first data byte of these types that classic does
    // not. Dropped, so the converted frame is the classic one; anything else
    // there is left as it is.
    const uint8_t type = hm_frame->raw[2];
    if ((type == 0x12 || type == 0x13 || type == 0x17 || type == 0x1A) && tail_len > 0 && hm_frame->raw[tail] == 0x00) {
      tail++;
      tail_len--;
      new_data_length--;
    }
    for (uint8_t i = 0; i < tail_len; i++) {
      hm_frame->raw[DATA_OFFSET_FROM_START + 2 + i] = hm_frame->raw[tail + i];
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
    hm_frame->set_hm_wrapped(true);
    return true;
  }

#if TOSHIBA_AB_RAW_LOG
  void set_raw_queue(RawLogQueue *queue) { raw_queue_ = queue; }
  RawLogQueue *raw_queue() { return raw_queue_; }
  // Mark the frame just completed as an echo of our own transmission.
  void mark_raw_echo() {
    if (raw_queue_ == nullptr)
      return;
    RawLogEvent *last = raw_queue_->back();
    if (raw_frame_queued_ && last != nullptr && !last->tx && last->discard_reason == nullptr)
      last->echo = true;
  }
#endif
  // Report whatever partial frame is buffered (including a matched prefix
  // byte) as discarded. Call before a recovery reset; changes no state.
  TOSHIBA_AB_RAW_HOOK void report_pending_discard(const char *reason) {
    if (!raw_observed_())
      return;
    if (estia_) {
      raw_discard_(reason, 2, frame.raw, data_index_);
    } else if (tu2c_) {
      raw_discard_(reason, 2, frame.raw, data_index_);
    } else if (prefix_match_ == 1) {
      raw_discard_(reason, 1, nullptr, 0);
    } else if (data_index_ > 0) {
      raw_discard_(reason, 0, frame.raw, data_index_);
    }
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
  bool raw_observed_() const {
#if TOSHIBA_AB_RAW_LOG
    return raw_queue_ != nullptr;
#else
    return false;
#endif
  }

  // Few arguments: Xtensa passes six in registers, so calls stay cheap.
  // prefix_len: framing bytes the reader strips (A0 00 for A0, F0 F0 for
  // TU2C/Estia); suffix: one byte that was never stored, or -1. Bytes are
  // passed by value so put_byte_() never has to take an address.
  TOSHIBA_AB_RAW_HOOK void raw_frame_(RawCrc crc, uint8_t prefix_len, uint8_t len, int suffix = -1) {
    raw_record_(nullptr, crc, prefix_len, frame.raw, len, suffix);
  }
  TOSHIBA_AB_RAW_HOOK void raw_discard_(const char *reason, uint8_t prefix_len, const uint8_t *data, uint8_t len,
                                        int suffix = -1) {
    raw_record_(reason, RawCrc::NA, prefix_len, data, len, suffix);
  }
  TOSHIBA_AB_RAW_HOOK void raw_tu2c_frame_(uint8_t end_byte) {
    if (!raw_observed_() || data_index_ < 2)
      return;
    // Log only: the additive checksum is enforced by receive_data_frame().
    uint8_t sum = 0;
    for (uint8_t i = 0; i + 1 < data_index_; i++)
      sum += frame.raw[i];
    raw_frame_(sum == frame.raw[data_index_ - 1] ? RawCrc::OK : RawCrc::BAD, 2, data_index_, end_byte);
  }
  void raw_record_(const char *reason, RawCrc crc, uint8_t prefix_len, const uint8_t *data, uint8_t len, int suffix) {
#if TOSHIBA_AB_RAW_LOG
    if (raw_queue_ == nullptr)
      return;
    const uint8_t *prefix = frame_format_ == FrameFormat::A0 ? RAW_PREFIX_A0 : RAW_PREFIX_F0;
    const uint8_t suffix_byte = static_cast<uint8_t>(suffix);
    raw_frame_queued_ = raw_queue_->record(frame_format_, false, reason, crc, millis(), prefix, prefix_len, data, len,
                                           &suffix_byte, suffix >= 0 ? 1 : 0) &&
                        reason == nullptr;
#else
    (void) reason, (void) crc, (void) prefix_len, (void) data, (void) len, (void) suffix;
#endif
  }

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
        // The abandoned frame ends before the three restarted header bytes.
        raw_discard_("restart", 0, frame.raw, data_index_ >= 3 ? data_index_ - 3 : 0);
        reset_frame_state_();
        frame.raw[0] = restarted_header[0];
        frame.raw[1] = restarted_header[1];
        frame.raw[2] = restarted_header[2];
        frame.raw[3] = restarted_header[3];
        frame.data_length = restarted_header[3];
        data_index_ = 4;
        if (!frame.validate_bounds()) {
          ESP_LOGV("READER", "Invalid restarted frame length 0x%02X; resetting reader", frame.data_length);
          raw_discard_("length", 0, frame.raw, 4);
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
    frame.set_hm_wrapped(false);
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

#ifdef USE_TOSHIBA_AB_SETPOINT_LIMITS
inline const char *limit_mode_name(uint8_t mode) {
  return mode == MODE_COOL ? "COOL" : mode == MODE_DRY ? "DRY" : mode == MODE_HEAT ? "HEAT" : "AUTO";
}
#endif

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
  void set_mode_conflict_binary_sensor(binary_sensor::BinarySensor *sensor) { mode_conflict_binary_sensor_ = sensor; }
  void set_preheating_binary_sensor(binary_sensor::BinarySensor *sensor) { preheating_binary_sensor_ = sensor; }
  void set_louver_swing_binary_sensor(binary_sensor::BinarySensor *sensor) { louver_swing_binary_sensor_ = sensor; }
  void set_louver_position_sensor(sensor::Sensor *sensor) { louver_position_sensor_ = sensor; }
  void set_fan_step_sensor(sensor::Sensor *sensor) { fan_step_sensor_ = sensor; }
  void set_remote_sensor_temperature_sensor(sensor::Sensor *sensor) { remote_sensor_temperature_sensor_ = sensor; }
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
  void set_rx_error_events_sensor(sensor::Sensor *sensor) { this->rx_error_events_sensor_ = sensor; }
  void set_rx_error_events_tx_sensor(sensor::Sensor *sensor) { this->rx_error_events_tx_sensor_ = sensor; }
  void set_tx_echo_mismatches_sensor(sensor::Sensor *sensor) { this->tx_echo_mismatches_sensor_ = sensor; }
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
  // hm_transmit_framing: hm. Only config validation allows it, with frame_format: hm.
  void set_hm_transmit_framing(bool hm) { hm_transmit_framing_ = hm; }
  void set_intake_air_temperature_sensor(sensor::Sensor *sensor) { intake_air_temperature_sensor_ = sensor; }
  // Field-setting session guard, off unless one of its options is configured.
  void set_setting_mode_guard(bool enabled) { setting_guard_enabled_ = enabled; }
  // On while a wired remote's field-setting session runs or settles.
  void set_setting_mode_binary_sensor(binary_sensor::BinarySensor *sensor) { setting_mode_binary_sensor_ = sensor; }
  void set_setting_mode_settle_time(uint32_t ms) { setting_mode_settle_ms_ = ms; }
  void set_restore_power_after_setting_mode(bool enabled) { restore_power_enabled_ = enabled; }
  void set_uncommanded_off_window(uint32_t ms) { uncommanded_off_window_ms_ = ms; }
  void set_restore_power_switch(switch_::Switch *sw) { restore_power_switch_ = sw; }
  void set_restore_power_switch_state(bool on);
#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  // monitor_scan: query every monitor code once and log one line per code.
  void set_monitor_scan_progress(text_sensor::TextSensor *sensor) { scan_progress_ = sensor; }
  void set_monitor_scan_range(uint8_t first, uint8_t last) {
    scan_.first = first;
    scan_.last = last;
  }
  void set_monitor_scan_timing(uint32_t reply_timeout_ms, uint32_t spacing_ms) {
    scan_.reply_timeout_ms = reply_timeout_ms;
    scan_.spacing_ms = spacing_ms;
  }
  // Each start function says whether the scan started.
  bool start_monitor_scan();
  void stop_monitor_scan();
  // Every number 00 to FE of indoor or outdoor E8.
  bool start_e8_scan(ReadSource source);
  // A scan or snapshot is running, a max_pause break included.
  bool scan_running() const { return this->scan_.active; }
  // How the last one ended; scan_end_reason() says why it was refused or ended
  // early ("" otherwise). A start refused because one is running changes neither.
  ScanEnd scan_end() const;
  const char *scan_end_reason() const;
#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
  // memory_scan: every address from first to last of the indoor or outdoor
  // unit, several at a time. False when it did not start.
  bool start_memory_scan(bool outdoor, uint16_t first, uint16_t last);
#endif
#ifdef USE_TOSHIBA_AB_SCAN_QUIET
  // quiet_time: the snapshot's sending rule for monitor_scan's scans.
  void set_monitor_scan_quiet_time(uint32_t ms) { scan_quiet_ms_ = ms; }
#endif
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
  // max_pause: after this long, normal polling runs for a minute.
  void set_monitor_scan_max_pause(uint32_t ms) { scan_max_pause_ms_ = ms; }
#endif
#endif
#ifdef USE_TOSHIBA_AB_SNAPSHOT
  // snapshot: now and then the listed numbers, as fast as the bus allows.
  void set_snapshot_switch(switch_::Switch *sw) { snapshot_switch_ = sw; }
  void set_snapshot_interval(uint32_t ms) { snapshot_interval_ms_ = ms; }
  void set_snapshot_quiet_time(uint32_t ms) { snapshot_quiet_ms_ = ms; }
  void add_snapshot(ReadSource source, uint8_t number) {
    snapshot_lists_[static_cast<uint8_t>(source)].push_back(number);
  }
  bool start_snapshot();
#endif
#ifdef USE_TOSHIBA_AB_WATCH
  // watch: numbers asked through the read queue while the switch is on.
  void set_watch_switch(switch_::Switch *sw) { watch_switch_ = sw; }
  void set_watch_interval(uint32_t ms) { watch_interval_ms_ = ms; }
  void add_watch(ReadSource source, uint8_t number) { watched_.push_back({number, source, false}); }
#endif
#ifdef USE_TOSHIBA_AB_SETPOINT_LIMITS
  // Per-mode setpoint limits, °C; NAN is unbounded (setpoint_limits.cpp).
  void set_setpoint_limits(float cool_min, float cool_max, float heat_min, float heat_max) {
    limit_min_[0] = cool_min;
    limit_max_[0] = cool_max;
    limit_min_[1] = heat_min;
    limit_max_[1] = heat_max;
  }
  void set_enforce_setpoint_limits_on_status(bool enabled) { enforce_limits_on_status_ = enabled; }
#endif
#ifdef USE_TOSHIBA_AB_FUNCTIONS
  // Function switches and the energy-saving percentage (functions.cpp).
  // Index: 0 night operation, 1 energy saving, 2 soft cooling.
  void set_function_switch(uint8_t index, switch_::Switch *sw) { function_switch_[index] = sw; }
  void set_night_operation_resend_interval(uint32_t ms) { night_resend_ms_ = ms; }
  void set_energy_saving_percent_sensor(sensor::Sensor *sensor) { energy_saving_percent_sensor_ = sensor; }
  void write_function(uint8_t index, bool on);
#endif
  // Hint from another board's setting_mode; status is the provider's
  // packet_transport status sensor (optional).
  void set_setting_mode_hint(binary_sensor::BinarySensor *hint);
  void set_setting_mode_hint_status(binary_sensor::BinarySensor *status) { setting_mode_hint_status_ = status; }
  void note_setting_mode_hint_update() {
    hint_update_ms_ = millis();
    hint_updated_ = true;
  }
  // HM monitor temperatures: whole °F (UL models, default) or whole °C.
  void set_monitor_temperature_unit(uint8_t unit) { monitor_unit_ = static_cast<MonitorUnit>(unit); }
  void set_monitor_temperature_celsius(bool celsius) {
    monitor_unit_ = celsius ? MonitorUnit::CELSIUS : MonitorUnit::FAHRENHEIT;
  }
  // monitor_code_table: vrf_u_series scales unscaled codes from the u-series
  // service manual's table; none (default) decodes only TA and TCJ.
  void set_monitor_code_table_vrf(bool vrf) { monitor_code_table_vrf_ = vrf; }
  // Range of the TA the regular temperature report may use, °C; default 0-45.
  void set_intake_air_valid_range(float min, float max) {
    intake_air_valid_min_ = min;
    intake_air_valid_max_ = max;
  }
  // Optional valid range (published units) for the last added `sensors:` entry.
  void set_last_polled_sensor_valid_range(float min, float max) {
    if (!polled_sensors_.empty()) {
      polled_sensors_.back().valid_min = min;
      polled_sensors_.back().valid_max = max;
    }
  }
  bool is_tu2c_registration_ack_(const DataFrame *frame) const;
  bool is_tu2c_registration_query_(const DataFrame &frame) const;
  bool is_announce_ack_frame_(const DataFrame *frame) const;
  // Normal/HM registration: the 2 s announce tick.
  void registration_tick_();
  // Commands wait for the announce's ACK, but not for ever: an indoor unit
  // accepts them from a remote it never answered.
  bool awaiting_registration_() const {
    return !announce_ack_received_ && millis() - boot_millis_ < INITIAL_FRAME_SEND_BLOCK_MILLIS * 2;
  }
  std::vector<uint8_t> hm_announce_frame_() const;
  DataFrame classic_announce_frame_() const;
  void hm_announce_step_(uint32_t now);
  bool announce_waiting_(bool drop);
  void restart_announce_rounds_();
  // The HM wire bytes for a queued classic-layout frame, or empty if it goes
  // out as it is.
  static std::vector<uint8_t> hm_wire_from_classic_(const DataFrame &frame);
  void log_master_query_(const DataFrame *frame);
  bool is_presence_probe_(const DataFrame *frame) const {
    return frame->data_length == 2 && frame->data[0] == this->command_mode_write_ && frame->data[1] == 0x08 &&
           frame->dest >= 0x40 && frame->dest <= 0x4F;
  }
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
  void send_sensor_query(uint8_t sensor_id, ReadSource source = ReadSource::MONITOR); // Send sensor query for a specific sensor ID
  // `mode` is a MonitorScale (HM only); `scale` is the numeric factor other
  // formats apply, and HM applies on top of the AUTO scale.
  void add_polled_sensor(uint8_t id, float scale, uint32_t interval_ms, sensor::Sensor *sensor, uint8_t mode = 0,
                         ReadSource source = ReadSource::MONITOR, uint8_t first_byte = 0, uint8_t byte_count = 0);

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
  // Parity or framing error flagged by hardware UART0 since the last call.
  // Errors between two calls count as one event. Virtual for the host tests.
  virtual bool take_rx_error_();
  void check_rx_error_(bool during_tx);
  void publish_rx_error_events_();
  // TX echo counter. It only counts: nothing is resent, held or dropped.
  void track_tx_echo_(const uint8_t *bytes, size_t size);
  void match_tx_echo_(const DataFrame &received);
  void expire_tx_echoes_();
#if TOSHIBA_AB_RAW_LOG
  void flush_raw_log_();
  void raw_log_wait_byte_(uint8_t byte);
  void raw_log_frame_done_();
  void raw_log_tx_(const uint8_t *bytes, size_t size);
  bool raw_log_enabled_() const;
#endif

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
  bool begin_remote_error_autoreset_();
  void update_remote_error_(bool active);
  void update_estia_demand_(uint8_t ai1, uint8_t ai2, uint8_t ai3);
  void update_estia_first_gen_fault_(uint8_t code);
  // HM check codes (check_code.cpp).
  static constexpr int16_t HM_CHECK_CODE_UNHEARD = -1, HM_CHECK_CODE_UNNAMED = 0x100;
  bool observe_hm_check_code_(const DataFrame *frame);
  void observe_hm_check_marker_(const DataFrame *frame);
  void set_hm_check_code_(int16_t code);
  uint32_t intake_air_age_ms_() const;
  void invalidate_estia_first_gen_fault_();
  DataFrame make_estia_first_gen_fault_query_() const;
  bool is_own_tx_echo_(const DataFrame *f) const; //used to filter echo after sending frame
  void remember_tx_frame_for_echo_(const uint8_t *bytes, size_t size, bool tu2c);
  bool build_echo_frame_(const uint8_t *bytes, size_t size, bool tu2c, DataFrame &out) const;
  static bool same_wire_frame_(const DataFrame &received, const DataFrame &sent);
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

  // Field-setting session guard (setting_mode.cpp), opt-in, Normal/HM only.
  enum class SettingGuard : uint8_t { IDLE = 0, IN_SESSION = 1, EXITED = 2, SETTLING = 3 };
  SettingGuard setting_guard_{SettingGuard::IDLE};
  bool setting_guard_enabled_{false};
  bool setting_guard_a3_only_{false};
  bool setting_guard_ever_cleared_{false};
  bool monitor_busy_{false};
  bool setting_session_seen_{false};  // a session frame was seen on this bus since boot
  uint32_t setting_guard_since_ms_{0};
  uint32_t setting_guard_phase_ms_{0};
  uint32_t setting_guard_cleared_ms_{0};
  bool exit_report_retry_{false};  // one more report if no status follows the exit marker
  uint32_t setting_mode_settle_ms_{60000};
  uint32_t monitor_busy_since_ms_{0};
  binary_sensor::BinarySensor *setting_mode_binary_sensor_{nullptr};
  bool setting_guard_applies_() const;
  bool setting_guard_active_() const { return this->setting_guard_ != SettingGuard::IDLE; }
  bool monitor_busy_active_(uint32_t now) const;
  void publish_setting_mode_(bool active);
  void observe_setting_session_(const DataFrame *frame);
  void setting_guard_enter_(const char *trigger);
  void setting_guard_exit_marker_(const char *source);
  void setting_guard_status_seen_();
  void setting_guard_tick_(uint32_t now);
  void setting_guard_clear_(uint32_t now, bool settled);
  void note_monitor_busy_(uint8_t id, ReadSource source = ReadSource::MONITOR);


#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
  // The scan engine (monitor_scan.cpp), Normal/HM only, for monitor_scan and
  // snapshot. No per-number table: each one is logged as it finishes. Replies
  // carry no number, so a reply is credited to scan_.code only while a question
  // is outstanding.
  struct MonitorScan {
    bool active{false};
    bool awaiting{false};  // question sent, no reply or timeout yet
    bool retried{false};   // this number already asked a second time
    bool dirty{false};     // progress text needs publishing
    bool missed{false};    // an attempt at this number got no answer
    uint8_t end{0};        // 0 running or never run, 1 done, 2 aborted, 3 refused
    uint8_t silent{0};     // numbers in a row without an answer
    uint8_t jitter_ms{0};  // snapshot: added to the quiet time, new per question
    ScanKind kind{ScanKind::MONITOR};
    ReadSource source{ReadSource::MONITOR};  // of the number being asked
    const char *abort_reason{nullptr};       // string literal
    uint8_t first{0x00};
    uint8_t last{0xFE};  // 0xFF is a command (clears the check code) and is skipped
    uint16_t code{0};    // the number being asked
    uint16_t index{0}, total{0};
    uint16_t answered{0}, a2{0}, a3{0}, timeouts{0}, other{0};
    uint32_t started_ms{0};
    uint32_t query_ms{0};
    uint32_t next_ms{0};
    uint32_t ta_age_ms{0};  // age of the last TA at the start, held for the scan
    uint32_t reply_timeout_ms{MONITOR_SCAN_REPLY_TIMEOUT_MS};
    uint32_t spacing_ms{MONITOR_QUERY_SPACING_MS};
    climate::ClimateMode mode{climate::CLIMATE_MODE_OFF};  // as last logged
    float setpoint{NAN};
#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
    // Memory scan: the source is E8 for the indoor unit, OUTDOOR_E8 for the other.
    uint16_t memory_first{0}, memory_last{0};
    uint32_t memory_next{0};  // the next address; past FFFF at the very end
    uint16_t memory_at{0};    // the address and length being asked
    uint8_t memory_want{0};
    uint8_t memory_size{0};   // bytes per read, once found
    uint8_t memory_check{0};  // the size check's question; MEMORY_SCANNING after it
    uint8_t memory_try{0};    // which size it is trying
    uint8_t start_bytes[2]{}, end_bytes[2]{};
    uint16_t refused_run{0};  // addresses in a row
#endif
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
    bool paused{false};        // max_pause: normal polling runs meanwhile
    uint32_t running_ms{0};    // the start, or the end of the last break
    uint32_t paused_ms{0};     // when this break began
#endif
  } scan_;
#ifdef USE_TOSHIBA_AB_SCAN_QUIET
  uint32_t scan_quiet_ms_{0};  // 0: the usual quiet time and spacing
#endif
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
  uint32_t scan_max_pause_ms_{0};  // 0: no breaks
  bool scan_break_tick_(uint32_t now);
  void scan_break_begin_(uint32_t now);
#endif
#ifdef USE_TOSHIBA_AB_MEMORY_SCAN
  static constexpr uint8_t MEMORY_SCANNING = 3;
  void memory_begin_();
  void memory_load_();
  void send_memory_query_();
  bool memory_answer_(const DataFrame *frame);
  void memory_result_(ReadStatus status, const uint8_t *bytes);
  void memory_size_check_(ReadStatus status, const uint8_t *bytes);
  uint32_t memory_estimate_s_() const;
#endif
  uint16_t scan_left_() const;
  const char *scan_title_() const;
  // Regular polling is held: a scan is running, and not on a break.
  bool scan_holds_queue_() const {
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
    return this->scan_.active && !this->scan_.paused;
#else
    return this->scan_.active;
#endif
  }
  // May a question join the queue now? With max_pause also while the queue is
  // held, so that what came due meanwhile is asked in the next break.
  bool scan_queue_open_() const {
#ifdef USE_TOSHIBA_AB_SCAN_PAUSE
    if (this->scan_max_pause_ms_ != 0 && this->scan_.kind != ScanKind::SNAPSHOT)
      return true;
#endif
    return !this->scan_.active;
  }
  // The quiet time before the running scan's question; 0: the usual rules.
  uint32_t scan_quiet_() const {
#ifdef USE_TOSHIBA_AB_SNAPSHOT
    if (this->scan_.kind == ScanKind::SNAPSHOT)
      return this->snapshot_quiet_ms_;
#endif
#ifdef USE_TOSHIBA_AB_SCAN_QUIET
    return this->scan_quiet_ms_;
#else
    return 0;
#endif
  }
  text_sensor::TextSensor *scan_progress_{nullptr};
  // send_raw_frame from YAML: a DN scan asks this way, so no scan or snapshot
  // starts within SCAN_AFTER_RAW_MS of the last one.
  static constexpr uint32_t SCAN_AFTER_RAW_MS = 10000;
  uint32_t raw_frame_ms_{0};
  bool raw_frame_seen_{false};
  bool raw_frame_recent_();
  void raw_frame_from_yaml_(bool queued, const char *frame);
  bool scan_fault_() const;
  bool scan_not_registered_() const;
  const char *scan_refusal_(ScanKind kind);
  bool start_scan_(ScanKind kind);
  bool scan_load_(uint16_t index);
  bool monitor_scan_tick_(uint32_t now, bool bus_can_send, bool rx_pending = false);
  void monitor_scan_reply_(const DataFrame *frame);
  void scan_answer_(ReadStatus status, const uint8_t *bytes, uint8_t len);
  void scan_no_answer_(uint32_t now);
  void monitor_scan_finish_code_(uint32_t now, bool busy = false, bool answered = false);
  void monitor_scan_abort_(const char *reason);
  void scan_close_(uint8_t end, const char *why);
  void scan_finish_list_(const char *why);
  void scan_log_state_(const char *when);
  void monitor_scan_publish_progress_();
#endif
#ifdef USE_TOSHIBA_AB_SNAPSHOT
  static constexpr uint32_t SNAPSHOT_FIRST_AFTER_BOOT_MS = 120000;
  std::vector<uint8_t> snapshot_lists_[3];  // by ReadSource
  switch_::Switch *snapshot_switch_{nullptr};
  uint32_t snapshot_interval_ms_{3600000};
  uint32_t snapshot_quiet_ms_{500};
  uint32_t snapshot_turn_ms_{0};
  static constexpr uint32_t SNAPSHOT_HELD_RETRY_MS = 60000;
  bool hourly_on_{false};
  bool hourly_first_{false};
  bool hourly_held_{false};  // this turn waits for a scan or a DN scan to end
  void snapshot_tick_(uint32_t now);
#endif
#ifdef TOSHIBA_AB_QUIET_SEND
  uint32_t last_rx_byte_ms_{0};
  bool quiet_bus_free_(bool rx_pending) const;
  bool scan_step_(bool bus_can_send, bool rx_pending);
#endif

  // Power restore after a setting session (setting_mode.cpp).
  enum class RestoreReason : uint8_t { SNAPSHOT = 0, HINT = 1, INFERRED = 2 };
  bool restore_power_enabled_{false};
  bool restore_power_switch_on_{true};
  bool snapshot_valid_{false};
  bool snapshot_on_{false};
  RestoreReason snapshot_reason_{RestoreReason::SNAPSHOT};
  bool local_exit_seen_{false};    // local 10/62 or 95/98 during this guard
  bool restore_pending_{false};    // send at the next normal clear
  bool restore_in_flight_{false};  // sent, awaiting ACK and status power 1
  bool restore_acked_{false};
  bool restore_reentered_{false};  // re-entered the guard once after no ACK / A3
  uint8_t restore_attempts_{0};
  uint32_t restore_sent_ms_{0};
  bool unit_power_known_{false};
  bool unit_power_on_{false};
  bool unit_off_seen_{false};
  uint32_t unit_off_ms_{0};  // last on->off change in status
  bool commanded_off_seen_{false};
  uint32_t commanded_off_ms_{0};  // last 0x41 power-off on the bus or from HA
  uint32_t uncommanded_off_window_ms_{20UL * 60UL * 1000UL};
  switch_::Switch *restore_power_switch_{nullptr};
#ifdef USE_TOSHIBA_AB_SETPOINT_LIMITS
  // Index 0 cool and dry, 1 heat.
  float limit_min_[2]{NAN, NAN};
  float limit_max_[2]{NAN, NAN};
  bool enforce_limits_on_status_{false};
  bool limits_seen_{false};
  float limits_seen_target_{NAN};
  uint8_t limits_seen_mode_{0};
  uint8_t limits_seen_power_{0};
  uint32_t limits_seen_ms_{0};
  bool limits_corrected_{false};
  uint32_t limits_corrected_ms_{0};
  // Clamps `target` to the limits of the mode; true if it changed. `which`
  // names the violated option for the log.
  bool clamp_setpoint_(uint8_t power, uint8_t mode, float *target, const char **which) const;
  void limits_tick_(uint32_t now);
#endif
#ifdef USE_TOSHIBA_AB_FUNCTIONS
  void functions_setup_();
  void functions_tick_(uint32_t now);
  void function_frame_seen_(const DataFrame *frame);
  void function_status_seen_(const DataFrame *frame);
  void function_set_(uint8_t index, bool on);
  void function_command_acked_(const DataFrame &frame);
  void function_command_failed_(const DataFrame &frame);
  void function_confirm_(uint8_t index, bool on);
  bool function_readback_held_(uint8_t index) const;
  bool function_stale_(const DataFrame &frame) const;
  switch_::Switch *function_switch_[3]{nullptr, nullptr, nullptr};
  // Last command sent or seen on the bus.
  bool function_known_[3]{false, false, false};
  bool function_on_[3]{false, false, false};
  // What the unit last confirmed: an ACK, another remote's frame or its status.
  bool function_confirmed_known_[3]{false, false, false};
  bool function_confirmed_on_[3]{false, false, false};
  bool function_pending_[3]{false, false, false};  // own command not yet ACKed or given up
  uint32_t function_changed_ms_[3]{0, 0, 0};       // last command sent, ACKed or seen
  uint32_t night_resend_ms_{0};
  uint32_t night_on_ms_{0};  // last night-operation "on" seen on the bus or sent
  sensor::Sensor *energy_saving_percent_sensor_{nullptr};
  ESPPreferenceObject energy_saving_percent_pref_;
#endif
  // setting_mode_hint: a mirror of another board's setting_mode.
  binary_sensor::BinarySensor *setting_mode_hint_{nullptr};
  binary_sensor::BinarySensor *setting_mode_hint_status_{nullptr};
  uint32_t hint_update_ms_{0};
  bool hint_updated_{false};
  bool hint_usable_{false};
  void take_power_snapshot_(RestoreReason reason, uint32_t now);
  void infer_power_snapshot_(uint32_t now);
  void observe_power_(const DataFrame *frame, bool from_master);
  void finish_setting_session_(uint32_t now, bool settled);
  void send_power_restore_(uint32_t now);
  void restore_not_acknowledged_(const char *why);
  void cancel_power_restore_(const char *reason);
  void restore_tick_(uint32_t now);
  bool hint_usable_now_(uint32_t now) const;
  void on_setting_mode_hint_(bool on);
  void setting_mode_tick_(uint32_t now);
  // Last published states; empty until the first decoded value, so that
  // value is published even when it is false (otherwise HA shows Unknown).
  optional<bool> filter_alert_state_;
  void publish_filter_alert_(bool alert);
  // Read-only extras decoded from 0x1C STATUS and 0x58 EXTENDED STATUS. Each
  // is published on its first value and then only on change.
  void decode_status_extras_(const DataFrame *frame, bool extended);
  binary_sensor::BinarySensor *mode_conflict_binary_sensor_{nullptr};
  optional<bool> mode_conflict_state_;
  binary_sensor::BinarySensor *preheating_binary_sensor_{nullptr};
  optional<bool> preheating_state_;
  // Read-only louvre state (separate from the writable wall_mounted_louvre select).
  void decode_louver_broadcast_(const DataFrame *frame);
  void publish_louver_(uint8_t position);
  binary_sensor::BinarySensor *louver_swing_binary_sensor_{nullptr};
  optional<bool> louver_swing_state_;
  sensor::Sensor *louver_position_sensor_{nullptr};
  optional<uint8_t> louver_position_state_;
  sensor::Sensor *fan_step_sensor_{nullptr};
  optional<uint8_t> fan_step_state_;
  // Room temperature another wired remote reports in its 0x55 frames.
  void publish_remote_sensor_temperature_(uint8_t raw);
  sensor::Sensor *remote_sensor_temperature_sensor_{nullptr};
  optional<uint8_t> remote_sensor_temperature_raw_;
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
  sensor::Sensor *rx_error_events_sensor_{nullptr};
  sensor::Sensor *rx_error_events_tx_sensor_{nullptr};
  uint32_t rx_error_events_{0};
  uint32_t rx_error_events_tx_{0};
  struct PendingEcho {
    DataFrame frame;  // in the form the reader will hand it back
    uint32_t sent_ms;
  };
  static const size_t MAX_PENDING_ECHOES = 4;
  sensor::Sensor *tx_echo_mismatches_sensor_{nullptr};
  std::vector<PendingEcho> pending_echoes_;  // oldest first; empty unless the sensor is set
  uint32_t tx_echo_mismatches_{0};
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
  // UNHEARD after boot, 0 none, a code, or UNNAMED (marker set, code not heard).
  int16_t hm_check_code_{HM_CHECK_CODE_UNHEARD};
  bool estia_first_gen_fault_refresh_pending_{true};
  bool estia_first_gen_master_online_{false};
  optional<bool> remote_error_active_;
  uint8_t remote_error_autoreset_attempts_{0};
  bool remote_error_autoreset_give_up_logged_{false};

  // E8 reads: the question, and the master's 18 and 1A frames, before
  // process_sensor_value_() sees a 1A.
  void send_e8_query_(uint8_t id, ReadSource source);
  void process_sensor_answer_(const DataFrame *frame);
  bool take_e8_answer_(const DataFrame *frame);
  void publish_e8_value_(uint8_t id, ReadSource source, const uint8_t *bytes, uint8_t len);
  bool e8_refused_();
  bool e8_refused_logged_{false};
  // rx handler for 0x1A (sensor) replies (called from process_received_data)
  void process_sensor_value_(const DataFrame *frame);
  void publish_dhw_current_temperature_(float temperature);
  void publish_estia_zone1_state_(bool zone1_on, bool is_cooling, bool is_heating, bool automatik,
                                  float setpoint);
  std::vector<PolledSensor> polled_sensors_;
  void publish_polled_sensor_value_(uint8_t id, uint16_t raw, bool signed_value = false);
  void publish_polled_sensor_state_(uint8_t id, float value);
  void publish_hm_monitor_value_(uint8_t id, uint16_t raw);
  MonitorBackoff *monitor_backoff_(uint8_t id, ReadSource source = ReadSource::MONITOR);
  MonitorBackoff intake_air_backoff_;
  float intake_air_valid_min_{0.0f};
  float intake_air_valid_max_{45.0f};
  float intake_air_held_{NAN};      // a jump awaiting confirmation
  uint32_t intake_air_good_ms_{0};  // when intake_air_temperature_ was accepted
  bool intake_air_rejecting_{false};
  bool accept_intake_air_(float value, uint16_t raw);
  bool accept_polled_value_(PolledSensor &ps, float value, uint32_t raw, bool sentinel);
  // A 0x1A with status 0x14 answers an outdoor DN (field setting) read, sent as a raw frame. It is never the
  // reply to a monitor query.
  bool is_dn_reply_(const DataFrame *frame) const {
    return frame->data_length >= 7 && frame->data[0] == this->command_mode_write_ && frame->data[1] == 0xEF &&
           frame->data[2] == this->command_mode_write_ && frame->data[3] == 0x00 && frame->data[4] == 0x14;
  }
  void note_sensor_not_available_(uint8_t id, ReadSource source = ReadSource::MONITOR);
  // Sensor IDs whose "not available" (A2) reply has been logged once.
  bool always_report_temperature_{false};
  float intake_air_temperature_{NAN};
  MonitorUnit monitor_unit_{MonitorUnit::LEGACY};
  bool monitor_code_table_vrf_{false};
  sensor::Sensor *intake_air_temperature_sensor_{nullptr};
  uint8_t tu2c_monitor_query_id_{0xFF};
  uint8_t tu2c_monitor_requester_{0xFF};



  // Tracks the last sensor ID we queried via 0x17 (for short 0x1A replies)
  uint8_t last_sensor_query_id_{0xFF};     // 0xFF = invalid / none
  ReadSource last_sensor_query_source_{ReadSource::MONITOR};  // valid while outstanding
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
  // it on the object — zero heap, ~66 bytes total.
  static constexpr size_t MAX_PENDING_SENSOR_QUERIES = 32;
  static_assert((MAX_PENDING_SENSOR_QUERIES & (MAX_PENDING_SENSOR_QUERIES - 1)) == 0,
                "MAX_PENDING_SENSOR_QUERIES must be a power of two");
  std::array<uint8_t, MAX_PENDING_SENSOR_QUERIES> pending_sensor_queries_{};
  std::array<ReadSource, MAX_PENDING_SENSOR_QUERIES> pending_sources_{};  // same slots
  uint8_t pending_head_{0};
  uint8_t pending_count_{0};
  // TX back-pressure threshold reused from the original sensor-query
  // gating; sensor queries are throttled when the write queue is this
  // deep so we don't pile commands behind a slow bus.
  static constexpr size_t WRITE_QUEUE_THROTTLE = 3;
  // Whether send_command() would drop a question now.
  bool query_send_blocked_() const;
  // The 1 s timer's part: a question that got no answer is given up.
  void sensor_query_timeout_tick_();
  bool enqueue_sensor_query_(uint8_t id, ReadSource source = ReadSource::MONITOR);
  // The queue itself: false for a question that is already waiting or doesn't fit.
  bool push_sensor_query_(uint8_t id, ReadSource source);
  bool query_waiting_(uint8_t id, ReadSource source) const;
#ifdef USE_TOSHIBA_AB_WATCH
  struct Watched {
    uint8_t number;
    ReadSource source;
    bool due;  // its turn came: the next answer is logged
  };
  std::vector<Watched> watched_;
  switch_::Switch *watch_switch_{nullptr};
  uint32_t watch_interval_ms_{60000};
  uint32_t watch_next_ms_{0};
  uint16_t watch_index_{0};
  bool watch_on_{false};
  void watch_tick_(uint32_t now);
  void watch_answer_(ReadSource source, uint8_t number, ReadStatus status, const uint8_t *bytes, uint8_t len);
  void watch_monitor_answer_(const DataFrame *frame);
#endif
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
  // HM bus announce rounds (hm_announce_step_()): HM_ANNOUNCES_PER_ROUND in HM,
  // then as many classic ones.
  static constexpr uint8_t HM_ANNOUNCES_PER_ROUND = 3;
  static constexpr uint32_t HM_ANNOUNCE_SPACING_MS = 1000;
  static constexpr uint32_t CLASSIC_ANNOUNCE_SPACING_MS = 750;
  static constexpr uint32_t ANNOUNCE_ROUND_PAUSE_MS = 5000;     // for the first 80 s
  static constexpr uint32_t ANNOUNCE_SLOW_ROUND_MS = 30000;     // after that, start to start
  uint32_t announce_ms_{0};        // when the last announce left the queue
  uint32_t announce_round_ms_{0};  // when this round started
  uint8_t announce_attempt_{0};    // announces queued in this round
  bool announcing_{false};
  bool announce_busy_logged_{false};
  // frame_format: auto: a CRC-valid A0:00 frame has been seen since boot.
  bool hm_frame_seen_{false};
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
  bool hm_transmit_framing_{false};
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

#if TOSHIBA_AB_RAW_LOG
  // Last so it does not move other members to larger offsets.
  uint32_t raw_log_last_ms_{0};
  RawLogQueue raw_queue_;
#endif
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

#ifdef USE_TOSHIBA_AB_FUNCTIONS
class ToshibaAbFunctionSwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbFunctionSwitch(ToshibaAbClimate *climate, uint8_t index) : climate_(climate), index_(index) {}

 protected:
  void write_state(bool state) override { this->climate_->write_function(this->index_, state); }
  ToshibaAbClimate *climate_;
  uint8_t index_;
};
#endif

#ifdef USE_TOSHIBA_AB_SNAPSHOT
class ToshibaAbSnapshotButton : public button::Button {
 public:
  explicit ToshibaAbSnapshotButton(ToshibaAbClimate *climate) : climate_(climate) {}

 protected:
  void press_action() override { climate_->start_snapshot(); }
  ToshibaAbClimate *climate_;
};
#endif

#if defined(USE_TOSHIBA_AB_WATCH) || defined(USE_TOSHIBA_AB_SNAPSHOT)
// A switch the component only reads (watch, snapshot).
class ToshibaAbReadSwitch : public switch_::Switch, public Component {
 protected:
  void write_state(bool state) override { this->publish_state(state); }
};
#endif

class ToshibaAbRestorePowerSwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbRestorePowerSwitch(ToshibaAbClimate *climate) { climate_ = climate; }

 protected:
  void write_state(bool state) override;
  ToshibaAbClimate *climate_;
};

#ifdef USE_TOSHIBA_AB_MONITOR_SCAN
class ToshibaAbMonitorScanButton : public button::Button {
 public:
  ToshibaAbMonitorScanButton(ToshibaAbClimate *climate, bool stop) : climate_(climate), stop_(stop) {}

 protected:
  void press_action() override {
    if (stop_)
      climate_->stop_monitor_scan();
    else
      climate_->start_monitor_scan();
  }
  ToshibaAbClimate *climate_;
  bool stop_;
};

class ToshibaAbE8ScanButton : public button::Button {
 public:
  ToshibaAbE8ScanButton(ToshibaAbClimate *climate, ReadSource source) : climate_(climate), source_(source) {}

 protected:
  void press_action() override { climate_->start_e8_scan(source_); }
  ToshibaAbClimate *climate_;
  ReadSource source_;
};
#endif

class ToshibaAbReadOnlySwitch : public switch_::Switch, public Component {
 public:
  ToshibaAbReadOnlySwitch(ToshibaAbClimate *climate) { climate_ = climate; }
 protected:
  void write_state(bool state) override;
  ToshibaAbClimate *climate_;
};

}  // namespace toshiba_ab


}  // namespace esphome
