// Function switches sent with opcode2 0x54 (night operation, energy saving,
// soft cooling) and the read-only energy-saving percentage. Built only with a
// `functions:` block (USE_TOSHIBA_AB_FUNCTIONS); Normal and HM only.
#include "toshiba_ab.h"

#ifdef USE_TOSHIBA_AB_FUNCTIONS
#include "esphome/core/log.h"

namespace esphome {
namespace toshiba_ab {

static const char *const TAG = "toshiba_ab.functions";

// The power command's builder (toshiba_ab.cpp).
void write_set_parameter(struct DataFrame *command, uint8_t remote_address, uint8_t master_address,
                         uint8_t command_mode_read, uint8_t opcode2, uint8_t payload[], size_t payload_size);

namespace {
// RBC-AWSU52 captures: 54 <function> <value> 00 00 00. Off is value 00.
struct FunctionInfo {
  uint8_t function;
  uint8_t on_value;
  const char *name;
};
constexpr FunctionInfo FUNCTIONS[3] = {
    {0x04, 0x20, "night operation"},
    {0x01, 0x01, "energy saving"},
    {0x10, 0x80, "soft cooling"},
};
constexpr uint8_t OPCODE2_ENERGY_SAVING_PERCENT = 0x07;  // 11/07 C2 <percent>
constexpr uint8_t ENERGY_SAVING_PERCENT_MARKER = 0xC2;
// The status follows a command within about a second: until then it may still
// show the old state.
constexpr uint32_t READBACK_SETTLE_MS = 3000;
// A command that never got an ACK or a failure (its queue was cleared).
constexpr uint32_t READBACK_PENDING_MAX_MS = 60000;

int function_index(uint8_t function) {
  for (uint8_t i = 0; i < 3; i++)
    if (FUNCTIONS[i].function == function)
      return i;
  return -1;
}
}  // namespace

void ToshibaAbClimate::functions_setup_() {
  if (this->energy_saving_percent_sensor_ != nullptr) {
    this->energy_saving_percent_pref_ = this->energy_saving_percent_sensor_->make_entity_preference<uint8_t>();
    uint8_t percent = 0;
    if (this->energy_saving_percent_pref_.load(&percent) && percent <= 100)
      this->energy_saving_percent_sensor_->publish_state(percent);
  }
}

void ToshibaAbClimate::write_function(uint8_t index, bool on) {
  if (index >= 3)
    return;
  const FrameFormat format = this->data_reader.frame_format();
  // Switches are published only from known state; a refused command puts
  // the last known state back (nothing if there is none yet).
  auto revert = [this, index]() {
    if (this->function_confirmed_known_[index])
      this->function_switch_[index]->publish_state(this->function_confirmed_on_[index]);
  };
  if (format != FrameFormat::NORMAL && format != FrameFormat::HM) {
    ESP_LOGW(TAG, "Function %s needs a Normal or HM bus; command not sent", FUNCTIONS[index].name);
    revert();
    return;
  }
  if (this->setting_guard_active_() && this->setting_guard_applies_()) {
    ESP_LOGW(TAG, "Setting mode active, command not sent");
    revert();
    return;
  }
  const size_t queued = this->write_queue_.size();
  this->function_set_(index, on);
  if (this->write_queue_.size() == queued) {
    revert();
    return;
  }
  // Optimistic: corrected by a failed ACK, or by the next status where it
  // reads the function back.
  this->function_on_[index] = on;
  this->function_known_[index] = true;
  this->function_switch_[index]->publish_state(on);
  if (index == 0 && on)
    this->night_on_ms_ = millis();
}

// The same frame as the power command (opcode2 0x41), with opcode2 0x54 and
// the data <function> <value> 00 00 00.
void ToshibaAbClimate::function_set_(uint8_t index, bool on) {
  uint8_t payload[5] = {FUNCTIONS[index].function, on ? FUNCTIONS[index].on_value : uint8_t(0), 0x00, 0x00, 0x00};
  DataFrame command{};
  write_set_parameter(&command, this->remote_address_, this->master_address_, this->command_mode_read_, OPCODE2_SAVE,
                      payload, sizeof(payload));
  ESP_LOGD(TAG, "Setting %s %s", FUNCTIONS[index].name, on ? "on" : "off");
  const size_t queued = this->write_queue_.size();
  this->send_command(command);
  if (this->write_queue_.size() != queued) {
    this->function_pending_[index] = true;
    this->function_changed_ms_[index] = millis();
  }
}

void ToshibaAbClimate::function_confirm_(uint8_t index, bool on) {
  this->function_confirmed_known_[index] = true;
  this->function_confirmed_on_[index] = on;
}

// While an own command is under way, and shortly after any command, a status
// can still carry the state from before it.
bool ToshibaAbClimate::function_readback_held_(uint8_t index) const {
  return millis() - this->function_changed_ms_[index] <
         (this->function_pending_[index] ? READBACK_PENDING_MAX_MS : READBACK_SETTLE_MS);
}

// The master's ACK of an own command, re-sends included.
void ToshibaAbClimate::function_command_acked_(const DataFrame &frame) {
  if (frame.opcode1 != OPCODE_PARAMETER || frame.data_length < 4 || frame.data[1] != OPCODE2_SAVE)
    return;
  const int index = function_index(frame.data[2]);
  if (index < 0)
    return;
  this->function_pending_[index] = false;
  this->function_changed_ms_[index] = millis();
  this->function_confirm_(index, frame.data[3] != 0);
}

void ToshibaAbClimate::function_command_failed_(const DataFrame &frame) {
  // Not acknowledged: the unit never took it, so go back to what it last
  // confirmed. For a night operation re-send that is still "on".
  const int index = frame.data_length >= 3 ? function_index(frame.data[2]) : -1;
  if (index < 0 || this->function_switch_[index] == nullptr)
    return;
  ESP_LOGW(TAG, "Function %s not acknowledged; switch shows the previous state", FUNCTIONS[index].name);
  this->function_pending_[index] = false;
  this->function_known_[index] = this->function_confirmed_known_[index];
  this->function_on_[index] = this->function_confirmed_on_[index];
  if (this->function_known_[index])
    this->function_switch_[index]->publish_state(this->function_on_[index]);
}

// Any remote's function frame on the bus, acknowledged or not, and the
// energy-saving percentage: <mode> <opcode2> <a> <b> ..., converted HM frames
// included.
void ToshibaAbClimate::function_frame_seen_(const DataFrame *frame) {
  if (frame->opcode1 != OPCODE_PARAMETER || frame->data_length < 4)
    return;
  const uint8_t opcode2 = frame->data[1];
  if (opcode2 == OPCODE2_SAVE && frame->data_length >= 4) {
    const int index = function_index(frame->data[2]);
    if (index < 0 || this->function_switch_[index] == nullptr)
      return;
    const bool on = frame->data[3] != 0;
    // A foreign frame (the board's own is swallowed as an echo) that changes
    // a switch is the new truth: any re-send still queued or retrying with
    // the old value is dropped by function_stale_() when it comes up.
    if (frame->source != this->remote_address_ && (!this->function_known_[index] || this->function_on_[index] != on))
      ESP_LOGD(TAG, "%c%s set %s by remote 0x%02X%s", FUNCTIONS[index].name[0] & ~0x20, FUNCTIONS[index].name + 1,
               on ? "ON" : "OFF", frame->source, index == 0 && !on ? "; re-send stopped" : "");
    this->function_on_[index] = on;
    this->function_known_[index] = true;
    this->function_pending_[index] = false;
    this->function_changed_ms_[index] = millis();
    this->function_confirm_(index, on);
    this->function_switch_[index]->publish_state(on);
    if (index == 0 && on)
      this->night_on_ms_ = millis();
  } else if (opcode2 == OPCODE2_ENERGY_SAVING_PERCENT && frame->data_length >= 4 &&
             frame->data[2] == ENERGY_SAVING_PERCENT_MARKER && frame->data[3] <= 100 &&
             this->energy_saving_percent_sensor_ != nullptr) {
    const uint8_t percent = frame->data[3];
    if (!this->energy_saving_percent_sensor_->has_state() ||
        this->energy_saving_percent_sensor_->state != static_cast<float>(percent)) {
      this->energy_saving_percent_pref_.save(&percent);
    }
    this->energy_saving_percent_sensor_->publish_state(percent);
  }
}

// A function-on frame that would undo a state seen since it was queued: the
// night operation re-send (or an ACK retry of it) behind another remote's OFF.
// Off frames are never dropped.
bool ToshibaAbClimate::function_stale_(const DataFrame &frame) const {
  if (frame.opcode1 != OPCODE_PARAMETER || frame.data_length < 4 || frame.data[1] != OPCODE2_SAVE || frame.data[3] == 0)
    return false;
  const int index = function_index(frame.data[2]);
  return index >= 0 && this->function_switch_[index] != nullptr && this->function_known_[index] &&
         !this->function_on_[index];
}

// Status read-back wins over what the switch shows. Air-handler layout only:
// the block `<pair> <flags> 00 00 <soft cooling> 76 6E` after the target
// temperature, the pair 55 55 or, in cool and fan mode, 33 33. Flags: 0x01
// energy saving, 0x40 night operation. A wall head's status has no such block
// and is not read. The last command is left alone, so resend_interval goes on
// if the unit drops night operation by itself.
void ToshibaAbClimate::function_status_seen_(const DataFrame *frame) {
  if (!frame->is_hm_wrapped())
    return;
  // 0x1C: the pair at data[8]; 0x58 carries the same block two bytes later.
  const uint8_t pair = frame->opcode1 == OPCODE_STATUS ? 8 : 10;
  if (frame->opcode1 != OPCODE_STATUS && frame->opcode1 != OPCODE_EXTENDED_STATUS)
    return;
  if (frame->data_length < pair + 8 || (frame->data[pair] != 0x55 && frame->data[pair] != 0x33) ||
      frame->data[pair + 1] != frame->data[pair] ||
      frame->data[pair + 6] != 0x76 || frame->data[pair + 7] != 0x6E)
    return;
  auto apply = [this](uint8_t index, bool on) {
    if (this->function_switch_[index] == nullptr || this->function_readback_held_(index))
      return;
    this->function_confirm_(index, on);
    this->function_switch_[index]->publish_state(on);
  };
  apply(0, (frame->data[pair + 2] & 0x40) != 0);
  apply(1, (frame->data[pair + 2] & 0x01) != 0);
  // Soft cooling is verified in the 0x1C block only (00 -> 40 and back).
  if (frame->opcode1 == OPCODE_STATUS)
    apply(2, (frame->data[pair + 5] & 0x40) != 0);
}

void ToshibaAbClimate::functions_tick_(uint32_t now) {
  if (this->night_resend_ms_ == 0 || this->function_switch_[0] == nullptr || !this->function_on_[0] ||
      !this->function_known_[0])
    return;
  if (now - this->night_on_ms_ < this->night_resend_ms_)
    return;
  if (this->setting_guard_active_() && this->setting_guard_applies_())
    return;  // retried at the next tick
  const size_t queued = this->write_queue_.size();
  ESP_LOGD(TAG, "Re-sending night operation on");
  this->function_set_(0, true);
  if (this->write_queue_.size() != queued)
    this->night_on_ms_ = now;
}

}  // namespace toshiba_ab
}  // namespace esphome
#endif
