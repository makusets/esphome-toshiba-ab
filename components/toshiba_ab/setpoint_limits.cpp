// Per-mode setpoint limits for HA commands, and the optional correction of a
// setpoint another remote set outside them. Built only when a limit is
// configured (USE_TOSHIBA_AB_SETPOINT_LIMITS).
#include "toshiba_ab.h"

#ifdef USE_TOSHIBA_AB_SETPOINT_LIMITS
#include <cmath>
#include "esphome/core/log.h"

namespace esphome {
namespace toshiba_ab {

static const char *const TAG = "toshiba_ab.limits";

// Cool and dry use the cool limits, heat the heat limits. Auto has one
// setpoint: its limit is the wider of the two ranges, and a side that either
// range leaves unbounded stays unbounded. Fan only and off have no setpoint.
bool ToshibaAbClimate::clamp_setpoint_(uint8_t power, uint8_t mode, float *target, const char **which) const {
  if (!power || !std::isfinite(*target))
    return false;
  float lo, hi;
  const char *lo_name, *hi_name;
  if (mode == MODE_COOL || mode == MODE_DRY) {
    lo = this->limit_min_[0];
    hi = this->limit_max_[0];
    lo_name = "cool_min_temperature";
    hi_name = "cool_max_temperature";
  } else if (mode == MODE_HEAT) {
    lo = this->limit_min_[1];
    hi = this->limit_max_[1];
    lo_name = "heat_min_temperature";
    hi_name = "heat_max_temperature";
  } else if (mode == MODE_AUTO) {
    lo = (std::isnan(this->limit_min_[0]) || std::isnan(this->limit_min_[1]))
             ? NAN
             : std::fmin(this->limit_min_[0], this->limit_min_[1]);
    hi = (std::isnan(this->limit_max_[0]) || std::isnan(this->limit_max_[1]))
             ? NAN
             : std::fmax(this->limit_max_[0], this->limit_max_[1]);
    lo_name = "the lower of cool/heat_min_temperature";
    hi_name = "the higher of cool/heat_max_temperature";
  } else {
    return false;
  }
  if (std::isfinite(lo) && *target < lo) {
    *target = lo;
    *which = lo_name;
    return true;
  }
  if (std::isfinite(hi) && *target > hi) {
    *target = hi;
    *which = hi_name;
    return true;
  }
  return false;
}

// enforce_setpoint_limits_on_status: one correction when the unit reports a
// setpoint outside the limits (set by another remote), at most one a minute,
// only after the status has been unchanged for 10 s, and never while the
// setting-mode guard or read-only is active.
void ToshibaAbClimate::limits_tick_(uint32_t now) {
  if (!this->enforce_limits_on_status_)
    return;
  const TccState &s = this->tcc_state;
  const bool same = this->limits_seen_ && s.power == this->limits_seen_power_ && s.mode == this->limits_seen_mode_ &&
                    ((std::isnan(s.target_temp) && std::isnan(this->limits_seen_target_)) ||
                     s.target_temp == this->limits_seen_target_);
  if (!same) {
    this->limits_seen_ = true;
    this->limits_seen_power_ = s.power;
    this->limits_seen_mode_ = s.mode;
    this->limits_seen_target_ = s.target_temp;
    this->limits_seen_ms_ = now;
    return;
  }
  if (now - this->limits_seen_ms_ < 10000)
    return;
  if (this->limits_corrected_ && now - this->limits_corrected_ms_ < 60000)
    return;
  if (this->read_only_ || (this->setting_guard_active_() && this->setting_guard_applies_()) ||
      this->last_unconfirmed_command_.has_value() || !this->write_queue_.empty())
    return;
  float limited = s.target_temp;
  const char *which = nullptr;
  if (!this->clamp_setpoint_(s.power, s.mode, &limited, &which))
    return;
  ESP_LOGI(TAG, "Unit reports setpoint %.1f °C %s %s %.1f °C for mode %s; correcting to %.1f °C", s.target_temp,
           limited > s.target_temp ? "below" : "above", which, limited, limit_mode_name(s.mode), limited);
  TccState new_state{tcc_state};
  new_state.target_temp = limited;
  const size_t sent = this->send_new_state(&new_state);
  if (sent > 0) {
    this->limits_corrected_ = true;
    this->limits_corrected_ms_ = now;
  }
}

}  // namespace toshiba_ab
}  // namespace esphome
#endif
