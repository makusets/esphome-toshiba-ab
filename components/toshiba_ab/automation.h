#pragma once

#include "esphome/core/component.h"
#include "esphome/core/automation.h"
#include "toshiba_ab.h"
#include <cstdio>

namespace esphome
{
  namespace toshiba_ab
  {

    class ToshibaAbOnDataReceivedTrigger : public Trigger<std::vector<uint8_t>>
    {
    public:
      ToshibaAbOnDataReceivedTrigger(ToshibaAbClimate *climate)
      {
        climate->add_on_data_received_callback(
            [this](const struct DataFrame *frame)
            {
              this->trigger(frame->get_data());
            });
      }
    };

    template<typename... Ts> class ToshibaAbSendRawFrameAction : public Action<Ts...> {
     public:
      ToshibaAbSendRawFrameAction(ToshibaAbClimate *climate) : climate_(climate) {}

      TEMPLATABLE_VALUE(std::string, frame)

      void play(const Ts &... x) override {
        this->climate_->send_raw_frame_from_text(this->frame_.value(x...));
      }

     protected:
      ToshibaAbClimate *climate_;
    };

    // One-shot diagnostic service-code reads. The optional result text sensor
    // receives a formatted current/max/min string; without it the result is
    // only logged. This is for arbitrary codes and scripts; configured codes
    // should use the number entity. The template returns a decimal int; validate
    // it before narrowing so a negative or wrapped value cannot alias a code.
    template<typename... Ts> class ToshibaAbReadDnAction : public Action<Ts...> {
     public:
      ToshibaAbReadDnAction(ToshibaAbClimate *climate) : climate_(climate) {}

      TEMPLATABLE_VALUE(int, code)
      void set_result_text_sensor(text_sensor::TextSensor *sensor) { result_text_sensor_ = sensor; }

      void play(const Ts &... x) override {
        const int raw_code = this->code_.value(x...);
        if (raw_code < 0 || raw_code > 0x0FFF) {
          char text[48];
          std::snprintf(text, sizeof(text), "DN code %d out of range", raw_code);
          ESP_LOGW("tcc_link.dn", "%s", text);
          if (this->result_text_sensor_ != nullptr)
            this->result_text_sensor_->publish_state(text);
          return;
        }
        const uint16_t code = static_cast<uint16_t>(raw_code);
        if (!this->climate_->read_estia_r32_dn(code, [this, code](bool success, uint8_t current,
                                                                 uint8_t maximum, uint8_t minimum) {
              char text[96];
              if (success) {
                // Known writable unsigned codes are shown unsigned. Other
                // diagnostic codes retain the previous signed interpretation,
                // which is how the service manual prints codes such as A1.
                const bool is_signed = !ToshibaAbClimate::is_estia_r32_dn_writable(code) ||
                                       ToshibaAbClimate::is_estia_r32_dn_signed(code);
                auto display = [is_signed](uint8_t value) {
                  return is_signed ? static_cast<int>(static_cast<int8_t>(value))
                                   : static_cast<int>(value);
                };
                std::snprintf(text, sizeof(text), "DN%03X = %d (raw %u, max %d, min %d)", code,
                              display(current), current, display(maximum), display(minimum));
              } else {
                std::snprintf(text, sizeof(text), "DN%03X read failed", code);
              }
              ESP_LOGI("tcc_link.dn", "%s", text);
              if (this->result_text_sensor_ != nullptr)
                this->result_text_sensor_->publish_state(text);
            })) {
          char text[48];
          std::snprintf(text, sizeof(text), "DN%03X read rejected", code);
          ESP_LOGW("tcc_link.dn", "%s", text);
          if (this->result_text_sensor_ != nullptr)
            this->result_text_sensor_->publish_state(text);
        }
      }

     protected:
      ToshibaAbClimate *climate_;
      text_sensor::TextSensor *result_text_sensor_{nullptr};
    };

    // One-shot diagnostic service-code writes. Values use the signed/unsigned
    // numeric range of the selected code; negative values are written as two's
    // complement. The action reports queue acceptance immediately and publishes
    // the final verified/failed result after the ACK and fresh readback.
    template<typename... Ts> class ToshibaAbWriteDnAction : public Action<Ts...> {
     public:
      ToshibaAbWriteDnAction(ToshibaAbClimate *climate) : climate_(climate) {}

      TEMPLATABLE_VALUE(int, code)
      TEMPLATABLE_VALUE(int, value)
      void set_result_text_sensor(text_sensor::TextSensor *sensor) { result_text_sensor_ = sensor; }

      void play(const Ts &... x) override {
        const int raw_code = this->code_.value(x...);
        const int value = this->value_.value(x...);
        if (raw_code < 0 || raw_code > 0x0FFF) {
          char text[56];
          std::snprintf(text, sizeof(text), "DN code %d out of range", raw_code);
          ESP_LOGW("tcc_link.dn", "%s", text);
          if (this->result_text_sensor_ != nullptr)
            this->result_text_sensor_->publish_state(text);
          return;
        }
        const uint16_t code = static_cast<uint16_t>(raw_code);
        if (value < -128 || value > 255) {
          char text[48];
          std::snprintf(text, sizeof(text), "DN%03X value %d out of range", code, value);
          ESP_LOGW("tcc_link.dn", "%s", text);
          if (this->result_text_sensor_ != nullptr)
            this->result_text_sensor_->publish_state(text);
          return;
        }
        const bool accepted = this->climate_->write_estia_r32_dn(
            code, value, [this, code, value](const EstiaR32DnWriteOutcome &outcome) {
              char text[96];
              const bool is_signed = ToshibaAbClimate::is_estia_r32_dn_signed(code);
              auto display = [is_signed](uint8_t raw) {
                return is_signed ? static_cast<int>(static_cast<int8_t>(raw))
                                 : static_cast<int>(raw);
              };
              switch (outcome.result) {
                case EstiaR32DnWriteResult::OK:
                  std::snprintf(text, sizeof(text), "DN%03X=%d write verified (readback %d)", code, value,
                                outcome.has_raw_value ? display(outcome.raw_value) : value);
                  ESP_LOGI("tcc_link.dn", "%s", text);
                  break;
                case EstiaR32DnWriteResult::RANGE:
                  std::snprintf(text, sizeof(text), "DN%03X=%d write rejected: device range %d..%d",
                                code, value, outcome.device_min, outcome.device_max);
                  ESP_LOGW("tcc_link.dn", "%s", text);
                  break;
                case EstiaR32DnWriteResult::READBACK_MISMATCH:
                  std::snprintf(text, sizeof(text), "DN%03X=%d write not applied (readback %d)", code,
                                value, outcome.has_raw_value ? display(outcome.raw_value) : value);
                  ESP_LOGW("tcc_link.dn", "%s", text);
                  break;
                case EstiaR32DnWriteResult::TIMEOUT:
                  std::snprintf(text, sizeof(text), "DN%03X=%d write failed: ACK/readback timeout",
                                code, value);
                  ESP_LOGW("tcc_link.dn", "%s", text);
                  break;
                case EstiaR32DnWriteResult::CANCELLED:
                  std::snprintf(text, sizeof(text), "DN%03X=%d write cancelled", code, value);
                  ESP_LOGW("tcc_link.dn", "%s", text);
                  break;
              }
              if (this->result_text_sensor_ != nullptr)
                this->result_text_sensor_->publish_state(text);
            });
        char text[64];
        std::snprintf(text, sizeof(text), "DN%03X=%d write %s", code, value,
                      accepted ? "queued" : "rejected");
        if (accepted) {
          ESP_LOGI("tcc_link.dn", "%s", text);
        } else {
          ESP_LOGW("tcc_link.dn", "%s", text);
        }
        if (this->result_text_sensor_ != nullptr)
          this->result_text_sensor_->publish_state(text);
      }

     protected:
      ToshibaAbClimate *climate_;
      text_sensor::TextSensor *result_text_sensor_{nullptr};
    };

  } // namespace toshiba_ab
} // namespace esphome
