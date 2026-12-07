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
    // should use the number entity.
    template<typename... Ts> class ToshibaAbReadDnAction : public Action<Ts...> {
     public:
      ToshibaAbReadDnAction(ToshibaAbClimate *climate) : climate_(climate) {}

      TEMPLATABLE_VALUE(uint16_t, code)
      void set_result_text_sensor(text_sensor::TextSensor *sensor) { result_text_sensor_ = sensor; }

      void play(const Ts &... x) override {
        const uint16_t code = this->code_.value(x...);
        if (!this->climate_->read_estia_r32_dn(code, [this, code](bool success, uint8_t current,
                                                                 uint8_t maximum, uint8_t minimum) {
              char text[96];
              if (success) {
                std::snprintf(text, sizeof(text), "DN%03X = %d (raw %u, max %d, min %d)", code,
                              static_cast<int>(static_cast<int8_t>(current)), current,
                              static_cast<int>(static_cast<int8_t>(maximum)),
                              static_cast<int>(static_cast<int8_t>(minimum)));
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

    // One-shot diagnostic service-code writes. Values use the raw byte range;
    // negative signed values are accepted and written as two's complement.
    template<typename... Ts> class ToshibaAbWriteDnAction : public Action<Ts...> {
     public:
      ToshibaAbWriteDnAction(ToshibaAbClimate *climate) : climate_(climate) {}

      TEMPLATABLE_VALUE(uint16_t, code)
      TEMPLATABLE_VALUE(int, value)
      void set_result_text_sensor(text_sensor::TextSensor *sensor) { result_text_sensor_ = sensor; }

      void play(const Ts &... x) override {
        const uint16_t code = this->code_.value(x...);
        const int value = this->value_.value(x...);
        if (value < -128 || value > 255) {
          char text[48];
          std::snprintf(text, sizeof(text), "DN%03X value %d out of range", code, value);
          ESP_LOGW("tcc_link.dn", "%s", text);
          if (this->result_text_sensor_ != nullptr)
            this->result_text_sensor_->publish_state(text);
          return;
        }
        const bool accepted = this->climate_->write_estia_r32_dn(code, static_cast<uint8_t>(value));
        char text[64];
        std::snprintf(text, sizeof(text), "DN%03X=%d write %s", code, value, accepted ? "sent" : "rejected");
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
