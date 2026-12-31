// SPDX-License-Identifier: GPL-3.0-only
// Part of a fork of esphome-truma_inetbox by Fabian Schmidt - https://github.com/Fabian-Schmidt/esphome-truma_inetbox
// Modified since March 2026. Copyright 2026 Havanti and contributors - https://github.com/havanti/esphome-truma
// Additional term under GPL-3.0 section 7(b) for the parts by Havanti: see NOTICE in the root of the repository above.

#include "TrumaiNetBoxAppHeater.h"
#include "TrumaStatusFrameBuilder.h"
#include "esphome/core/log.h"
#include "helpers.h"
#include "TrumaiNetBoxApp.h"

namespace esphome {
namespace truma_inetbox {

static const char *const TAG = "truma_inetbox.TrumaiNetBoxAppHeater";
// Room 31.1 °C (TEMP_CODE_WAKE_UP_ROOM) and water 50 °C: seconds after a Combi 6 H5.00.00 sent its wake-up values in
// PID 0x16, the CP Plus sends this pair in one heater status, usually while PID 0x16 already carries live values; the
// next status carries live values again.
static constexpr uint16_t WAKE_UP_WATER = 0x0C9E;
// The CP Plus offers Boost only above this gap between target and room.
static constexpr float BOOST_MIN_GAP = 10;

StatusFrameHeaterResponse TrumaiNetBoxAppHeater::response_from_status_(const StatusFrameHeater &status) {
  StatusFrameHeaterResponse response = {};
  response.target_temp_room = status.target_temp_room;
  response.heating_mode = status.heating_mode;
  response.el_power_level_a = status.el_power_level_a;
  response.target_temp_water = status.target_temp_water;
  response.el_power_level_b = status.el_power_level_b;
  response.energy_mix_a = status.energy_mix_a;
  response.energy_mix_b = status.energy_mix_b;
  return response;
}

StatusFrameHeaterResponse *TrumaiNetBoxAppHeater::update_prepare() {
  // An update is currently going on.
  if (this->update_status_prepared_.load() || this->update_status_stale_.load()) {
    return &this->update_status_;
  }

  this->update_status_ = response_from_status_(this->data_);
  this->update_status_prepared_.store(true);
  return &this->update_status_;
}

StatusFrameHeaterResponse TrumaiNetBoxAppHeater::pending_response() const {
  if (this->update_status_prepared_.load() || this->update_status_stale_.load()) {
    return this->update_status_;
  }
  return response_from_status_(this->data_);
}

bool TrumaiNetBoxAppHeater::pending_response_for_upload(StatusFrameHeaterResponse *response) {
  std::lock_guard<std::mutex> guard(this->lock_);
  if (!this->incoming_valid_) {
    return false;
  }
  // A status received after the upload already shows it, even before the main loop ends the stale state.
  const bool unconfirmed = this->update_status_stale_.load() && !this->stale_clear_pending_;
  *response = this->update_status_unsubmitted_.load() || unconfirmed ? this->submitted_
                                                                     : response_from_status_(this->incoming_);
  return true;
}

void TrumaiNetBoxAppHeater::set_status(StatusFrameHeater val) {
  // 0x0AAA on both (0.0 °C room, 0 °C water): the heater has no data yet. Stored as 0, which reads as unknown. A real
  // reading like this needs a stored vehicle at exactly 0 °C and lasts one push; unknown costs less than a false 0 °C.
  if (val.current_temp_room == TEMP_CODE_NO_DATA && val.current_temp_water == TEMP_CODE_NO_DATA) {
    val.current_temp_room = 0;
    val.current_temp_water = 0;
  }
  const bool after_wake_up_values = this->parent_->heater_wake_up_values_recent();
  // At most once in a row, so live values equal to these always get through.
  const bool wake_up = after_wake_up_values && val.current_temp_room == TEMP_CODE_WAKE_UP_ROOM &&
                       val.current_temp_water == WAKE_UP_WATER && !this->wake_up_values_skipped_;
  if (wake_up) {
    ESP_LOGD(TAG, "Current temperatures 31.1/50°C after the heater wake-up values, keeping the last ones");
    StatusFrameHeater last;
    const bool previous = this->last_status_(&last);
    val.current_temp_room = previous ? last.current_temp_room : 0;
    val.current_temp_water = previous ? last.current_temp_water : 0;
  }
  this->wake_up_values_skipped_ = wake_up;
  TrumaStausFrameResponseStorage<StatusFrameHeater, StatusFrameHeaterResponse>::set_status(val);
}

void TrumaiNetBoxAppHeater::reset() {
  TrumaStausFrameResponseStorage<StatusFrameHeater, StatusFrameHeaterResponse>::reset();
  this->wake_up_values_skipped_ = false;
  this->uploaded_pending_ = false;
}

void TrumaiNetBoxAppHeater::create_update_data(StatusFrame *response, uint8_t *response_len,
                                               uint8_t command_counter) {
  const StatusFrameHeaterResponse update = this->take_submitted_();
  status_frame_create_empty(response, STATUS_FRAME_HEATER_RESPONSE, sizeof(StatusFrameHeaterResponse), command_counter);

  response->heaterResponse.target_temp_room = update.target_temp_room;
  response->heaterResponse.heating_mode = update.heating_mode;
  response->heaterResponse.target_temp_water = update.target_temp_water;
  response->heaterResponse.energy_mix_a = update.energy_mix_a;
  response->heaterResponse.energy_mix_b = update.energy_mix_b;
  response->heaterResponse.el_power_level_a = update.el_power_level_a;
  response->heaterResponse.el_power_level_b = update.el_power_level_b;

  status_frame_calculate_checksum(response);
  (*response_len) = sizeof(StatusFrameHeader) + sizeof(StatusFrameHeaterResponse);

  this->uploaded_ = update;
  this->uploaded_counter_ = command_counter;
  this->uploaded_pending_ = true;
}

void TrumaiNetBoxAppHeater::on_upload_accepted(uint8_t command_counter) {
  if (!this->uploaded_pending_ || command_counter != this->uploaded_counter_) {
    return;
  }
  this->uploaded_pending_ = false;
  StatusFrameHeater status;
  if (!this->last_status_(&status)) {
    return;
  }
  ESP_LOGD(TAG, "Heater upload %02X accepted", command_counter);
  status.target_temp_room = this->uploaded_.target_temp_room;
  status.heating_mode = this->uploaded_.heating_mode;
  status.target_temp_water = this->uploaded_.target_temp_water;
  status.energy_mix_a = this->uploaded_.energy_mix_a;
  status.energy_mix_b = this->uploaded_.energy_mix_b;
  status.el_power_level_a = this->uploaded_.el_power_level_a;
  status.el_power_level_b = this->uploaded_.el_power_level_b;
  // Not the override: the temperatures already went through its filters.
  TrumaStausFrameResponseStorage<StatusFrameHeater, StatusFrameHeaterResponse>::set_status(status);
}

void TrumaiNetBoxAppHeater::dump_data() const {
  ESP_LOGD(TAG, "StatusFrameHeater room: %.1f°C mode: %u water: %.1f°C energy_mix: %u el_power: %u W status: %s",
           temp_code_to_decimal(this->data_.target_temp_room), (uint16_t) this->data_.heating_mode,
           temp_code_to_decimal(this->data_.target_temp_water), (uint8_t) this->data_.energy_mix_a,
           (uint16_t) this->data_.el_power_level_a, operating_status_to_str(this->data_.operating_status).c_str());
  if (this->has_error()) {
    ESP_LOGW(TAG, "StatusFrameHeater error_code: 0x%02X 0x%02X", this->data_.error_code_low,
             this->data_.error_code_high);
  }
}

bool TrumaiNetBoxAppHeater::can_update() {
  return TrumaStausFrameResponseStorage<StatusFrameHeater, StatusFrameHeaterResponse>::can_update() &&
         this->parent_->get_heater_device() != TRUMA_DEVICE::UNKNOWN;
}

// E212 arrives as low 0xD4, high 0x00: either byte marks an error.
bool TrumaiNetBoxAppHeater::has_error() const {
  return this->data_.error_code_low != 0x00 || this->data_.error_code_high != 0x00;
}

HeatingMode TrumaiNetBoxAppHeater::fan_mode_heating_mode(bool high) const {
  if (this->parent_->get_heater_device() == TRUMA_DEVICE::HEATER_VARIO) {
    return high ? HeatingMode::HEATING_MODE_VARIO_HEAT_AUTO : HeatingMode::HEATING_MODE_VARIO_HEAT_NIGHT;
  }
  return high ? HeatingMode::HEATING_MODE_HIGH : HeatingMode::HEATING_MODE_ECO;
}

TargetTemp TrumaiNetBoxAppHeater::pending_target_temp_room() const {
  return this->pending_response().target_temp_room;
}

TargetTemp TrumaiNetBoxAppHeater::pending_target_temp_water() const {
  return this->pending_response().target_temp_water;
}

bool TrumaiNetBoxAppHeater::action_heater_room(uint8_t temperature, HeatingMode mode) {
  if (!this->can_update()) {
    ESP_LOGW(TAG, "Cannot update Truma.");
    return false;
  }
  if (mode == HeatingMode::HEATING_MODE_BOOST && this->data_.heating_mode != HeatingMode::HEATING_MODE_BOOST &&
      this->parent_->get_heater_device() != TRUMA_DEVICE::HEATER_VARIO) {
    // NAN while the room temperature is unknown, which keeps Boost off.
    float room = temp_code_to_decimal(this->data_.current_temp_room);
    if (!(temperature - room > BOOST_MIN_GAP)) {
      ESP_LOGW(TAG, "Boost needs a target more than %.0f °C above the room (%.1f °C), not sent.", BOOST_MIN_GAP,
               room);
      this->state_callback_.call(&this->data_);
      return false;
    }
  }
  auto heater = this->update_prepare();

  heater->target_temp_room = decimal_to_room_temp(temperature);

  // Ensure `heating_mode` and `energy_mix_a` is set.
  if (heater->target_temp_room == TargetTemp::TARGET_TEMP_OFF) {
    heater->heating_mode = HeatingMode::HEATING_MODE_OFF;
  } else {
    if (this->parent_->get_heater_device() == TRUMA_DEVICE::HEATER_VARIO) {
      // If parameter `mode` contains a valid Heating mode use it or else use `AUTO`.
      if (mode == HeatingMode::HEATING_MODE_VARIO_HEAT_NIGHT || mode == HeatingMode::HEATING_MODE_VARIO_HEAT_AUTO ||
          mode == HeatingMode::HEATING_MODE_BOOST) {
        heater->heating_mode = mode;
      } else if (heater->heating_mode == HeatingMode::HEATING_MODE_OFF) {
        heater->heating_mode = HeatingMode::HEATING_MODE_VARIO_HEAT_AUTO;
      }
    } else {
      // HEATER_COMBI
      // If parameter `mode` contains a valid Heating mode use it or else use `ECO`.
      if (mode == HeatingMode::HEATING_MODE_ECO || mode == HeatingMode::HEATING_MODE_HIGH ||
          mode == HeatingMode::HEATING_MODE_BOOST) {
        heater->heating_mode = mode;
      } else if (heater->heating_mode == HeatingMode::HEATING_MODE_OFF) {
        heater->heating_mode = HeatingMode::HEATING_MODE_ECO;
      }
    }
  }
  if (heater->energy_mix_a == EnergyMix::ENERGY_MIX_NONE) {
    heater->energy_mix_a = EnergyMix::ENERGY_MIX_GAS;
  }

  this->update_submit();
  return true;
}

bool TrumaiNetBoxAppHeater::action_heater_water(uint8_t temperature) {
  if (!this->can_update()) {
    ESP_LOGW(TAG, "Cannot update Truma.");
    return false;
  }
  auto heater = this->update_prepare();

  heater->target_temp_water = decimal_to_water_temp(temperature);

  // Ensure `energy_mix_a` is set.
  if (heater->target_temp_water != TargetTemp::TARGET_TEMP_OFF && heater->energy_mix_a == EnergyMix::ENERGY_MIX_NONE) {
    heater->energy_mix_a = EnergyMix::ENERGY_MIX_GAS;
  }

  this->update_submit();
  return true;
}

bool TrumaiNetBoxAppHeater::action_heater_water(TargetTemp temperature) {
  if (!this->can_update()) {
    ESP_LOGW(TAG, "Cannot update Truma.");
    return false;
  }
  auto heater = this->update_prepare();

  // If parameter `temperature` contains a valid mode use it or else use `OFF`.
  if (temperature == TargetTemp::TARGET_TEMP_WATER_ECO || temperature == TargetTemp::TARGET_TEMP_WATER_HIGH ||
      temperature == TargetTemp::TARGET_TEMP_WATER_BOOST) {
    heater->target_temp_water = temperature;
  } else {
    heater->target_temp_water = TargetTemp::TARGET_TEMP_OFF;
  }

  // Ensure `energy_mix_a` is set.
  if (heater->target_temp_water != TargetTemp::TARGET_TEMP_OFF && heater->energy_mix_a == EnergyMix::ENERGY_MIX_NONE) {
    heater->energy_mix_a = EnergyMix::ENERGY_MIX_GAS;
  }

  this->update_submit();
  return true;
}

bool TrumaiNetBoxAppHeater::action_heater_electric_power_level(uint16_t value) {
  if (!this->can_update()) {
    ESP_LOGW(TAG, "Cannot update Truma.");
    return false;
  }
  auto heater = this->update_prepare();

  heater->el_power_level_a = decimal_to_el_power_level(value);
  if (heater->el_power_level_a != ElectricPowerLevel::ELECTRIC_POWER_LEVEL_0) {
    if (heater->energy_mix_a != EnergyMix::ENERGY_MIX_MIX &&
        heater->energy_mix_a != EnergyMix::ENERGY_MIX_ELECTRICITY) {
      heater->energy_mix_a = EnergyMix::ENERGY_MIX_MIX;
    }
  } else {
    heater->energy_mix_a = EnergyMix::ENERGY_MIX_GAS;
  }

  this->update_submit();
  return true;
}

bool TrumaiNetBoxAppHeater::action_heater_energy_mix(EnergyMix energy_mix, ElectricPowerLevel el_power_level) {
  if (!this->can_update()) {
    ESP_LOGW(TAG, "Cannot update Truma.");
    return false;
  }
  auto heater = this->update_prepare();

  // If parameter `el_power_level` contains a valid mode use it.
  if (el_power_level == ElectricPowerLevel::ELECTRIC_POWER_LEVEL_0 ||
      el_power_level == ElectricPowerLevel::ELECTRIC_POWER_LEVEL_900 ||
      el_power_level == ElectricPowerLevel::ELECTRIC_POWER_LEVEL_1800) {
    heater->el_power_level_a = el_power_level;
  }

  if (energy_mix == EnergyMix::ENERGY_MIX_GAS) {
    heater->energy_mix_a = energy_mix;
    heater->el_power_level_a = ElectricPowerLevel::ELECTRIC_POWER_LEVEL_0;
  } else if (energy_mix == EnergyMix::ENERGY_MIX_MIX || energy_mix == EnergyMix::ENERGY_MIX_ELECTRICITY) {
    heater->energy_mix_a = energy_mix;
    // Electric energy is requested by user without a power level. Set it to minimum.
    if (heater->el_power_level_a == ElectricPowerLevel::ELECTRIC_POWER_LEVEL_0) {
      heater->el_power_level_a = ElectricPowerLevel::ELECTRIC_POWER_LEVEL_900;
    }
  }

  // Consistency guard: ensure energy_mix_a and el_power_level_a are never contradictory.
  // If el_power_level is non-zero but energy_mix is gas-only, upgrade mix to MIX.
  // If el_power_level is zero, force energy_mix to gas-only.
  if (heater->el_power_level_a != ElectricPowerLevel::ELECTRIC_POWER_LEVEL_0) {
    if (heater->energy_mix_a != EnergyMix::ENERGY_MIX_MIX &&
        heater->energy_mix_a != EnergyMix::ENERGY_MIX_ELECTRICITY) {
      heater->energy_mix_a = EnergyMix::ENERGY_MIX_MIX;
    }
  } else {
    heater->energy_mix_a = EnergyMix::ENERGY_MIX_GAS;
  }

  this->update_submit();
  return true;
}

}  // namespace truma_inetbox
}  // namespace esphome