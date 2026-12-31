// SPDX-License-Identifier: GPL-3.0-only
// Part of a fork of esphome-truma_inetbox by Fabian Schmidt - https://github.com/Fabian-Schmidt/esphome-truma_inetbox
// Modified since March 2026. Copyright 2026 Havanti and contributors - https://github.com/havanti/esphome-truma
// Additional term under GPL-3.0 section 7(b) for the parts by Havanti: see NOTICE in the root of the repository above.

#pragma once

#include <atomic>
#include <mutex>

#include "TrumaStausFrameStorage.h"
#include "TrumaStructs.h"
#include "esphome/core/helpers.h"

namespace esphome {
namespace truma_inetbox {

class TrumaiNetBoxApp;

// Thread safety: `update_status_` belongs to the main loop (user actions). `update_submit` copies it into
// `submitted_` under `lock_`, and the LIN eventTask_ builds the upload from the copy `take_submitted_` returns.
// The flags are atomic because the UART task reads `has_update` without the lock.
template<typename T, typename TResponse>
class TrumaStausFrameResponseStorage : public TrumaStausFrameStorage<T>, public Parented<TrumaiNetBoxApp> {
 public:
  void reset() override {
    TrumaStausFrameStorage<T>::reset();
    std::lock_guard<std::mutex> guard(this->lock_);
    this->update_status_prepared_.store(false);
    this->update_status_unsubmitted_.store(false);
    this->update_status_stale_.store(false);
    this->stale_clear_pending_ = false;
  }
  virtual bool can_update() { return this->data_valid_.load(); }
  virtual TResponse *update_prepare() = 0;
  // Main loop: hands the prepared update to the LIN event task.
  // Also marks the buffer prepared: after a status frame clears `stale`, update_prepare() must keep the buffer
  // with this change instead of copying `data_` again.
  void update_submit() {
    std::lock_guard<std::mutex> guard(this->lock_);
    this->submitted_ = this->update_status_;
    this->update_status_prepared_.store(true);
    this->update_status_unsubmitted_.store(true);
  }
  bool has_update() const { return this->update_status_unsubmitted_.load(); }
  // LIN event task.
  virtual void create_update_data(StatusFrame *response, uint8_t *response_len, uint8_t command_counter) = 0;

 protected:
  // LIN event task: returns the submitted update for the upload. An update_submit() from the main loop after this
  // stays pending and goes out with the next request. `stale` is set first, so update_prepare(), which reads the
  // flags without the lock, never sees both clear in between and copies `data_` over the buffer.
  TResponse take_submitted_() {
    std::lock_guard<std::mutex> guard(this->lock_);
    this->update_status_stale_.store(true);
    this->update_status_prepared_.store(false);
    this->update_status_unsubmitted_.store(false);
    // A status received before this upload does not end the stale state.
    this->stale_clear_pending_ = false;
    return this->submitted_;
  }
  void on_status_received_() override { this->stale_clear_pending_ = true; }
  // The stale state ends here and not in set_status(): until `data_` has the new status, update_prepare() must not
  // copy it.
  void on_status_adopted_() override {
    if (this->stale_clear_pending_) {
      this->stale_clear_pending_ = false;
      this->update_status_stale_.store(false);
    }
  }

  // Prepared means `update_status_` holds a change not yet sent, on top of a copy of `data_`.
  std::atomic<bool> update_status_prepared_{false};
  // Prepared means an update is already awaiting fetch from CP plus.
  std::atomic<bool> update_status_unsubmitted_{false};
  // I have submitted my update request to CP plus, but I have not received an update with new heater values from CP
  // plus.
  std::atomic<bool> update_status_stale_{false};
  // Main loop only.
  TResponse update_status_{};
  // Guarded by `lock_`: the last submitted update, and whether a status arrived after the last upload.
  TResponse submitted_{};
  bool stale_clear_pending_{false};
};

}  // namespace truma_inetbox
}  // namespace esphome