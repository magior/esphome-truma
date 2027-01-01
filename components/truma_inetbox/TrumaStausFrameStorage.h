// SPDX-License-Identifier: GPL-3.0-only
// Part of a fork of esphome-truma_inetbox by Fabian Schmidt - https://github.com/Fabian-Schmidt/esphome-truma_inetbox
// Modified since March 2026. Copyright 2026 Havanti and contributors - https://github.com/havanti/esphome-truma
// Additional term under GPL-3.0 section 7(b) for the parts by Havanti: see NOTICE in the root of the repository above.

#pragma once

#include <atomic>
#include <mutex>

#include "esphome/core/automation.h"

namespace esphome {
namespace truma_inetbox {

// Storage for a Truma status frame (e.g. heater, aircon, clock).
//
// Thread safety: `data_` belongs to the main loop. The LIN eventTask_ hands a received status over in
// `set_status`, which writes `incoming_` under `lock_`; `update` (main loop) copies it into `data_` before the
// callbacks run. Code on the eventTask_ reads the last status with `last_status_`.
// `lock_` is held only for a copy, never together with the lock of another storage, and never taken by the UART
// task: the flags that task reads are atomic.
template<typename T> class TrumaStausFrameStorage {
 public:
  // Main loop only.
  bool get_status_valid() { return this->data_valid_.load(); };
  const T *get_status() { return &this->data_; };
  // LIN event task.
  virtual void set_status(T val) {
    std::lock_guard<std::mutex> guard(this->lock_);
    this->incoming_ = val;
    this->incoming_valid_ = true;
    this->data_updated_.store(true);
    this->on_status_received_();
  };
  // Main loop.
  void update() {
    {
      std::lock_guard<std::mutex> guard(this->lock_);
      if (!this->data_updated_.exchange(false)) {
        return;
      }
      this->data_ = this->incoming_;
      this->data_valid_.store(true);
      this->on_status_adopted_();
    }
    this->dump_data();
    this->state_callback_.call(&this->data_);
  };
  // LIN event task.
  virtual void reset() {
    std::lock_guard<std::mutex> guard(this->lock_);
    this->incoming_valid_ = false;
    this->data_valid_.store(false);
    this->data_updated_.store(false);
  };
  void add_on_message_callback(std::function<void(const T *)> callback) {
    this->state_callback_.add(std::move(callback));
  };
  // Main loop.
  virtual void dump_data() const = 0;

 protected:
  // Called with `lock_` held: a status was received (LIN event task) / copied into `data_` (main loop).
  virtual void on_status_received_() {}
  virtual void on_status_adopted_() {}

  // LIN event task: copies the last status, false if there is none since the last reset.
  bool last_status_(T *status) {
    std::lock_guard<std::mutex> guard(this->lock_);
    *status = this->incoming_;
    return this->incoming_valid_;
  }

  CallbackManager<void(const T *)> state_callback_{};
  std::mutex lock_;
  // Main loop only.
  T data_{};
  // `data_` holds a status received since the last reset.
  std::atomic<bool> data_valid_{false};
  // `incoming_` holds a status `data_` does not have yet.
  std::atomic<bool> data_updated_{false};
  // Guarded by `lock_`: the last status from the LIN event task, and whether it came after the last reset.
  T incoming_{};
  bool incoming_valid_{false};
};

}  // namespace truma_inetbox
}  // namespace esphome