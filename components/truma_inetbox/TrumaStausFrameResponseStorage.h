// SPDX-License-Identifier: GPL-3.0-only
// Part of a fork of esphome-truma_inetbox by Fabian Schmidt - https://github.com/Fabian-Schmidt/esphome-truma_inetbox
// Modified since March 2026. Copyright 2026 Havanti and contributors - https://github.com/havanti/esphome-truma
// Additional term under GPL-3.0 section 7(b) for the parts by Havanti: see NOTICE in the root of the repository above.

#pragma once

#include <array>
#include <atomic>
#include <cstring>
#include <mutex>

#include "TrumaStausFrameStorage.h"
#include "TrumaStructs.h"
#include "esphome/core/helpers.h"

namespace esphome {
namespace truma_inetbox {

class TrumaiNetBoxApp;

// Updates kept until the CP Plus acknowledges them. It reads several in a row and acknowledges each seconds later
// (CP Plus 4.04.01: 2 to 19 s, an original iNet Box had three open at once).
static constexpr uint8_t UPDATES_SENT_KEPT = 4;
// An acknowledge later than this no longer counts: the counter of its update may be in use again.
static constexpr uint32_t UPDATE_ACK_TIMEOUT_MS = 60 * 1000;

// Thread safety: `update_status_` belongs to the main loop (user actions). `update_submit` copies it into
// `submitted_` under `lock_`, and the LIN eventTask_ builds the upload from the copy `take_submitted_` returns.
// The updates sent and the refused one are guarded by `lock_` too. Three flags are atomic because the UART task reads
// `has_update` and the main loop `update_prepare` without the lock.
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
    this->update_status_rejected_.store(false);
    this->update_accepted_pending_ = false;
    for (auto &sent : this->updates_sent_) {
      sent.open = false;
    }
  }
  virtual bool can_update() { return this->data_valid_.load(); }
  virtual TResponse *update_prepare() = 0;
  // Main loop: hands the prepared update to the LIN event task.
  void update_submit() {
    std::lock_guard<std::mutex> guard(this->lock_);
    this->submit_();
  }
  // Nothing goes out while a refusal waits to be handled: a pending update may still carry the refused values.
  bool has_update() const { return this->update_status_unsubmitted_.load() && !this->update_status_rejected_.load(); }
  // LIN event task: the CP Plus acknowledged the frame with this counter. False: not an update sent from here.
  bool update_acknowledged(uint8_t command_counter, bool okay) {
    std::lock_guard<std::mutex> guard(this->lock_);
    const uint32_t now = millis();
    UpdateSent *acknowledged = nullptr;
    bool others_open = false;
    for (auto &sent : this->updates_sent_) {
      // Overdue: its acknowledge got lost.
      sent.open = sent.open && now - sent.sent_at < UPDATE_ACK_TIMEOUT_MS;
      if (!sent.open) {
        continue;
      }
      if (acknowledged == nullptr && sent.command_counter == command_counter) {
        acknowledged = &sent;
      } else {
        others_open = true;
      }
    }
    if (acknowledged == nullptr) {
      return false;
    }
    acknowledged->open = false;
    if (!this->update_status_rejected_.load()) {
      if (!okay) {
        // The CP Plus changed nothing. Updates still open were built on this one: update() waits for their
        // acknowledges before it takes the refused values out again.
        this->update_rejected_ = *acknowledged;
        this->update_rejected_at_ = now;
        this->update_rejected_waits_ = others_open;
        this->update_status_rejected_.store(true);
      }
    } else if (okay && sent_after_(*acknowledged, this->update_rejected_)) {
      // The CP Plus took an update built on the refused one, so it holds those values now: nothing to take out.
      this->update_status_rejected_.store(false);
    } else {
      this->update_rejected_waits_ = others_open;
    }
    if (okay && !acknowledged->covered) {
      this->update_accepted_ = *acknowledged;
      this->update_accepted_pending_ = true;
      for (auto &sent : this->updates_sent_) {
        sent.covered = sent.covered || (sent.open && !sent_after_(sent, *acknowledged));
      }
    }
    this->show_accepted_();
    return true;
  }
  // Main loop, where the actions write `update_status_`.
  void update() {
    this->handle_rejected_();
    TrumaStausFrameStorage<T>::update();
  }
  // LIN event task.
  virtual void create_update_data(StatusFrame *response, uint8_t *response_len, uint8_t command_counter) = 0;

 protected:
  // Main loop: update_prepare() has filled `update_status_` from `data_`.
  TResponse *prepared_() {
    std::lock_guard<std::mutex> guard(this->lock_);
    this->update_status_origin_ = this->update_status_;
    this->update_status_prepared_.store(true);
    return &this->update_status_;
  }
  // Main loop, with `lock_` held.
  // Also marks the buffer prepared: after a status frame clears `stale`, update_prepare() must keep the buffer
  // with this change instead of copying `data_` again.
  void submit_() {
    this->submitted_ = this->update_status_;
    this->update_status_prepared_.store(true);
    this->update_status_unsubmitted_.store(true);
  }
  // LIN event task: returns the submitted update for the upload. An update_submit() from the main loop after this
  // stays pending and goes out with the next request. `stale` is set first, so update_prepare(), which reads the
  // flags without the lock, never sees both clear in between and copies `data_` over the buffer.
  TResponse take_submitted_(uint8_t command_counter) {
    std::lock_guard<std::mutex> guard(this->lock_);
    this->update_status_stale_.store(true);
    this->update_status_prepared_.store(false);
    this->update_status_unsubmitted_.store(false);
    // A status received before this upload does not end the stale state.
    this->stale_clear_pending_ = false;
    UpdateSent &sent = this->updates_sent_[this->updates_sent_next_++ % UPDATES_SENT_KEPT];
    sent.update = this->submitted_;
    sent.origin = this->update_status_origin_;
    sent.command_counter = command_counter;
    sent.sent_at = millis();
    sent.open = true;
    sent.covered = false;
    this->update_status_origin_ = this->submitted_;
    return this->submitted_;
  }
  // Main loop. All under one lock: a reset in between would bring a dropped command back.
  void handle_rejected_() {
    std::lock_guard<std::mutex> guard(this->lock_);
    if (!this->update_status_rejected_.load() ||
        (this->update_rejected_waits_ && millis() - this->update_rejected_at_ < UPDATE_ACK_TIMEOUT_MS)) {
      return;
    }
    const UpdateSent &rejected = this->update_rejected_;
    const TResponse before = this->update_status_;
    // Commands given since the refused update went out were built on its values, whether they are still pending
    // or went out themselves.
    bool resend = this->update_status_unsubmitted_.load();
    if (resend || memcmp(&before, &rejected.update, sizeof(TResponse)) != 0) {
      this->update_rebase_(rejected.update, rejected.origin);
      // What went out already was refused as it is: it goes out again only if that changed it.
      resend = resend || memcmp(&before, &this->update_status_, sizeof(TResponse)) != 0;
    }
    if (resend) {
      this->submit_();
    } else {
      this->update_status_ = rejected.origin;
      // pending_response_for_upload() reads it until the next status.
      this->submitted_ = rejected.origin;
    }
    this->update_status_origin_ = rejected.origin;
    // Listeners get the last status again, in case they show what was asked for.
    this->data_updated_.store(true);
    this->update_status_rejected_.store(false);
  }
  void on_status_received_() override {
    this->stale_clear_pending_ = true;
    // Newer than an accepted update that still waits to be shown.
    this->update_accepted_pending_ = false;
  }
  // The stale state ends here and not in set_status(): until `data_` has the new status, update_prepare() must not
  // copy it.
  void on_status_adopted_() override {
    if (this->stale_clear_pending_) {
      this->stale_clear_pending_ = false;
      this->update_status_stale_.store(false);
    }
  }
  // Main loop: `update_status_` holds commands built on the refused update `rejected`, which was built on `origin`.
  // Take the refused values out of it. Default: it stays as it is, so a pending command gets its one try with them.
  // Called with `lock_` held.
  virtual void update_rebase_(const TResponse &rejected, const TResponse &origin) {}

  // Writes the values of an accepted update into the last status. False: this frame type waits for a status.
  // LIN event task, with `lock_` held.
  virtual bool update_to_status_(const TResponse &update, T *status) const { return false; }

  struct UpdateSent {
    TResponse update;
    // What it was built on.
    TResponse origin;
    uint8_t command_counter;
    uint32_t sent_at;
    // Not acknowledged yet.
    bool open{false};
    // The CP Plus accepted a later one, which holds these values or newer ones.
    bool covered{false};
  };
  static bool sent_after_(const UpdateSent &sent, const UpdateSent &other) {
    return static_cast<int32_t>(sent.sent_at - other.sent_at) > 0;
  }
  // LIN event task, with `lock_` held: hands the accepted update to the main loop like a received status. Not while a
  // later update waits for its acknowledge: listeners would go back to the older values for that time.
  void show_accepted_() {
    if (!this->update_accepted_pending_) {
      return;
    }
    for (const auto &sent : this->updates_sent_) {
      if (sent.open && sent_after_(sent, this->update_accepted_)) {
        return;
      }
    }
    this->update_accepted_pending_ = false;
    if (this->incoming_valid_ && this->update_to_status_(this->update_accepted_.update, &this->incoming_)) {
      this->data_updated_.store(true);
      this->on_status_received_();
    }
  }

  // Prepared means `update_status_` holds a change not yet sent, on top of a copy of `data_`.
  std::atomic<bool> update_status_prepared_{false};
  // Prepared means an update is already awaiting fetch from CP plus.
  std::atomic<bool> update_status_unsubmitted_{false};
  // I have submitted my update request to CP plus, but I have not received an update with new heater values from CP
  // plus.
  std::atomic<bool> update_status_stale_{false};
  // The CP Plus refused `update_rejected_`, update() has not handled it yet.
  std::atomic<bool> update_status_rejected_{false};
  // Main loop only.
  TResponse update_status_{};
  // All below is guarded by `lock_`.
  // The last submitted update, and whether a status arrived after the last upload.
  TResponse submitted_{};
  bool stale_clear_pending_{false};
  // What `update_status_` is built on: the copy of `data_` update_prepare() made or the update sent before. Not `data_`
  // itself, which may be older than an update the CP Plus has accepted.
  TResponse update_status_origin_{};
  std::array<UpdateSent, UPDATES_SENT_KEPT> updates_sent_{};
  uint8_t updates_sent_next_{0};
  // The refused update, whether updates sent after it are not acknowledged yet, and when it was refused.
  UpdateSent update_rejected_{};
  bool update_rejected_waits_{false};
  uint32_t update_rejected_at_{0};
  // The last accepted update, and whether it still waits to be shown.
  UpdateSent update_accepted_{};
  bool update_accepted_pending_{false};
};

}  // namespace truma_inetbox
}  // namespace esphome