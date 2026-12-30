#pragma once

#include "esphome/core/defines.h"

#ifdef USE_SOMFY_RTS

#include "somfy_hub_rts.h"
#include "NVSRollingCodeStorage.h"
#include "rx_sync_animator.h"
#include "somfy_time_based_cover.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include <array>
#include <cinttypes>
#include <cstddef>
#include <functional>
#include <memory>
#include <vector>
#include <algorithm>
#include <string>

namespace esphome {
namespace somfy {

// Helper class to attach cover functions to the time based cover triggers
template <typename... Ts> class SomfyCoverAction : public Action<Ts...> {
public:
  std::function<void(Ts...)> callback;
  explicit SomfyCoverAction(std::function<void(Ts...)> callback)
      : callback(callback) {}
  void play(Ts... x) override {
    if (callback)
      callback(x...);
  }
};

class SomfyCover : public SomfyTimeBasedCover {
public:
  void setup() override;
  void loop() override;
  void dump_config() override;

  void set_hub(SomfyRtsHub *hub) { this->hub_ = hub; }

  void add_receive_remote_code(uint32_t code) {
    auto it = std::lower_bound(this->receive_remote_codes_.begin(), this->receive_remote_codes_.end(), code);
    if (it == this->receive_remote_codes_.end() || *it != code)
      this->receive_remote_codes_.insert(it, code);
  }
  /// A linked remote the motor does not know: its presses are sent on as this
  /// cover's own commands.  Also needs add_receive_remote_code().
  void add_control_remote_code(uint32_t code) { this->control_remote_codes_.push_back(code); }
  void clear_receive_remote_codes() {
    this->receive_remote_codes_.clear();
    this->control_remote_codes_.clear();
    this->relay_pending_ = false;
    this->follow_pending_ = false;
  }
  void set_remote_code(uint32_t code) { this->remote_code_ = code; }
  /// Rolling-code counter; safe after setup (the old NVS handle is closed).
  void reconfigure_storage(const std::string &ns, const std::string &key);
  void set_initial_rolling_code(uint16_t code) { this->initial_rolling_code_ = code; }
  void set_repeat_count(int count) { this->repeat_count_ = count; }
  /// Tilting mode: a tap travels fully, a held button moves a little. The hold
  /// durations are full travel with the button held, less the start delay.
  void set_tilting(bool tilting, uint32_t hold_open_ms, uint32_t hold_close_ms, uint32_t hold_delay_ms);
  /// A disabled cover (an empty slot) neither transmits nor follows remotes.
  void set_enabled(bool enabled) { this->enabled_ = enabled; }

  uint32_t get_remote_code() const { return this->remote_code_; }
  /// Next rolling code to send; 0 when unreadable or before setup().
  uint16_t peek_next_rolling_code() const;
  /// Make `next_code` the next one sent; false if it was not stored.
  bool seed_rolling_code(uint16_t next_code);
  /// PROG: pairs this virtual remote with a motor in programming mode.
  void send_prog();

  /// The slot bank drives the cover's lifecycle instead of the scheduler.
  // call() runs setup() on its first invocation and moves the component state
  // on, so the following runtime_loop() calls reach loop() and not setup() again.
  void runtime_setup() { this->call(); }
  void runtime_loop() { this->call(); }

  cover::CoverTraits get_traits() override;

protected:
  void control(const cover::CoverCall &call) override;

  // Hub reference (owns radio)
  SomfyRtsHub *hub_{nullptr};

  // Per-device config
  uint32_t remote_code_{0};
  std::string storage_namespace_;
  std::string storage_key_;
  uint16_t initial_rolling_code_{1};
  int repeat_count_{4};
  bool enabled_{true};

  // Tilting mode
  bool tilting_{false};
  uint32_t hold_open_ms_{0};
  uint32_t hold_close_ms_{0};
  uint32_t hold_delay_ms_{0};
  bool holding_{false};  // a held press was just sent and still moves the motor
  uint32_t holding_start_ms_{0};
  uint32_t holding_length_ms_{0};
  void send_hold_(bool up, uint8_t repeats);
  /// Move the estimate by a press held for `hold_ms`, first to last frame.
  void apply_hold_(bool up, uint32_t hold_ms);

  // Rolling code storage
  std::unique_ptr<NVSRollingCodeStorage> storage_;

  // RX state (for keeping HA in sync with physical remotes)
  std::vector<uint32_t> receive_remote_codes_;  // sorted; empty follows none

  // Press of a control remote waiting for the remote to go quiet.
  std::vector<uint32_t> control_remote_codes_;
  bool relay_pending_{false};
  RtsDecodedFrame relay_frame_{};  // kept once sent, to know a late copy

  // Tilting mode: a followed UP or DOWN waiting to turn out a tap or a hold.
  bool follow_pending_{false};
  RtsDecodedFrame follow_frame_;
  uint32_t follow_heard_ms_{0};
  bool is_hold_(uint32_t hold_ms) const;
  void resolve_follow_();

  // Physical-remote UI animation state.
  RxSyncAnimator rx_sync_;

  // RX handler (registered on hub)
  void on_rts_frame_(const RtsDecodedFrame &frame);
  bool is_allowed_remote_(uint32_t code) const;
  bool is_control_remote_(uint32_t code) const;
  void queue_relay_(const RtsDecodedFrame &frame);
  void run_relay_();
  void start_rx_sync_(cover::CoverOperation op, uint32_t start_ms);
  void stop_rx_sync_();

  // TX
  void log_and_send_(const char *label, RtsCommand cmd);
  void build_frame(std::array<uint8_t, 7> &bytes, RtsCommand command, uint16_t code);
  void send_command(RtsCommand command) { this->send_command(command, static_cast<uint8_t>(this->repeat_count_)); }
  bool send_command(RtsCommand command, uint8_t repeats);
  void open();
  void close();
  void stop();

  // Automations
  std::unique_ptr<Automation<>> automationTriggerUp_{nullptr};
  std::unique_ptr<SomfyCoverAction<>> actionTriggerUp_{nullptr};
  std::unique_ptr<Automation<>> automationTriggerDown_{nullptr};
  std::unique_ptr<SomfyCoverAction<>> actionTriggerDown_{nullptr};
  std::unique_ptr<Automation<>> automationTriggerStop_{nullptr};
  std::unique_ptr<SomfyCoverAction<>> actionTriggerStop_{nullptr};
};

} // namespace somfy
} // namespace esphome

#endif  // USE_SOMFY_RTS
