#include "somfy_rts.h"

#ifdef USE_SOMFY_RTS

#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include <cinttypes>

namespace esphome {
namespace somfy {

static const char *TAG = "somfy.rts";

// In tilting mode more than two repeats read as a held button; halfway between
// two and three, so timing jitter does not matter.
static constexpr uint32_t HOLD_MIN_MS = RtsTiming::REPEAT_PERIOD_MS * 5 / 2;
/// Longest held press sent on, ~3 s: the node is deaf and STOP waits meanwhile.
static constexpr uint32_t HOLD_REPEATS_MAX = 20;

// ---------------------------------------------------------------------------
// RX callback from hub
// ---------------------------------------------------------------------------

void SomfyCover::on_rts_frame_(const RtsDecodedFrame &frame) {
  if (!this->enabled_ || !this->is_allowed_remote_(frame.remote_code))
    return;

  if (this->is_control_remote_(frame.remote_code)) {
    this->queue_relay_(frame);
    return;
  }

  // A new press ends the one before it.
  this->resolve_follow_();

  switch (frame.command) {
    case RtsCommand::Up:
    case RtsCommand::MyUp:
    case RtsCommand::Down:
    case RtsCommand::MyDown:
      this->follow_frame_ = frame;
      this->follow_heard_ms_ = millis();
      this->follow_pending_ = true;
      if (!this->tilting_)
        this->resolve_follow_();  // a hold is no different from a tap
      break;

    case RtsCommand::My:
    case RtsCommand::UpDown:
      this->stop_rx_sync_();
      break;

    default:
      break;
  }
}

bool SomfyCover::is_hold_(uint32_t hold_ms) const { return this->tilting_ && hold_ms >= HOLD_MIN_MS; }

void SomfyCover::resolve_follow_() {
  if (!this->follow_pending_)
    return;
  this->follow_pending_ = false;
  const RtsDecodedFrame &frame = this->follow_frame_;
  const bool up = frame.command == RtsCommand::Up || frame.command == RtsCommand::MyUp;
  const uint32_t hold_ms = this->hub_->rx_hold_ms(frame);
  if (this->is_hold_(hold_ms)) {
    this->rx_sync_.stop();
    this->current_operation = cover::COVER_OPERATION_IDLE;
    this->apply_hold_(up, hold_ms);
    return;
  }
  this->start_rx_sync_(up ? cover::COVER_OPERATION_OPENING : cover::COVER_OPERATION_CLOSING, this->follow_heard_ms_);
}

// ---------------------------------------------------------------------------
// Control remotes: the motor does not know them, so the cover sends the command
// ---------------------------------------------------------------------------

bool SomfyCover::is_control_remote_(uint32_t code) const {
  return std::find(this->control_remote_codes_.begin(), this->control_remote_codes_.end(), code) !=
         this->control_remote_codes_.end();
}

void SomfyCover::queue_relay_(const RtsDecodedFrame &frame) {
  // Only plain presses: PROG and button combinations are setup gestures.
  if (frame.command != RtsCommand::Up && frame.command != RtsCommand::Down && frame.command != RtsCommand::My)
    return;
  // The hub may report one long press twice if reception drops out part way. A
  // second MY would send a stopped motor to its favourite position.
  if (frame.remote_code == this->relay_frame_.remote_code && frame.rolling_code == this->relay_frame_.rolling_code)
    return;

  // MY right after a move that was never sent, on a resting cover: the two
  // cancel out. Sent alone, MY would mean "go to favourite".
  const bool cancels = frame.command == RtsCommand::My && this->relay_pending_ &&
                       this->relay_frame_.command != RtsCommand::My &&
                       this->current_operation == cover::COVER_OPERATION_IDLE;
  this->relay_pending_ = !cancels;
  this->relay_frame_ = frame;
}

void SomfyCover::run_relay_() {
  // Transmitting over the remote would lose both signals.
  if (!this->relay_pending_ || !this->hub_->rx_quiet())
    return;
  this->relay_pending_ = false;

  if (this->relay_frame_.command == RtsCommand::My) {
    this->make_call().set_command_stop().perform();
    return;
  }
  const bool up = this->relay_frame_.command == RtsCommand::Up;
  const uint32_t hold_ms = this->hub_->rx_hold_ms(this->relay_frame_);
  if (this->is_hold_(hold_ms)) {
    // Hold for as long as the button was, as far as one transmission goes.
    if (this->current_operation != cover::COVER_OPERATION_IDLE) {
      ESP_LOGD(TAG, "Held press ignored: the cover is travelling");
      return;
    }
    const uint32_t repeats = (hold_ms + RtsTiming::REPEAT_PERIOD_MS / 2) / RtsTiming::REPEAT_PERIOD_MS;
    this->send_hold_(up, static_cast<uint8_t>(std::min<uint32_t>(repeats, HOLD_REPEATS_MAX)));
    return;
  }
  const auto op = up ? cover::COVER_OPERATION_OPENING : cover::COVER_OPERATION_CLOSING;
  const float target = up ? cover::COVER_OPEN : cover::COVER_CLOSED;
  if (!this->rx_sync_.active() && this->current_operation == op) {
    // Pressed again while the estimate already moves that way: the motor may
    // have missed the first command, and the base machine would send nothing.
    this->target_position_ = target;
    if (up) {
      this->open();
    } else {
      this->close();
    }
  } else {
    this->make_call().set_position(target).perform();
  }
}

// ---------------------------------------------------------------------------
// Tilting mode: held presses
// ---------------------------------------------------------------------------

void SomfyCover::set_tilting(bool tilting, uint32_t hold_open_ms, uint32_t hold_close_ms, uint32_t hold_delay_ms) {
  this->tilting_ = tilting;
  this->hold_open_ms_ = hold_open_ms;
  this->hold_close_ms_ = hold_close_ms;
  this->hold_delay_ms_ = hold_delay_ms;
}

void SomfyCover::send_hold_(bool up, uint8_t repeats) {
  if (!this->send_command(up ? RtsCommand::Up : RtsCommand::Down, repeats))
    return;
  this->holding_ = true;
  this->holding_start_ms_ = millis();
  // The wake-up and first frame, the repeats, and silence that reads as release.
  this->holding_length_ms_ = (repeats + 3) * RtsTiming::REPEAT_PERIOD_MS;
  this->apply_hold_(up, repeats * RtsTiming::REPEAT_PERIOD_MS);
}

void SomfyCover::apply_hold_(bool up, uint32_t hold_ms) {
  const uint32_t full_ms = up ? this->hold_open_ms_ : this->hold_close_ms_;
  if (hold_ms > this->hold_delay_ms_) {
    const float moved = static_cast<float>(hold_ms - this->hold_delay_ms_) / static_cast<float>(full_ms);
    this->position = std::clamp(this->position + (up ? moved : -moved), 0.0f, 1.0f);
  }
  this->publish_state();
}

// The motor reports nothing back, so the position is dead-reckoned from the
// configured travel durations for as long as we believe it is moving.
void SomfyCover::start_rx_sync_(cover::CoverOperation op, uint32_t start_ms) {
  this->rx_sync_.start(op == cover::COVER_OPERATION_OPENING, this->position, start_ms);
  this->current_operation = op;
  this->publish_state();
}

void SomfyCover::stop_rx_sync_() {
  this->rx_sync_.stop();
  this->current_operation = cover::COVER_OPERATION_IDLE;
  this->publish_state();
}

// An empty list follows no remote: following any would let a neighbour's
// remote move the entity.
bool SomfyCover::is_allowed_remote_(uint32_t code) const {
  return std::binary_search(this->receive_remote_codes_.begin(), this->receive_remote_codes_.end(), code);
}

uint16_t SomfyCover::peek_next_rolling_code() const {
  return this->storage_ == nullptr ? 0 : this->storage_->peekNextCode();
}

bool SomfyCover::seed_rolling_code(uint16_t next_code) {
  return this->storage_ != nullptr && this->storage_->seedNextCode(next_code);
}

void SomfyCover::reconfigure_storage(const std::string &ns, const std::string &key) {
  this->storage_namespace_ = ns;
  this->storage_key_ = key;
  if (this->storage_ != nullptr)
    this->storage_ = std::make_unique<NVSRollingCodeStorage>(ns.c_str(), key.c_str(), this->initial_rolling_code_);
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

void SomfyCover::setup() {
  this->storage_ = std::make_unique<NVSRollingCodeStorage>(
      this->storage_namespace_.c_str(), this->storage_key_.c_str(), this->initial_rolling_code_);

  // Register RX callback on hub (if hub has a receiver)
  this->hub_->register_rx_callback([this](const RtsDecodedFrame &frame) {
    this->on_rts_frame_(frame);
  });

  // Wire up time-based cover triggers
  automationTriggerUp_ = std::make_unique<Automation<>>(this->get_open_trigger());
  actionTriggerUp_ = std::make_unique<SomfyCoverAction<>>([=, this] { return this->open(); });
  automationTriggerUp_->add_action(actionTriggerUp_.get());

  automationTriggerDown_ = std::make_unique<Automation<>>(this->get_close_trigger());
  actionTriggerDown_ = std::make_unique<SomfyCoverAction<>>([=, this] { return this->close(); });
  automationTriggerDown_->add_action(actionTriggerDown_.get());

  automationTriggerStop_ = std::make_unique<Automation<>>(this->get_stop_trigger());
  actionTriggerStop_ = std::make_unique<SomfyCoverAction<>>([=, this] { return this->stop(); });
  automationTriggerStop_->add_action(actionTriggerStop_.get());

  this->has_built_in_endstop_ = true;
  this->assumed_state_ = true;

  SomfyTimeBasedCover::setup();
}

// ---------------------------------------------------------------------------
// Loop (RX sync animation)
// ---------------------------------------------------------------------------

void SomfyCover::loop() {
  if (this->follow_pending_ && this->hub_->rx_quiet())
    this->resolve_follow_();
  this->run_relay_();
  if (this->holding_ && millis() - this->holding_start_ms_ >= this->holding_length_ms_)
    this->holding_ = false;

  if (this->rx_sync_.active()) {
    const uint32_t full_duration_ms = this->rx_sync_.opening() ? this->open_duration_ : this->close_duration_;
    const RxSyncUpdate update = this->rx_sync_.update(millis(), full_duration_ms);

    this->position = update.position;
    if (update.finished) {
      this->stop_rx_sync_();
    } else if (update.publish) {
      this->publish_state();
    }
    return;
  }

  SomfyTimeBasedCover::loop();
}

void SomfyCover::dump_config() { ESP_LOGCONFIG(TAG, "Somfy RTS cover"); }

cover::CoverTraits SomfyCover::get_traits() {
  auto traits = SomfyTimeBasedCover::get_traits();
  traits.set_supports_tilt(false);
  return traits;
}

void SomfyCover::control(const cover::CoverCall &call) {
  this->resolve_follow_();
  // A held press ends by itself, and MY on a stopped motor means "go to favourite".
  if (call.get_stop() && this->holding_)
    return;

  // A command from Home Assistant supersedes a physical-remote animation. The
  // animator owns current_operation while it runs, so hand a clean IDLE state to
  // the base machine rather than letting it resume from a stale travel clock.
  if (this->rx_sync_.active()) {
    this->rx_sync_.stop();
    this->current_operation = cover::COVER_OPERATION_IDLE;
  }

  SomfyTimeBasedCover::control(call);
}

// ---------------------------------------------------------------------------
// TX: frame building + send via hub
// ---------------------------------------------------------------------------

void SomfyCover::log_and_send_(const char *label, RtsCommand cmd) {
  char object_id[128];
  this->get_object_id_to(object_id);
  ESP_LOGD(TAG, "%s %s", label, object_id);
  this->send_command(cmd);
}

void SomfyCover::open()    { log_and_send_("OPEN", RtsCommand::Up);    }
void SomfyCover::close()   { log_and_send_("CLOSE", RtsCommand::Down); }
void SomfyCover::stop()    { log_and_send_("STOP", RtsCommand::My);    }
void SomfyCover::send_prog() { log_and_send_("PROG", RtsCommand::Prog); }

void SomfyCover::build_frame(std::array<uint8_t, 7> &bytes, RtsCommand command, uint16_t code) {
  bytes.fill(0x00);

  const uint8_t button = static_cast<uint8_t>(command);
  bytes[0] = 0xA7;
  bytes[1] = button << 4;
  bytes[2] = code >> 8;
  bytes[3] = code;
  bytes[4] = this->remote_code_ >> 16;
  bytes[5] = this->remote_code_ >> 8;
  bytes[6] = this->remote_code_;

  // Checksum: XOR of all nibbles
  uint8_t checksum = 0;
  for (uint8_t i = 0; i < 7; i++) {
    checksum = checksum ^ bytes[i] ^ (bytes[i] >> 4);
  }
  checksum &= 0x0F;
  bytes[1] |= checksum;

  // Obfuscation: XOR chain
  for (uint8_t i = 1; i < 7; i++) {
    bytes[i] ^= bytes[i - 1];
  }
}

bool SomfyCover::send_command(RtsCommand command, uint8_t repeats) {
  if (!this->enabled_ || this->remote_code_ == 0) {
    ESP_LOGW(TAG, "TX refused: no remote configured for this slot");
    return false;
  }
  const uint16_t rolling_code = this->storage_->nextCode();
  if (rolling_code == 0) {
    ESP_LOGE(TAG, "TX aborted: rolling-code storage unavailable or exhausted");
    return false;
  }
  std::array<uint8_t, 7> frame;
  build_frame(frame, command, rolling_code);
  this->hub_->send_frame(frame, repeats);
  return true;
}

} // namespace somfy
} // namespace esphome

#endif  // USE_SOMFY_RTS
