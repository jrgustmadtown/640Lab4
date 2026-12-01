#pragma once

#include "step1_packet.h"

namespace Step4 {

constexpr uint32_t WINDOW_REPEAT_MS = 500;
constexpr uint32_t TEST_ZERO_ACK = Step1::RECEIVE_QUEUE_SIZE;

class WindowRepeater {
public:
  uint32_t zeroAck() const { return zeroAck_; }
  bool reportedFull() const { return phase_ == Phase::Full; }

  bool advertiseZero(uint32_t acknowledgment) {
    const bool changed = phase_ != Phase::Full || acknowledgment != zeroAck_;
    zeroAck_ = acknowledgment;
    phase_ = Phase::Full;
    return changed;
  }

  bool openWindow(uint32_t now) {
    if (phase_ != Phase::Full) {
      return false;
    }
    phase_ = Phase::Repeating;
    lastUpdateMs_ = now;
    return true;
  }

  uint32_t elapsed(uint32_t now) const { return now - lastUpdateMs_; }

  bool repeatDue(uint32_t now) const {
    return phase_ == Phase::Repeating && elapsed(now) >= WINDOW_REPEAT_MS;
  }

  void repeated(uint32_t now) { lastUpdateMs_ = now; }

  bool accepted(uint32_t sequence) {
    if (phase_ == Phase::Idle || sequence <= zeroAck_) {
      return false;
    }
    phase_ = Phase::Idle;
    return true;
  }

private:
  enum class Phase { Idle, Full, Repeating };

  Phase phase_ = Phase::Idle;
  uint32_t zeroAck_ = 0;
  uint32_t lastUpdateMs_ = 0;
};

class DropFirstWindowUpdate {
public:
  bool drop(uint32_t acknowledgment, uint16_t window) {
    if (dropped_ || acknowledgment != TEST_ZERO_ACK || window != 1) {
      return false;
    }
    dropped_ = true;
    return true;
  }

private:
  bool dropped_ = false;
};

}  // namespace Step4
