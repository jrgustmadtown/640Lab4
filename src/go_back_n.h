#pragma once

#include "step1_packet.h"

namespace Step2 {

constexpr uint16_t WINDOW = 4;
constexpr uint32_t SENDER_SLOTS = 8;
constexpr uint32_t RETRANSMIT_MS = 500;
constexpr uint32_t RUN_TIMEOUT_MS = 180000;

constexpr uint16_t freeReceiveSlots(uint16_t occupancy) {
  return Step1::RECEIVE_QUEUE_SIZE - occupancy;
}

enum class AckResult { Invalid, Repeated, Advanced };

class Sender {
public:
  explicit Sender(bool useAdvertisedWindow = false) : useAdvertisedWindow_(useAdvertisedWindow) {}

  uint32_t acknowledged() const { return acknowledged_; }
  uint32_t highestSent() const { return highestSent_; }
  uint32_t outstanding() const { return highestSent_ - acknowledged_; }
  uint32_t nextRetry() const { return nextRetry_; }
  uint32_t lastRetry() const { return lastRetry_; }
  uint32_t timerElapsed(uint32_t now) const { return now - timerStarted_; }

  uint32_t sendLimit() const {
    if (useAdvertisedWindow_) {
      return sendLimit_;
    }
    return acknowledged_ == 0 ? 1 : acknowledged_ + WINDOW;
  }

  bool canSendNext() const {
    return nextRetry_ == 0 && highestSent_ < sendLimit();
  }

  void sentNew(uint32_t now) {
    if (outstanding() == 0) {
      timerStarted_ = now;
    }
    ++highestSent_;
  }

  AckResult acknowledge(uint32_t sequence, uint32_t now, uint16_t window = WINDOW) {
    if (sequence > highestSent_ || (useAdvertisedWindow_ && window > Step1::RECEIVE_QUEUE_SIZE)) {
      return AckResult::Invalid;
    }
    if (useAdvertisedWindow_ && sequence + window > sendLimit_) {
      sendLimit_ = sequence + window;
    }
    if (sequence <= acknowledged_) {
      return AckResult::Repeated;
    }

    acknowledged_ = sequence;
    if (outstanding() > 0) {
      timerStarted_ = now;
    }
    if (nextRetry_ != 0 && nextRetry_ <= acknowledged_) {
      nextRetry_ = acknowledged_ < lastRetry_ ? acknowledged_ + 1 : 0;
    }
    return AckResult::Advanced;
  }

  bool startRetryIfExpired(uint32_t now) {
    if (outstanding() == 0 || nextRetry_ != 0 || timerElapsed(now) < RETRANSMIT_MS) {
      return false;
    }
    nextRetry_ = acknowledged_ + 1;
    lastRetry_ = highestSent_;
    timerStarted_ = now;
    return true;
  }

  void sentRetry() {
    nextRetry_ = nextRetry_ < lastRetry_ ? nextRetry_ + 1 : 0;
  }

private:
  bool useAdvertisedWindow_;
  uint32_t sendLimit_ = 1;
  uint32_t acknowledged_ = 0;
  uint32_t highestSent_ = 0;
  uint32_t timerStarted_ = 0;
  uint32_t nextRetry_ = 0;
  uint32_t lastRetry_ = 0;
};

enum class DataResult { WaitingForFirst, WrongPeer, Duplicate, OutOfOrder, InOrder };

class Receiver {
public:
  uint32_t accepted() const { return accepted_; }
  uint32_t senderAddress() const { return senderAddress_; }

  DataResult inspect(uint32_t sequence, uint32_t source) const {
    if (accepted_ == 0) {
      return sequence == 1 ? DataResult::InOrder : DataResult::WaitingForFirst;
    }
    if (source != senderAddress_) {
      return DataResult::WrongPeer;
    }
    if (sequence <= accepted_) {
      return DataResult::Duplicate;
    }
    return sequence == accepted_ + 1 ? DataResult::InOrder : DataResult::OutOfOrder;
  }

  void accept(uint32_t sequence, uint32_t source) {
    if (accepted_ == 0) {
      senderAddress_ = source;
    }
    accepted_ = sequence;
  }

private:
  uint32_t senderAddress_ = 0;
  uint32_t accepted_ = 0;
};

enum class Fault { None, DropData3, CorruptFinalAck };

constexpr size_t ACK_WINDOW_LOW_BYTE = 15;

class ReceiveFault {
public:
  explicit ReceiveFault(Fault mode) : mode_(mode) {}

  bool dropData(uint32_t sequence) {
    if (injected_ || mode_ != Fault::DropData3 || sequence != 3) {
      return false;
    }
    injected_ = true;
    return true;
  }

  bool corruptAck(uint8_t *header, uint32_t sequence) {
    if (injected_ || mode_ != Fault::CorruptFinalAck || sequence != Step1::MESSAGE_COUNT) {
      return false;
    }
    header[ACK_WINDOW_LOW_BYTE] ^= 0x01u;
    injected_ = true;
    return true;
  }

private:
  Fault mode_;
  bool injected_ = false;
};

}  // namespace Step2
