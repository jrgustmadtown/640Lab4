#pragma once

#include "go_back_n.h"

namespace Step5 {

constexpr uint32_t MESSAGES = 512;
constexpr uint32_t EXPECTED_BYTES = (MESSAGES - 1) * Step1::MAX_PAYLOAD_SIZE + Step1::FINAL_PAYLOAD_SIZE;

struct Trial {
  char condition = '\0';
  uint8_t number = 0;

  bool valid() const {
    return (condition == 'F' || condition == 'S' || condition == 'L') &&
           number >= 1 && number <= 3;
  }

  uint32_t delayMs() const { return condition == 'S' ? 100 : 0; }

  uint32_t lossSeed() const {
    constexpr uint32_t seeds[] = {0x13F5B42Du, 0x9E3779B9u, 0xC3D2E1F0u};
    return valid() && condition == 'L' ? seeds[number - 1] : 0;
  }
};

class DataLoss {
public:
  void seed(uint32_t value) { state_ = value; }

  bool drop() {
    if (state_ == 0) {
      return false;
    }

    // Xorshift32 produces nonzero words. Use a multiple of 20 outcomes.
    uint32_t sample;
    do {
      state_ ^= state_ << 13;
      state_ ^= state_ >> 17;
      state_ ^= state_ << 5;
      sample = state_ - 1;
    } while (sample >= 4294967280u);
    return sample % 20u == 0;
  }

private:
  uint32_t state_ = 0;
};

struct ReceiverMetrics {
  bool started = false;
  bool finished = false;
  uint32_t firstAcceptedMs = 0;
  uint32_t finishedMs = 0;
  uint32_t accepted = 0;
  uint32_t delivered = 0;
  uint32_t verified = 0;
  uint32_t bytes = 0;
  uint32_t orderErrors = 0;
  uint32_t payloadErrors = 0;
  uint32_t deliberateDrops = 0;
  uint32_t fullQueueDiscards = 0;
  uint16_t peakQueue = 0;

  void updateQueue(uint16_t occupancy) {
    if (occupancy > peakQueue) {
      peakQueue = occupancy;
    }
  }

  void accept(uint32_t now) {
    if (!started) {
      started = true;
      firstAcceptedMs = now;
    }
    ++accepted;
  }

  void read(uint32_t sequence, uint16_t length, bool payloadOk, uint32_t now) {
    ++delivered;
    bytes += length;
    const bool inOrder = sequence == delivered;
    orderErrors += !inOrder;
    payloadErrors += !payloadOk;
    verified += inOrder && payloadOk;
    if (delivered == MESSAGES) {
      finished = true;
      finishedMs = now;
    }
  }

  bool passed() const {
    return finished && accepted == MESSAGES && delivered == MESSAGES &&
           verified == MESSAGES && bytes == EXPECTED_BYTES &&
           orderErrors == 0 && payloadErrors == 0 &&
           finishedMs - firstAcceptedMs <= Step2::RUN_TIMEOUT_MS;
  }

  uint32_t elapsedMs(uint32_t now) const {
    return started ? (finished ? finishedMs : now) - firstAcceptedMs : 0;
  }
};

}  // namespace Step5
