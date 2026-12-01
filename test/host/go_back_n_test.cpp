#include "go_back_n.h"
#include "window_update.h"
#include "step5_measurement.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
#include <deque>
#include <vector>

namespace {

constexpr uint32_t PEER = 0x0204A8C0u;
using Ack = std::array<uint8_t, Step1::HEADER_SIZE>;

void checkHeaders() {
  Ack bytes{};
  Step1::encodeAckHeader(bytes.data(), 20, Step2::WINDOW);
  const auto header = Step1::decodePacketHeader(bytes.data());
  assert(Step1::validAckHeader(header, bytes.size()));
  assert(!Step1::validAckHeader(header, bytes.size() - 1));
  assert(!Step1::validDataHeader(header, bytes.size()));
  assert(header.sourcePort == 6401 && header.destinationPort == 6400);
  assert(header.acknowledgment == 20 && header.window == 4);
  assert(Step1::recalculateCrc(bytes.data(), bytes.size(), header.crc) == header.crc);
  auto malformed = header;
  malformed.sequence = 1;
  assert(!Step1::validAckHeader(malformed, bytes.size()));

  uint8_t data[Step1::HEADER_SIZE + Step1::FINAL_PAYLOAD_SIZE]{};
  Step1::fillPayload(data + Step1::HEADER_SIZE, 20, Step1::FINAL_PAYLOAD_SIZE);
  Step1::encodeDataHeader(data, 20, Step1::FINAL_PAYLOAD_SIZE);
  const auto dataHeader = Step1::decodePacketHeader(data);
  assert(Step1::validDataHeader(dataHeader, sizeof(data)));
  assert(Step1::recalculateCrc(data, sizeof(data), dataHeader.crc) == dataHeader.crc);
  assert(!Step1::validAckHeader(dataHeader, sizeof(data)));
}

void checkTimerAndAckBoundaries() {
  Step2::Sender sender;
  assert(sender.canSendNext());
  sender.sentNew(0);
  assert(!sender.canSendNext());
  assert(sender.acknowledge(2, 10) == Step2::AckResult::Invalid);
  assert(sender.acknowledge(0, 20) == Step2::AckResult::Repeated);
  assert(!sender.startRetryIfExpired(499));
  assert(sender.startRetryIfExpired(500));
  assert(sender.nextRetry() == 1 && sender.lastRetry() == 1);
  sender.sentRetry();
  assert(sender.acknowledge(1, 510) == Step2::AckResult::Advanced);
  assert(!sender.startRetryIfExpired(1200));

  sender.sentNew(1300);
  sender.sentNew(1450);
  assert(sender.acknowledge(2, 1500) == Step2::AckResult::Advanced);
  sender.sentNew(1550);
  assert(sender.acknowledge(2, 1999) == Step2::AckResult::Repeated);
  assert(!sender.startRetryIfExpired(1999));
  assert(sender.startRetryIfExpired(2000));
  assert(sender.nextRetry() == 3 && sender.lastRetry() == 4);
  assert(sender.acknowledge(3, 2001) == Step2::AckResult::Advanced);
  assert(sender.nextRetry() == 4);
  assert(sender.acknowledge(4, 2002) == Step2::AckResult::Advanced);
  assert(sender.nextRetry() == 0 && sender.outstanding() == 0);

  Step2::Sender wrapped;
  wrapped.sentNew(UINT32_MAX - 99);
  assert(!wrapped.startRetryIfExpired(399));
  assert(wrapped.startRetryIfExpired(400));
}

void checkReceiverBoundaries() {
  using Step2::DataResult;
  Step2::Receiver receiver;
  assert(receiver.inspect(2, PEER) == DataResult::WaitingForFirst);
  assert(receiver.inspect(1, PEER) == DataResult::InOrder);
  receiver.accept(1, PEER);
  assert(receiver.inspect(2, PEER + 1) == DataResult::WrongPeer);
  assert(receiver.inspect(1, PEER) == DataResult::Duplicate);
  assert(receiver.inspect(3, PEER) == DataResult::OutOfOrder);
  assert(receiver.inspect(2, PEER) == DataResult::InOrder);
  assert(receiver.accepted() == 1);
}

void simulate(Step2::Fault mode) {
  Step2::Sender sender;
  Step2::Receiver receiver;
  Step2::ReceiveFault apFault(mode);
  Step2::ReceiveFault clientFault(mode);
  std::deque<Ack> acknowledgments;
  std::vector<uint32_t> accepted;
  std::vector<uint32_t> retries;
  uint32_t peakOutstanding = 0;
  uint32_t repeatedAck2 = 0;
  uint32_t discardedAhead = 0;
  uint32_t duplicateData = 0;
  uint32_t timeouts = 0;
  uint32_t badCrc = 0;
  uint32_t drops = 0;

  const auto deliver = [&](uint32_t sequence) {
    const uint16_t length = Step1::payloadLength(sequence);
    uint8_t bytes[Step1::HEADER_SIZE + Step1::MAX_PAYLOAD_SIZE];
    Step1::fillPayload(bytes + Step1::HEADER_SIZE, sequence, length);
    Step1::encodeDataHeader(bytes, sequence, length);
    const auto header = Step1::decodePacketHeader(bytes);
    assert(Step1::validDataHeader(header, Step1::HEADER_SIZE + length));
    if (apFault.dropData(sequence)) {
      ++drops;
      return;
    }
    assert(Step1::recalculateCrc(bytes, Step1::HEADER_SIZE + length, header.crc) == header.crc);
    const auto result = receiver.inspect(sequence, PEER);
    if (result == Step2::DataResult::InOrder) {
      assert(Step1::verifyPayload(bytes + Step1::HEADER_SIZE, sequence, length));
      accepted.push_back(sequence);
      receiver.accept(sequence, PEER);
    } else if (result == Step2::DataResult::OutOfOrder) {
      ++discardedAhead;
    } else {
      assert(result == Step2::DataResult::Duplicate);
      ++duplicateData;
    }

    Ack ack{};
    Step1::encodeAckHeader(ack.data(), receiver.accepted(), Step2::WINDOW);
    acknowledgments.push_back(ack);
  };

  for (uint32_t now = 0; now < 5000 && sender.acknowledged() < Step1::MESSAGE_COUNT; now += 10) {
    if (!acknowledgments.empty()) {
      Ack ack = acknowledgments.front();
      acknowledgments.pop_front();
      const auto header = Step1::decodePacketHeader(ack.data());
      assert(Step1::validAckHeader(header, ack.size()));
      const bool corrupted = clientFault.corruptAck(ack.data(), header.acknowledgment);
      const uint32_t crc = Step1::recalculateCrc(ack.data(), ack.size(), header.crc);
      if (crc != header.crc) {
        assert(corrupted && header.acknowledgment == 20 && sender.acknowledged() < 20);
        assert(Step1::read16(ack.data() + 14) == 5);
        ++badCrc;
      } else {
        assert(!corrupted && header.window == Step2::WINDOW);
        const auto result = sender.acknowledge(header.acknowledgment, now);
        assert(result != Step2::AckResult::Invalid);
        if (result == Step2::AckResult::Repeated && header.acknowledgment == 2) {
          ++repeatedAck2;
        }
      }
    }

    if (sender.startRetryIfExpired(now)) {
      ++timeouts;
    }
    if (sender.nextRetry() != 0) {
      const uint32_t sequence = sender.nextRetry();
      retries.push_back(sequence);
      deliver(sequence);
      sender.sentRetry();
      continue;
    }

    while (sender.canSendNext() && sender.highestSent() < Step1::MESSAGE_COUNT) {
      sender.sentNew(now);
      peakOutstanding = std::max(peakOutstanding, sender.outstanding());
      deliver(sender.highestSent());
    }
  }

  assert(peakOutstanding == 4);
  assert(sender.acknowledged() == Step1::MESSAGE_COUNT);
  assert(accepted.size() == Step1::MESSAGE_COUNT);
  for (size_t index = 0; index < accepted.size(); ++index) {
    assert(accepted[index] == index + 1);
  }

  if (mode == Step2::Fault::None) {
    assert(timeouts == 0 && retries.empty() && drops == 0 && badCrc == 0);
    std::puts("PASS normal: 4 in flight, 20 delivered exactly once");
  } else if (mode == Step2::Fault::DropData3) {
    const std::vector<uint32_t> expected{3, 4, 5, 6};
    assert(drops == 1 && badCrc == 0 && timeouts == 1 && retries == expected);
    assert(repeatedAck2 == 3 && discardedAhead == 3);
    std::puts("PASS DATA 3 loss: repeated ACK 2, timeout, retry 3-6, 20 delivered");
  } else {
    const std::vector<uint32_t> expected{20};
    assert(drops == 0 && badCrc == 1 && timeouts == 1 && retries == expected && duplicateData == 1);
    std::puts("PASS ACK 20 corruption: CRC rejection, retry DATA 20, no duplicate delivery");
  }
}


void checkAdvertisedWindow() {
  Step2::Sender sender(true);
  assert(sender.sendLimit() == 1 && sender.canSendNext());
  sender.sentNew(0);
  assert(!sender.canSendNext());
  assert(sender.acknowledge(1, 1, 9) == Step2::AckResult::Invalid);
  assert(sender.acknowledge(2, 1, 8) == Step2::AckResult::Invalid);
  assert(sender.sendLimit() == 1 && sender.acknowledged() == 0);

  assert(sender.acknowledge(1, 2, 7) == Step2::AckResult::Advanced);
  assert(sender.sendLimit() == 8);
  for (uint32_t sequence = 2; sequence <= 8; ++sequence) {
    assert(sender.canSendNext());
    sender.sentNew(10);
  }
  assert(!sender.canSendNext());
  assert(sender.acknowledge(8, 100, 0) == Step2::AckResult::Advanced);
  assert(sender.outstanding() == 0 && sender.sendLimit() == 8 && !sender.canSendNext());
  assert(sender.acknowledge(8, 150, 1) == Step2::AckResult::Repeated);
  assert(sender.sendLimit() == 9 && sender.canSendNext());
  assert(sender.acknowledge(5, 151, 3) == Step2::AckResult::Repeated);
  assert(sender.sendLimit() == 9 && sender.acknowledged() == 8);

  sender.sentNew(200);
  assert(sender.acknowledge(8, 600, 2) == Step2::AckResult::Repeated);
  assert(sender.sendLimit() == 10 && sender.outstanding() == 1);
  assert(sender.acknowledge(8, 650, 0) == Step2::AckResult::Repeated);
  assert(sender.sendLimit() == 10);
  assert(!sender.startRetryIfExpired(699));
  assert(sender.startRetryIfExpired(700));
  assert(sender.nextRetry() == 9 && sender.lastRetry() == 9);
  sender.sentRetry();
  assert(sender.acknowledge(9, 701, 0) == Step2::AckResult::Advanced);
  assert(sender.sendLimit() == 10);
}

void simulateFlow(uint32_t applicationDelay, bool initialPause) {
  constexpr uint32_t total = 32;
  struct Message {
    uint32_t sequence;
    uint16_t length;
    std::array<uint8_t, Step1::MAX_PAYLOAD_SIZE> payload;
  };

  Step2::Sender sender(true);
  Step2::Receiver receiver;
  std::deque<Message> queue;
  std::deque<Ack> pendingAcks;
  uint32_t delivered = 0;
  uint32_t bytes = 0;
  uint32_t peakOccupancy = 0;
  uint32_t dataAcks = 0;
  uint32_t readAcks = 0;
  uint32_t nextRead = applicationDelay;
  uint32_t lastLimit = 0;
  bool sawZeroWindow = false;
  bool resumedAfterFull = false;
  bool paused = initialPause;

  const auto advertise = [&]() {
    const auto window = Step2::freeReceiveSlots(queue.size());
    const uint32_t advertisedLimit = receiver.accepted() + window;
    assert(advertisedLimit >= lastLimit);
    lastLimit = advertisedLimit;
    sawZeroWindow |= window == 0;
    Ack ack{};
    Step1::encodeAckHeader(ack.data(), receiver.accepted(), window);
    pendingAcks.push_back(ack);
  };

  for (uint32_t now = 0; now < 5000; ++now) {
    if (!pendingAcks.empty()) {
      Ack ack = pendingAcks.front();
      pendingAcks.pop_front();
      const auto header = Step1::decodePacketHeader(ack.data());
      assert(Step1::validAckHeader(header, ack.size()));
      assert(Step1::recalculateCrc(ack.data(), ack.size(), header.crc) == header.crc);
      assert(sender.acknowledge(header.acknowledgment, now, header.window) != Step2::AckResult::Invalid);
    }
    assert(!sender.startRetryIfExpired(now));

    if (sender.canSendNext() && sender.highestSent() < total) {
      const uint32_t sequence = sender.highestSent() + 1;
      sender.sentNew(now);
      assert(receiver.inspect(sequence, PEER) == Step2::DataResult::InOrder);
      assert(queue.size() < Step1::RECEIVE_QUEUE_SIZE);
      Message message{};
      message.sequence = sequence;
      message.length = Step1::payloadLength(sequence, total);
      Step1::fillPayload(message.payload.data(), sequence, message.length);
      queue.push_back(message);
      peakOccupancy = std::max(peakOccupancy, static_cast<uint32_t>(queue.size()));
      receiver.accept(sequence, PEER);
      advertise();
      ++dataAcks;
      resumedAfterFull |= sawZeroWindow && sequence > Step1::RECEIVE_QUEUE_SIZE;
      if (paused && queue.size() == Step1::RECEIVE_QUEUE_SIZE) {
        paused = false;
        nextRead = now + applicationDelay;
      }
    }
    if (!paused && now >= nextRead && !queue.empty()) {
      const auto message = queue.front();
      queue.pop_front();
      assert(message.sequence == ++delivered);
      assert(Step1::verifyPayload(message.payload.data(), message.sequence, message.length, total));
      bytes += message.length;
      nextRead = now + applicationDelay;
      advertise();
      ++readAcks;
    }
    if (delivered == total && sender.acknowledged() == total && pendingAcks.empty()) {
      break;
    }
  }

  assert(receiver.accepted() == total && sender.acknowledged() == total && delivered == total);
  assert(bytes == 31 * 1460 + 17 && queue.empty());
  assert(dataAcks == total && readAcks == total);
  if (applicationDelay == 0) {
    assert(peakOccupancy == 1 && !sawZeroWindow);
  } else {
    assert(peakOccupancy == Step1::RECEIVE_QUEUE_SIZE);
    assert(sawZeroWindow && resumedAfterFull);
  }
  std::printf("PASS flow: delay=%u ms pause=%s peak_queue=%u zero_window=%s, 32 delivered\n",
              static_cast<unsigned>(applicationDelay), initialPause ? "on" : "off",
              static_cast<unsigned>(peakOccupancy), sawZeroWindow ? "yes" : "no");
}


void checkWindowRepeatTimer() {
  Step4::WindowRepeater repeater;
  assert(!repeater.openWindow(0));
  assert(repeater.advertiseZero(8));
  assert(repeater.reportedFull() && repeater.zeroAck() == 8);
  assert(!repeater.advertiseZero(8));
  assert(!repeater.repeatDue(1000));  // Remain quiet while the queue is full.

  assert(repeater.openWindow(1100));
  assert(!repeater.openWindow(1200));  // An additional ACK must leave the deadline alone.
  assert(!repeater.accepted(8));      // A duplicate does not prove the window is open.
  assert(!repeater.repeatDue(1599));
  assert(repeater.repeatDue(1600));
  repeater.repeated(1600);
  assert(!repeater.repeatDue(2099) && repeater.repeatDue(2100));

  assert(repeater.accepted(9));
  assert(!repeater.repeatDue(2200));
  assert(repeater.advertiseZero(9) && repeater.zeroAck() == 9);
  assert(repeater.openWindow(UINT32_MAX - 99));
  assert(!repeater.repeatDue(399));
  assert(repeater.repeatDue(400));
}

void simulateLostWindowUpdate() {
  constexpr uint32_t total = 32;
  Step2::Sender sender(true);
  Step2::Receiver receiver;
  Step4::WindowRepeater repeater;
  Step4::DropFirstWindowUpdate fault;
  std::deque<uint32_t> queue;
  uint32_t delivered = 0;
  uint32_t faults = 0;
  uint32_t periodic = 0;

  const auto advertise = [&](uint32_t now) {
    const uint32_t acknowledgment = receiver.accepted();
    const uint16_t window = Step2::freeReceiveSlots(queue.size());
    if (window == 0) {
      repeater.advertiseZero(acknowledgment);
    } else {
      repeater.openWindow(now);
    }
    Ack ack{};
    Step1::encodeAckHeader(ack.data(), acknowledgment, window);
    const auto header = Step1::decodePacketHeader(ack.data());
    assert(Step1::validAckHeader(header, ack.size()));
    if (fault.drop(header.acknowledgment, header.window)) {
      ++faults;
      return;
    }
    assert(Step1::recalculateCrc(ack.data(), ack.size(), header.crc) == header.crc);
    assert(sender.acknowledge(header.acknowledgment, now, header.window) != Step2::AckResult::Invalid);
  };

  const auto sendData = [&](uint32_t now) {
    assert(sender.canSendNext());
    const uint32_t sequence = sender.highestSent() + 1;
    sender.sentNew(now);
    assert(receiver.inspect(sequence, PEER) == Step2::DataResult::InOrder);
    assert(queue.size() < Step1::RECEIVE_QUEUE_SIZE);
    queue.push_back(sequence);
    receiver.accept(sequence, PEER);
    const bool recovered = repeater.accepted(sequence);
    advertise(now);
    return recovered;
  };

  const auto readOne = [&](uint32_t now) {
    assert(!queue.empty() && queue.front() == delivered + 1);
    queue.pop_front();
    ++delivered;
    advertise(now);
  };

  for (uint32_t sequence = 1; sequence <= Step4::TEST_ZERO_ACK; ++sequence) {
    assert(!sendData(sequence));
  }
  assert(queue.size() == 8 && repeater.reportedFull() && repeater.zeroAck() == 8);
  assert(sender.acknowledged() == 8 && sender.outstanding() == 0 && sender.sendLimit() == 8);
  readOne(100);
  assert(faults == 1 && queue.size() == 7 && delivered == 1);
  assert(sender.acknowledged() == 8 && sender.outstanding() == 0 && !sender.canSendNext());
  assert(!repeater.repeatDue(599) && !sender.startRetryIfExpired(599));

  assert(repeater.repeatDue(600));
  repeater.repeated(600);
  ++periodic;
  advertise(600);
  assert(delivered == 1 && sender.acknowledged() == 8 && sender.sendLimit() == 9);
  assert(sendData(601));
  assert(receiver.accepted() == 9 && repeater.zeroAck() == 9 && repeater.reportedFull());
  assert(delivered == 1);

  uint32_t now = 602;
  while (sender.highestSent() < total) {
    readOne(now++);
    sendData(now++);
  }
  while (!queue.empty()) {
    readOne(now++);
  }
  assert(faults == 1 && periodic == 1);
  assert(sender.acknowledged() == total && receiver.accepted() == total && delivered == total);
  std::puts("PASS lost window update: one read, ACK (8,1) dropped, 500 ms repeat enables DATA 9, 32 delivered");
}


void checkStep5Trial(char condition, uint8_t number) {
  Step5::Trial trial;
  trial.condition = condition;
  trial.number = number;
  assert(trial.valid());

  Step2::Sender sender(true);
  Step2::Receiver receiver;
  Step4::WindowRepeater repeater;
  Step5::ReceiverMetrics metrics;
  Step5::DataLoss loss;
  loss.seed(trial.lossSeed());
  std::deque<uint32_t> queue;
  std::deque<Ack> pendingAcks;
  uint32_t nextRead = trial.delayMs();
  uint32_t retries = 0;

  const auto advertise = [&](uint32_t now) {
    const uint32_t acknowledgment = receiver.accepted();
    const uint16_t window = Step2::freeReceiveSlots(queue.size());
    if (window == 0) {
      repeater.advertiseZero(acknowledgment);
    } else {
      repeater.openWindow(now);
    }
    Ack ack{};
    Step1::encodeAckHeader(ack.data(), acknowledgment, window);
    pendingAcks.push_back(ack);
  };

  const auto arrive = [&](uint32_t sequence, uint32_t now) {
    if (loss.drop()) {
      ++metrics.deliberateDrops;
      return;
    }
    if (receiver.inspect(sequence, PEER) == Step2::DataResult::InOrder) {
      assert(queue.size() < Step1::RECEIVE_QUEUE_SIZE);
      queue.push_back(sequence);
      receiver.accept(sequence, PEER);
      repeater.accepted(sequence);
      metrics.accept(now);
      metrics.updateQueue(queue.size());
    }
    advertise(now);
  };

  for (uint32_t now = 0; now < Step2::RUN_TIMEOUT_MS; ++now) {
    if (!pendingAcks.empty()) {
      Ack ack = pendingAcks.front();
      pendingAcks.pop_front();
      const auto header = Step1::decodePacketHeader(ack.data());
      assert(Step1::validAckHeader(header, ack.size()));
      assert(Step1::recalculateCrc(ack.data(), ack.size(), header.crc) == header.crc);
      assert(sender.acknowledge(header.acknowledgment, now, header.window) != Step2::AckResult::Invalid);
    }

    sender.startRetryIfExpired(now);
    if (sender.nextRetry() != 0) {
      ++retries;
      arrive(sender.nextRetry(), now);
      sender.sentRetry();
    } else if (sender.canSendNext() && sender.highestSent() < Step5::MESSAGES) {
      sender.sentNew(now);
      arrive(sender.highestSent(), now);
    }

    if (now >= nextRead && !queue.empty()) {
      const uint32_t sequence = queue.front();
      queue.pop_front();
      uint8_t payload[Step1::MAX_PAYLOAD_SIZE];
      const uint16_t length = Step1::payloadLength(sequence, Step5::MESSAGES);
      Step1::fillPayload(payload, sequence, length);
      const bool verified = Step1::verifyPayload(payload, sequence, length, Step5::MESSAGES);
      metrics.updateQueue(queue.size());
      metrics.read(sequence, length, verified, now);
      nextRead = now + trial.delayMs();
      advertise(now);
    }

    if (repeater.repeatDue(now)) {
      repeater.repeated(now);
      advertise(now);
    }
    if (metrics.finished && sender.acknowledged() == Step5::MESSAGES) {
      break;
    }
  }

  assert(metrics.passed() && sender.acknowledged() == Step5::MESSAGES);
  assert(metrics.bytes == 746077 && metrics.elapsedMs(180000) > 0);
  assert(metrics.deliberateDrops == 0 || condition == 'L');
  if (condition == 'L') {
    assert(trial.lossSeed() != 0 && metrics.deliberateDrops > 0 && retries > 0);
  } else {
    assert(trial.lossSeed() == 0 && retries == 0);
  }
  assert(metrics.peakQueue == (condition == 'S' ? 8 : 1));
  std::printf("PASS Q5 host %c%u: 512 verified, bytes=%lu\n",
              condition, static_cast<unsigned>(number), static_cast<unsigned long>(metrics.bytes));
}

void checkStep5PartialMeasurement() {
  Step5::ReceiverMetrics metrics;
  assert(!metrics.passed() && metrics.elapsedMs(1000) == 0);
  metrics.accept(1000);
  metrics.updateQueue(1);
  metrics.updateQueue(0);
  metrics.read(1, Step1::MAX_PAYLOAD_SIZE, true, 2000);
  assert(!metrics.passed() && metrics.elapsedMs(3000) == 2000);
  assert(metrics.delivered == 1 && metrics.verified == 1 && metrics.peakQueue == 1);

  for (uint32_t sequence = 2; sequence <= Step5::MESSAGES; ++sequence) {
    const uint32_t now = 1000 + Step2::RUN_TIMEOUT_MS + 1;
    metrics.accept(now);
    metrics.read(sequence, Step1::payloadLength(sequence, Step5::MESSAGES), true, now);
  }
  assert(metrics.finished && metrics.bytes == Step5::EXPECTED_BYTES && !metrics.passed());
}

}  // namespace

int main() {
  checkHeaders();
  checkTimerAndAckBoundaries();
  checkReceiverBoundaries();
  simulate(Step2::Fault::None);
  simulate(Step2::Fault::DropData3);
  simulate(Step2::Fault::CorruptFinalAck);
  checkAdvertisedWindow();
  simulateFlow(0, false);
  simulateFlow(100, false);
  simulateFlow(100, true);
  checkWindowRepeatTimer();
  simulateLostWindowUpdate();
  checkStep5PartialMeasurement();
  for (uint8_t number = 1; number <= 3; ++number) {
    checkStep5Trial('F', number);
    checkStep5Trial('S', number);
    checkStep5Trial('L', number);
  }
}
