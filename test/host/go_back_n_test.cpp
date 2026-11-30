#include "go_back_n.h"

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

}  // namespace

int main() {
  checkHeaders();
  checkTimerAndAckBoundaries();
  checkReceiverBoundaries();
  simulate(Step2::Fault::None);
  simulate(Step2::Fault::DropData3);
  simulate(Step2::Fault::CorruptFinalAck);
}
