#pragma once

#include <stddef.h>
#include <stdint.h>

namespace Step1 {

constexpr uint16_t SOURCE_PORT = 6400;
constexpr uint16_t DESTINATION_PORT = 6401;
constexpr size_t HEADER_SIZE = 20;
constexpr size_t CRC_OFFSET = 16;
constexpr uint16_t MAX_PAYLOAD_SIZE = 1460;
constexpr uint16_t FINAL_PAYLOAD_SIZE = 17;
constexpr uint32_t MESSAGE_COUNT = 20;
constexpr uint16_t RECEIVE_QUEUE_SIZE = 8;

struct PacketHeader {
  uint16_t sourcePort;
  uint16_t destinationPort;
  uint32_t sequence;
  uint32_t acknowledgment;
  uint16_t length;
  uint16_t window;
  uint32_t crc;
};

inline void write16(uint8_t *buffer, uint16_t value) {
  buffer[0] = value >> 8;
  buffer[1] = value;
}

inline void write32(uint8_t *buffer, uint32_t value) {
  buffer[0] = value >> 24;
  buffer[1] = value >> 16;
  buffer[2] = value >> 8;
  buffer[3] = value;
}

inline uint16_t read16(const uint8_t *buffer) {
  return (static_cast<uint16_t>(buffer[0]) << 8) | buffer[1];
}

inline uint32_t read32(const uint8_t *buffer) {
  return (static_cast<uint32_t>(buffer[0]) << 24) |
         (static_cast<uint32_t>(buffer[1]) << 16) |
         (static_cast<uint32_t>(buffer[2]) << 8) | buffer[3];
}

inline uint32_t crc32(const uint8_t *buffer, size_t length) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < length; ++i) {
    crc ^= buffer[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    }
  }
  return crc ^ 0xFFFFFFFFu;
}

inline void encodeHeader(uint8_t *buffer, const PacketHeader &header) {
  write16(buffer, header.sourcePort);
  write16(buffer + 2, header.destinationPort);
  write32(buffer + 4, header.sequence);
  write32(buffer + 8, header.acknowledgment);
  write16(buffer + 12, header.length);
  write16(buffer + 14, header.window);
  write32(buffer + CRC_OFFSET, 0);
  write32(buffer + CRC_OFFSET, crc32(buffer, HEADER_SIZE + header.length));
}

inline void encodeDataHeader(uint8_t *buffer, uint32_t sequence, uint16_t length) {
  encodeHeader(buffer, {SOURCE_PORT, DESTINATION_PORT, sequence, 0, length, 0, 0});
}

inline void encodeAckHeader(uint8_t *buffer, uint32_t acknowledgment, uint16_t window) {
  encodeHeader(buffer, {DESTINATION_PORT, SOURCE_PORT, 0, acknowledgment, 0, window, 0});
}

inline PacketHeader decodePacketHeader(const uint8_t *buffer) {
  return {read16(buffer), read16(buffer + 2), read32(buffer + 4),
          read32(buffer + 8), read16(buffer + 12), read16(buffer + 14),
          read32(buffer + CRC_OFFSET)};
}

inline bool validDataHeader(const PacketHeader &header, size_t transportLength) {
  return header.sourcePort == SOURCE_PORT && header.destinationPort == DESTINATION_PORT &&
         header.sequence > 0 && header.acknowledgment == 0 && header.window == 0 &&
         header.length > 0 && header.length <= MAX_PAYLOAD_SIZE &&
         transportLength == HEADER_SIZE + header.length;
}

inline bool validAckHeader(const PacketHeader &header, size_t transportLength) {
  return header.sourcePort == DESTINATION_PORT && header.destinationPort == SOURCE_PORT &&
         header.sequence == 0 && header.length == 0 && transportLength == HEADER_SIZE;
}

inline uint32_t recalculateCrc(uint8_t *buffer, size_t length, uint32_t receivedCrc) {
  write32(buffer + CRC_OFFSET, 0);
  uint32_t computedCrc = crc32(buffer, length);
  write32(buffer + CRC_OFFSET, receivedCrc);
  return computedCrc;
}

inline uint16_t payloadLength(uint32_t sequence, uint32_t total = MESSAGE_COUNT) {
  return sequence == total ? FINAL_PAYLOAD_SIZE : MAX_PAYLOAD_SIZE;
}

inline void fillPayload(uint8_t *payload, uint32_t sequence, uint16_t length) {
  write32(payload, sequence);
  for (uint16_t position = 4; position < length; ++position) {
    payload[position] = static_cast<uint8_t>(sequence + position);
  }
}

inline bool verifyPayload(const uint8_t *payload, uint32_t sequence, uint16_t length,
                          uint32_t total = MESSAGE_COUNT) {
  if (sequence == 0 || sequence > total || length != payloadLength(sequence, total) ||
      read32(payload) != sequence) {
    return false;
  }
  for (uint16_t position = 4; position < length; ++position) {
    if (payload[position] != static_cast<uint8_t>(sequence + position)) {
      return false;
    }
  }
  return true;
}

}  // namespace Step1
