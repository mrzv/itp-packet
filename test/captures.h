// For host tests that start from a frame someone recorded: turns the notation the logs and the protocol docs use
// into a packet.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "itp_packet.h"
#include "itp_rawpacket.h"

namespace itp_test {

// A frame as the logs and the docs print one, for example "[FC.62.01.30.10]09.00.00.00.02... 52". Every pair of hex
// digits is a byte and anything else is skipped. A frame whose checksum is wrong fails the test.
inline itp_packet::RawPacket frame(const char *text) {
  uint8_t bytes[itp_packet::PACKET_MAX_SIZE] = {};
  size_t length = 0;
  int high = -1;
  for (const char *c = text; *c != '\0'; c++) {
    int value = -1;
    if (*c >= '0' && *c <= '9')
      value = *c - '0';
    else if (*c >= 'A' && *c <= 'F')
      value = *c - 'A' + 10;
    if (value < 0 || high < 0) {
      high = value;
      continue;
    }
    if (length == itp_packet::PACKET_MAX_SIZE) {
      ADD_FAILURE() << "More bytes than a packet holds: " << text;
      break;
    }
    bytes[length++] = (uint8_t) (high << 4 | value);
    high = -1;
  }
  itp_packet::RawPacket packet(bytes, (uint8_t) length);
  EXPECT_TRUE(packet.is_checksum_valid()) << text;
  return packet;
}

// The same frame as the packet class that reads it, the way the library makes one from received bytes
template<class PType> PType read_as(const char *text) {
  std::optional<PType> packet = itp_packet::Packet::try_from_raw<PType>(frame(text));
  if (!packet) {
    ADD_FAILURE() << "Not accepted as this packet type: " << text;
    return PType(frame(text));
  }
  return *packet;
}

// A packet's payload: the bytes between the header and the checksum
inline std::vector<uint8_t> payload_of(const itp_packet::RawPacket &packet) {
  return std::vector<uint8_t>(packet.get_payload_bytes(), packet.get_bytes() + packet.get_length() - 1);
}

}  // namespace itp_test
