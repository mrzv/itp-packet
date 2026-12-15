// Host tests for StatusGetResponsePacket: compressor frequency reported in byte 3 or, on some units, byte 13.
// Payloads are copied from a real device log (2026-12-15, upstairs heat pump). Build and run with test/run.sh.
#include <array>
#include <cstdint>
#include <string>

#include <gtest/gtest.h>

#include "host.h"
#include "itp_shim.h"
#include "itp_packets.h"

using namespace itp_packet;

namespace {

// Builds a status response from the 16 payload bytes as logged ("06.00.00...").
StatusGetResponsePacket status_packet(const std::array<uint8_t, 16> &payload) {
  RawPacket pkt(PacketType::GET_RESPONSE, 16);
  for (uint8_t i = 0; i < payload.size(); i++)
    pkt.set_payload_byte(i, payload[i]);
  return StatusGetResponsePacket(std::move(pkt));
}

// Byte 3 is 0 and byte 13 holds the frequency: 0x2E = 46 at 2815 W.
TEST(StatusFrequency, Byte13WhenByte3IsZero) {
  auto pkt = status_packet(
      {0x06, 0x00, 0x00, 0x00, 0x01, 0x0A, 0xFF, 0x97, 0x03, 0x00, 0x00, 0x00, 0x01, 0x2E, 0x00, 0x00});
  EXPECT_EQ(pkt.get_compressor_frequency(), 46);
  EXPECT_TRUE(pkt.get_operating());
  EXPECT_EQ(pkt.get_input_watts(), 2815);
}

// End of the ramp-down: 0x1E = 30 at 1675 W.
TEST(StatusFrequency, Byte13LowestRunningValue) {
  auto pkt = status_packet(
      {0x06, 0x00, 0x00, 0x00, 0x01, 0x06, 0x8B, 0x97, 0x06, 0x00, 0x00, 0x00, 0x01, 0x1E, 0x00, 0x00});
  EXPECT_EQ(pkt.get_compressor_frequency(), 30);
}

// Stopped: Operating No and byte 13 is 0, while input watts is still decaying (1675 W, stale).
TEST(StatusFrequency, StoppedReadsZero) {
  auto pkt = status_packet(
      {0x06, 0x00, 0x00, 0x00, 0x00, 0x06, 0x8B, 0x97, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  EXPECT_EQ(pkt.get_compressor_frequency(), 0);
  EXPECT_FALSE(pkt.get_operating());
  EXPECT_EQ(pkt.get_input_watts(), 1675);
}

// A unit that reports in byte 3 wins over whatever is in byte 13.
TEST(StatusFrequency, Byte3TakesPrecedence) {
  auto pkt = status_packet(
      {0x06, 0x00, 0x00, 0x32, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2E, 0x00, 0x00});
  EXPECT_EQ(pkt.get_compressor_frequency(), 50);
}

}  // namespace
