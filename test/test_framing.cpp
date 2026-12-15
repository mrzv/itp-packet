// Host tests for framing: the checksum in RawPacket, and how ITPPacketReader finds frames in the bytes on a UART.
// Build and run with test/run.sh.
//
// The frames are captures from an MSZ-FS indoor unit with an MHK2 thermostat.
#include <cstdint>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "host.h"
#include "itp_rawpacket.h"
#include "itp_requests.h"

using namespace itp_packet;
using itp_test::FakeUart;

namespace {

using Frame = std::vector<uint8_t>;

// From the MHK2
const Frame CONNECT_REQUEST = {0xFC, 0x5A, 0x01, 0x30, 0x02, 0xCA, 0x01, 0xA8};
const Frame REMOTE_TEMPERATURE_SET = {0xFC, 0x41, 0x01, 0x30, 0x10, 0x07, 0x01, 0x14, 0xA4, 0x00, 0x00,
                                      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xBE};
// From the unit
const Frame SETTINGS_RESPONSE = {0xFC, 0x62, 0x01, 0x30, 0x10, 0x02, 0x00, 0x00, 0x01, 0x01, 0x0D,
                                 0x00, 0x00, 0x00, 0x00, 0x00, 0xA4, 0x00, 0x00, 0x00, 0x00, 0xA8};
const Frame CURRENT_TEMP_RESPONSE = {0xFC, 0x62, 0x01, 0x30, 0x10, 0x03, 0x00, 0x00, 0x08, 0x00, 0x01,
                                     0xA4, 0xA4, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0B};
const Frame RUN_STATE_RESPONSE = {0xFC, 0x62, 0x01, 0x30, 0x10, 0x09, 0x00, 0x00, 0x00, 0x02, 0x00,
                                  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x52};
// From this library, answering the MHK2's connect request
const Frame CONNECT_RESPONSE = {0xFC, 0x7A, 0x01, 0x30, 0x01, 0x00, 0x54};

const Frame *const CAPTURED_FRAMES[] = {&CONNECT_REQUEST,       &REMOTE_TEMPERATURE_SET, &SETTINGS_RESPONSE,
                                        &CURRENT_TEMP_RESPONSE, &RUN_STATE_RESPONSE,     &CONNECT_RESPONSE};

RawPacket raw(const Frame &frame) { return RawPacket(frame.data(), frame.size()); }

Frame bytes_of(const RawPacket &packet) { return Frame(packet.get_bytes(), packet.get_bytes() + packet.get_length()); }

// ITPPacketReader as Heatpump and Thermostat use it, with the two methods they call made public
struct Reader : ITPPacketReader {
  explicit Reader(FakeUart *uart) : ITPPacketReader(uart, "test") {}
  using ITPPacketReader::check_for_packet;
  using ITPPacketReader::discard_pending_bytes;
};

class PacketReader : public ::testing::Test {
 protected:
  FakeUart uart;
  Reader reader{&uart};

  // Everything the reader makes of the bytes that have arrived. It gets many more turns than any test needs: how
  // many calls a frame takes is not what is being tested.
  std::vector<Frame> read_all() {
    std::vector<Frame> frames;
    for (int i = 0; i < 100; i++) {
      if (std::optional<RawPacket> packet = reader.check_for_packet())
        frames.push_back(bytes_of(*packet));
    }
    return frames;
  }
};

}  // namespace

TEST(RawPacketChecksum, CapturedFramesAreValid) {
  for (const Frame *frame : CAPTURED_FRAMES)
    EXPECT_TRUE(raw(*frame).is_checksum_valid()) << raw(*frame).to_string();
}

TEST(RawPacketChecksum, AnyChangedByteIsNoticed) {
  for (const Frame *frame : CAPTURED_FRAMES) {
    for (size_t i = 0; i < frame->size(); i++) {
      Frame changed = *frame;
      changed[i] ^= 0x01;
      EXPECT_FALSE(raw(changed).is_checksum_valid()) << "byte " << i << " of " << raw(*frame).to_string();
    }
  }
}

TEST(RawPacketChecksum, BuiltPacketMatchesTheCapturedFrame) {
  RawPacket built(PacketType::CONNECT_REQUEST, 2);
  built.set_payload_byte(0, 0xCA).set_payload_byte(1, 0x01);
  EXPECT_EQ(bytes_of(built), CONNECT_REQUEST);

  const uint8_t payload[] = {0x07, 0x01, 0x14, 0xA4};
  RawPacket built_in_one_go(PacketType::SET_REQUEST, 16);
  built_in_one_go.set_payload_bytes(0, payload, sizeof(payload));
  EXPECT_EQ(bytes_of(built_in_one_go), REMOTE_TEMPERATURE_SET);
}

TEST(RawPacketChecksum, StaysValidAsThePayloadChanges) {
  RawPacket packet(PacketType::GET_REQUEST, 16);
  EXPECT_TRUE(packet.is_checksum_valid());
  for (uint8_t i = 0; i < 16; i++) {
    packet.set_payload_byte(i, 0xF0 + i);
    EXPECT_TRUE(packet.is_checksum_valid()) << "after payload byte " << +i;
  }
}

TEST_F(PacketReader, ReturnsAWholeFrame) {
  uart.push(SETTINGS_RESPONSE);
  EXPECT_EQ(read_all(), std::vector<Frame>{SETTINGS_RESPONSE});
}

TEST_F(PacketReader, ReadsTheShortestAndTheLongestFrames) {
  uart.push(CONNECT_RESPONSE);
  uart.push(SETTINGS_RESPONSE);
  EXPECT_EQ(read_all(), (std::vector<Frame>{CONNECT_RESPONSE, SETTINGS_RESPONSE}));
}

TEST_F(PacketReader, WaitsForAFrameThatArrivesInPieces) {
  for (size_t i = 0; i < CURRENT_TEMP_RESPONSE.size(); i++) {
    uart.push(&CURRENT_TEMP_RESPONSE[i], 1);
    const std::vector<Frame> frames = read_all();
    if (i < CURRENT_TEMP_RESPONSE.size() - 1)
      EXPECT_TRUE(frames.empty()) << "after byte " << i;
    else
      EXPECT_EQ(frames, std::vector<Frame>{CURRENT_TEMP_RESPONSE});
  }
}

TEST_F(PacketReader, ReadsFramesThatArriveBackToBack) {
  uart.push(CONNECT_REQUEST);
  uart.push(SETTINGS_RESPONSE);
  uart.push(CURRENT_TEMP_RESPONSE);
  EXPECT_EQ(read_all(), (std::vector<Frame>{CONNECT_REQUEST, SETTINGS_RESPONSE, CURRENT_TEMP_RESPONSE}));
}

TEST_F(PacketReader, SkipsNoiseBeforeAFrame) {
  uart.push(Frame{0x00, 0x62, 0x7F, 0xFF, 0x01, 0x30, 0x10});
  uart.push(SETTINGS_RESPONSE);
  EXPECT_EQ(read_all(), std::vector<Frame>{SETTINGS_RESPONSE});
}

TEST_F(PacketReader, DropsAFrameWithABadChecksum) {
  Frame damaged = SETTINGS_RESPONSE;
  damaged[10] ^= 0x04;  // One bit of the payload flipped on the line
  uart.push(damaged);
  uart.push(CURRENT_TEMP_RESPONSE);
  EXPECT_EQ(read_all(), std::vector<Frame>{CURRENT_TEMP_RESPONSE});
}

TEST_F(PacketReader, DropsAFrameLongerThanAPacketCanBe) {
  Frame oversized = SETTINGS_RESPONSE;
  oversized[PACKET_HEADER_INDEX_PAYLOAD_LENGTH] = PACKET_MAX_SIZE - PACKET_HEADER_SIZE;  // One more than fits
  uart.push(oversized);
  uart.push(CURRENT_TEMP_RESPONSE);
  EXPECT_EQ(read_all(), std::vector<Frame>{CURRENT_TEMP_RESPONSE});
}

// A frame that stops part-way is completed with the start of the next one, so that next frame is lost with it (see
// the note on check_for_packet). What matters is that nothing damaged comes out and reading carries on after that.
TEST_F(PacketReader, RecoversAfterAFrameThatStopsPartWay) {
  uart.push(SETTINGS_RESPONSE.data(), 10);
  uart.push(CURRENT_TEMP_RESPONSE);
  uart.push(RUN_STATE_RESPONSE);
  uart.push(SETTINGS_RESPONSE);

  const std::vector<Frame> frames = read_all();
  ASSERT_FALSE(frames.empty());
  for (const Frame &frame : frames)
    EXPECT_TRUE(frame == CURRENT_TEMP_RESPONSE || frame == RUN_STATE_RESPONSE || frame == SETTINGS_RESPONSE);
  EXPECT_EQ(frames.back(), SETTINGS_RESPONSE);
}

TEST_F(PacketReader, DiscardForgetsAFrameThatHasPartlyArrived) {
  uart.push(SETTINGS_RESPONSE.data(), 10);
  EXPECT_TRUE(read_all().empty());

  EXPECT_EQ(reader.discard_pending_bytes(), 10u);

  uart.push(CURRENT_TEMP_RESPONSE);
  EXPECT_EQ(read_all(), std::vector<Frame>{CURRENT_TEMP_RESPONSE});
}
