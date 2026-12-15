// Host tests for the requests this library builds: what each setter writes, and that the result is what an MHK2
// sends for the same thing where a capture of that exists. Build and run with test/run.sh.
//
// "Captured" frames are from an MHK2 thermostat on an MSZ-FS indoor unit. "Docs" frames are sample packets from the
// protocol documentation (muart-group.github.io, developer/it-protocol).
#include <cmath>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "captures.h"
#include "itp_packets.h"

using namespace itp_packet;
using itp_test::frame;
using itp_test::payload_of;
using itp_test::read_as;

namespace {

// Captured: the MHK2 turning the unit on in heat at 18 °C. It fills the fan byte with 0xFF and leaves its flag clear.
const char *const MHK_SETS_POWER_MODE_TARGET = "[FC.41.01.30.10]01.07.00.01.01.0D.FF.00.00.00.00.00.00.00.A4.00 C4";
// Captured: the MHK2 choosing the quiet fan speed. It repeats power and mode without their flags.
const char *const MHK_SETS_TARGET_AND_FAN = "[FC.41.01.30.10]01.0C.00.01.01.0D.01.00.00.00.00.00.00.00.A4.00 BD";
// Docs.
const char *const DOCS_SETTINGS_SET = "[FC.41.01.30.10]01.07.00.01.01.00.FF.01.00.00.00.00.00.00.AE.00 C6";
// Captured: the MHK2 reporting 18 °C at the thermostat.
const char *const MHK_REMOTE_TEMPERATURE = "[FC.41.01.30.10]07.01.14.A4.00.00.00.00.00.00.00.00.00.00.00.00 BE";

// Payload bytes of a settings request
const size_t PL_FLAGS = 1, PL_FLAGS_2 = 2, PL_POWER = 3, PL_MODE = 4, PL_LEGACY_TARGET = 5, PL_FAN = 6, PL_VANE = 7,
             PL_HORIZONTAL_VANE = 13, PL_TARGET = 14;

// A settings request's payload with nothing set, plus the bytes given
std::vector<uint8_t> settings_payload(std::initializer_list<std::pair<size_t, uint8_t>> bytes) {
  std::vector<uint8_t> payload(16, 0x00);
  payload[0] = 0x01;
  for (const auto &[index, value] : bytes)
    payload[index] = value;
  return payload;
}

void expect_get_request(GetRequestPacket &request, GetCommand command) {
  const RawPacket &raw = request.raw_packet();
  EXPECT_EQ(raw.get_packet_type(), static_cast<uint8_t>(PacketType::GET_REQUEST));
  EXPECT_EQ(payload_of(raw), std::vector<uint8_t>{static_cast<uint8_t>(command)});
  EXPECT_EQ(request.get_requested_command(), command);
  EXPECT_TRUE(raw.is_checksum_valid());
}

}  // namespace

TEST(Requests, ConnectIsTheFrameTheMhkSends) {
  EXPECT_EQ(ConnectRequestPacket::instance().raw_packet(), frame("[FC.5A.01.30.02]CA.01 A8"));
}

TEST(Requests, CapabilitiesIsTheFrameTheMhkSends) {
  EXPECT_EQ(CapabilitiesRequestPacket::instance().raw_packet(), frame("[FC.5B.01.30.01]C9 AA"));
}

TEST(Requests, IdentifyAsksForCommandCd) {
  const RawPacket &raw = IdentifyCDRequestPacket::instance().raw_packet();
  EXPECT_EQ(raw.get_packet_type(), static_cast<uint8_t>(PacketType::IDENTIFY_REQUEST));
  EXPECT_EQ(payload_of(raw), std::vector<uint8_t>{0xCD});
  EXPECT_TRUE(raw.is_checksum_valid());
}

TEST(Requests, EachGetRequestAsksForItsCommand) {
  expect_get_request(GetRequestPacket::get_settings_instance(), GetCommand::SETTINGS);
  expect_get_request(GetRequestPacket::get_current_temp_instance(), GetCommand::CURRENT_TEMP);
  expect_get_request(GetRequestPacket::get_error_info_instance(), GetCommand::ERROR_INFO);
  expect_get_request(GetRequestPacket::get_status_instance(), GetCommand::STATUS);
  expect_get_request(GetRequestPacket::get_runstate_instance(), GetCommand::RUN_STATE);
  expect_get_request(GetRequestPacket::get_zone_instance(), GetCommand::ZONE_STATE);
  expect_get_request(GetRequestPacket::get_functions_1_instance(), GetCommand::FUNCTIONS_1);
  expect_get_request(GetRequestPacket::get_functions_2_instance(), GetCommand::FUNCTIONS_2);
}

TEST(SettingsSetRequest, StartsWithNothingSet) {
  SettingsSetRequestPacket request;
  EXPECT_EQ(request.raw_packet().get_packet_type(), static_cast<uint8_t>(PacketType::SET_REQUEST));
  EXPECT_EQ(payload_of(request.raw_packet()), settings_payload({}));
  EXPECT_TRUE(request.is_checksum_valid());
}

// Each setter writes its own byte and raises its own flag; the rest of the payload stays as it was
TEST(SettingsSetRequest, EachSetterWritesItsByteAndItsFlag) {
  SettingsSetRequestPacket power_on;
  power_on.set_power(true);
  EXPECT_EQ(payload_of(power_on.raw_packet()), settings_payload({{PL_FLAGS, 0x01}, {PL_POWER, 0x01}}));

  SettingsSetRequestPacket power_off;
  power_off.set_power(false);
  EXPECT_EQ(payload_of(power_off.raw_packet()), settings_payload({{PL_FLAGS, 0x01}}));

  SettingsSetRequestPacket mode;
  mode.set_mode(SettingsSetRequestPacket::MODE_BYTE_COOL);
  EXPECT_EQ(payload_of(mode.raw_packet()), settings_payload({{PL_FLAGS, 0x02}, {PL_MODE, 0x03}}));

  SettingsSetRequestPacket target;
  target.set_target_temperature(18.0f);
  EXPECT_EQ(payload_of(target.raw_packet()),
            settings_payload({{PL_FLAGS, 0x04}, {PL_LEGACY_TARGET, 0x0D}, {PL_TARGET, 0xA4}}));

  SettingsSetRequestPacket fan;
  fan.set_fan(SettingsSetRequestPacket::FAN_3);
  EXPECT_EQ(payload_of(fan.raw_packet()), settings_payload({{PL_FLAGS, 0x08}, {PL_FAN, 0x05}}));

  SettingsSetRequestPacket vane;
  vane.set_vane(SettingsSetRequestPacket::VANE_SWING);
  EXPECT_EQ(payload_of(vane.raw_packet()), settings_payload({{PL_FLAGS, 0x10}, {PL_VANE, 0x07}}));

  SettingsSetRequestPacket horizontal_vane;
  horizontal_vane.set_horizontal_vane(SettingsSetRequestPacket::HV_CENTER);
  EXPECT_EQ(payload_of(horizontal_vane.raw_packet()),
            settings_payload({{PL_FLAGS_2, 0x01}, {PL_HORIZONTAL_VANE, 0x03}}));

  EXPECT_TRUE(horizontal_vane.is_checksum_valid());
}

TEST(SettingsSetRequest, PowerModeAndTargetMatchTheMhk) {
  SettingsSetRequestPacket request;
  request.set_power(true).set_mode(SettingsSetRequestPacket::MODE_BYTE_HEAT).set_target_temperature(18.0f);

  std::vector<uint8_t> from_mhk = payload_of(frame(MHK_SETS_POWER_MODE_TARGET));
  from_mhk[PL_FAN] = 0x00;  // The MHK2's filler for a field it isn't setting
  EXPECT_EQ(payload_of(request.raw_packet()), from_mhk);
}

TEST(SettingsSetRequest, TargetAndFanMatchTheMhk) {
  SettingsSetRequestPacket request;
  request.set_target_temperature(18.0f).set_fan(SettingsSetRequestPacket::FAN_QUIET);

  const std::vector<uint8_t> ours = payload_of(request.raw_packet());
  const std::vector<uint8_t> from_mhk = payload_of(frame(MHK_SETS_TARGET_AND_FAN));
  for (const size_t index : {PL_FLAGS, PL_FLAGS_2, PL_LEGACY_TARGET, PL_FAN, PL_TARGET})
    EXPECT_EQ(ours[index], from_mhk[index]) << "payload byte " << index;
}

// 10 °C: the pair of bytes the unit itself reports for that target
TEST(SettingsSetRequest, TargetBelowTheLegacyRangeStillSendsTheEnhancedByte) {
  SettingsSetRequestPacket request;
  request.set_target_temperature(10.0f);
  EXPECT_EQ(payload_of(request.raw_packet()),
            settings_payload({{PL_FLAGS, 0x04}, {PL_LEGACY_TARGET, 0x0F}, {PL_TARGET, 0x94}}));
}

TEST(SettingsSetRequest, NoTargetIsSentForNan) {
  SettingsSetRequestPacket request;
  request.set_target_temperature(std::nanf(""));
  EXPECT_EQ(payload_of(request.raw_packet()), settings_payload({}));
}

TEST(SettingsSetRequest, ReadsWhatTheMhkSent) {
  const SettingsSetRequestPacket request(frame(MHK_SETS_POWER_MODE_TARGET));
  EXPECT_EQ(request.get_flags(), 0x07);
  EXPECT_EQ(request.get_power(), 1);
  EXPECT_EQ(request.get_mode(), SettingsSetRequestPacket::MODE_BYTE_HEAT);
  EXPECT_FLOAT_EQ(request.get_target_temp(), 18.0f);

  const SettingsSetRequestPacket quiet(frame(MHK_SETS_TARGET_AND_FAN));
  EXPECT_EQ(quiet.get_flags(), 0x0C);
  EXPECT_EQ(quiet.get_fan(), SettingsSetRequestPacket::FAN_QUIET);
}

// The docs' sample has a legacy byte of 0x00 (31 °C) beside an enhanced byte for 23 °C, and say the enhanced one wins
TEST(SettingsSetRequest, EnhancedTargetWinsOverTheLegacyByte) {
  const SettingsSetRequestPacket request(frame(DOCS_SETTINGS_SET));
  EXPECT_FLOAT_EQ(request.get_target_temp(), 23.0f);
  EXPECT_EQ(request.get_vane(), SettingsSetRequestPacket::VANE_1);
}

// This library sends a shorter payload than the MHK2 does; the bytes that carry the reading are the same
TEST(RemoteTemperatureSetRequest, TemperatureBytesMatchTheMhk) {
  RemoteTemperatureSetRequestPacket request;
  request.set_remote_temperature(18.0f);

  const std::vector<uint8_t> ours = payload_of(request.raw_packet());
  const std::vector<uint8_t> from_mhk = payload_of(frame(MHK_REMOTE_TEMPERATURE));
  ASSERT_EQ(ours.size(), 4u);
  EXPECT_EQ(ours, std::vector<uint8_t>(from_mhk.begin(), from_mhk.begin() + 4));
  EXPECT_TRUE(request.is_checksum_valid());
}

TEST(RemoteTemperatureSetRequest, ReadsWhatTheMhkSent) {
  const auto request = read_as<RemoteTemperatureSetRequestPacket>(MHK_REMOTE_TEMPERATURE);
  EXPECT_FLOAT_EQ(request.get_remote_temperature(), 18.0f);
  EXPECT_FALSE(request.get_use_internal_temperature());
}

// Per the docs, flags 0x00 tells the unit to use its own sensor and 0x01 that a remote temperature follows
TEST(RemoteTemperatureSetRequest, InternalTemperatureClearsTheFlag) {
  RemoteTemperatureSetRequestPacket request;
  request.set_remote_temperature(18.0f);
  EXPECT_FALSE(request.get_use_internal_temperature());

  request.set_use_internal_temperature(true);
  EXPECT_EQ(request.get_flags(), 0x00);
  EXPECT_TRUE(request.get_use_internal_temperature());

  request.set_use_internal_temperature(false);
  EXPECT_EQ(request.get_flags(), 0x01);
}

// Only the filter byte. Which of the two flag bytes goes with it is not asserted: the docs' table for this command
// can be read either way.
TEST(SetRunStateRequest, FilterResetWritesItsByte) {
  SetRunStatePacket request;
  EXPECT_EQ(request.raw_packet().get_packet_type(), static_cast<uint8_t>(PacketType::SET_REQUEST));
  EXPECT_EQ(request.raw_packet().get_command(), static_cast<uint8_t>(SetCommand::RUN_STATE));
  EXPECT_FALSE(request.get_filter_reset());

  request.set_filter_reset(true);
  EXPECT_EQ(request.raw_packet().get_payload_byte(3), 0x01);
  EXPECT_TRUE(request.get_filter_reset());
  EXPECT_TRUE(request.is_checksum_valid());
}
