// Host tests for the bytes exchanged between the thermostat and the heat pump. Build and run with test/run.sh.
//
// The frames are captures from an MSZ-FS indoor unit with an MHK2 thermostat.
#include <algorithm>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "captures.h"
#include "host.h"
#include "itp_heatpump.h"
#include "itp_packets.h"
#include "itp_thermostat.h"

using namespace itp_packet;
using itp_test::FakeUart;
using itp_test::frame;
using itp_test::now_ms;

namespace {

// From the MHK2: asking for the settings, and setting power, mode and an 18 °C target
const char *const SETTINGS_GET_REQUEST = "[FC.42.01.30.10]02.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00 7B";
const char *const SETTINGS_SET_REQUEST = "[FC.41.01.30.10]01.07.00.01.01.0D.FF.00.00.00.00.00.00.00.A4.00 C4";
const char *const SHORT_SETTINGS_GET = "[FC.42.01.30.01]02 8A";
// From the unit
const char *const SETTINGS_RESPONSE = "[FC.62.01.30.10]02.00.00.01.01.0D.00.00.00.00.00.A4.00.00.00.00 A8";
const char *const SET_RESPONSE = "[FC.61.01.30.10]00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00 5E";

// A frame's bytes, as the UART keeps what is written to it
std::vector<uint8_t> bytes_of(const char *text) {
  const RawPacket packet = frame(text);
  return std::vector<uint8_t>(packet.get_bytes(), packet.get_bytes() + packet.get_length());
}

// A heat pump on the other end of the UART. It answers a settings request and a set request with the captured
// frames, and anything else (the library's own connect and update requests) with an empty response of the right type.
struct Unit : FakeUart {
  bool acknowledge_sets = true;

  void write_array(const uint8_t *data, size_t len) override {
    FakeUart::write_array(data, len);
    const uint8_t type = data[PACKET_HEADER_INDEX_PACKET_TYPE];
    const uint8_t command = data[PACKET_HEADER_SIZE];
    if (type == static_cast<uint8_t>(PacketType::GET_REQUEST) &&
        command == static_cast<uint8_t>(GetCommand::SETTINGS)) {
      push(frame(SETTINGS_RESPONSE));
    } else if (type == static_cast<uint8_t>(PacketType::SET_REQUEST)) {
      if (acknowledge_sets)
        push(frame(SET_RESPONSE));
    } else {
      RawPacket response(static_cast<PacketType>(type + 0x20), 16);
      response.set_payload_byte(0, command);
      push(response);
    }
  }
};

// Start each wire-format check with a cold cache and no other requests queued.
void expect_forwarded_get(const RawPacket &request, const RawPacket &expected) {
  FakeUart wall, unit;
  ITPSystemState state;
  Heatpump heatpump(&unit, &state);
  Thermostat thermostat(&wall, &heatpump, &state);
  wall.push(request);
  thermostat.loop();
  heatpump.loop();
  ASSERT_EQ(unit.written.size(), 1U);
  const auto *bytes = expected.get_bytes();
  EXPECT_EQ(unit.written.front(), std::vector<uint8_t>(bytes, bytes + expected.get_length())) << request.to_string();
}

class ThermostatToHeatpump : public itp_test::ClockTest {
 protected:
  Unit heatpump_uart;
  FakeUart thermostat_uart;
  ITPSystemState state;
  Heatpump heatpump{&heatpump_uart, &state};
  Thermostat thermostat{&thermostat_uart, &heatpump, &state};

  // Lets both sides run until something has been written to the thermostat, or for five seconds of their time
  void run_until_the_thermostat_is_answered() {
    const auto before = thermostat_uart.written.size();
    for (const auto start = now_ms; now_ms - start < 5000 && thermostat_uart.written.size() == before; now_ms += 10) {
      thermostat.loop();
      heatpump.loop();
    }
  }

  bool reached_the_heatpump(const char *text) const {
    const auto &written = heatpump_uart.written;
    return std::find(written.begin(), written.end(), bytes_of(text)) != written.end();
  }
};

}  // namespace

TEST_F(ThermostatToHeatpump, GetRequestReachesTheHeatpumpAndItsResponseComesBack) {
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  run_until_the_thermostat_is_answered();

  EXPECT_TRUE(reached_the_heatpump(SHORT_SETTINGS_GET));
  ASSERT_FALSE(thermostat_uart.written.empty()) << "nothing was sent back to the thermostat";
  EXPECT_EQ(thermostat_uart.written.front(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, OnlyThePaddingOfOrdinaryWallPollsIsRemoved) {
  for (GetCommand command :
       {GetCommand::SETTINGS, GetCommand::CURRENT_TEMP, GetCommand::ERROR_INFO, GetCommand::RUN_STATE}) {
    RawPacket request(PacketType::GET_REQUEST, 16);
    request.set_payload_byte(0, static_cast<uint8_t>(command));
    RawPacket expected(PacketType::GET_REQUEST, 1);
    expected.set_payload_byte(0, static_cast<uint8_t>(command));
    expect_forwarded_get(request, expected);
    for (uint8_t i = 1; i < 16; ++i) {
      auto parameter = request;
      parameter.set_payload_byte(i, 1);
      expect_forwarded_get(parameter, parameter);
    }
  }
}

TEST_F(ThermostatToHeatpump, OtherCommandsHeadersAndLengthsReachTheUnitUnchanged) {
  for (uint8_t command : {0x06, 0x15, 0x20, 0x22, 0xA9, 0xAB, 0xFF}) {
    RawPacket request(PacketType::GET_REQUEST, 16);
    request.set_payload_byte(0, command);
    expect_forwarded_get(request, request);
  }
  auto variant = frame("[FC.42.01.31.10]02.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00 7A");
  expect_forwarded_get(variant, variant);
  RawPacket shorter(PacketType::GET_REQUEST, 15);
  shorter.set_payload_byte(0, static_cast<uint8_t>(GetCommand::SETTINGS));
  expect_forwarded_get(shorter, shorter);
  expect_forwarded_get(frame(SHORT_SETTINGS_GET), frame(SHORT_SETTINGS_GET));
}

TEST_F(ThermostatToHeatpump, SuccessiveSetsAreAcknowledgedImmediatelyAndForwardedOnceInOrder) {
  auto second = frame(SETTINGS_SET_REQUEST);
  second.set_payload_byte(3, 0);
  thermostat_uart.push(frame(SETTINGS_SET_REQUEST));
  thermostat.loop();
  thermostat_uart.push(second);
  thermostat.loop();  // No heat pump loop or reply yet.
  ASSERT_EQ(thermostat_uart.written.size(), 2U);
  EXPECT_EQ(thermostat_uart.written.front(), bytes_of(SET_RESPONSE));
  EXPECT_EQ(thermostat_uart.written.back(), bytes_of(SET_RESPONSE));

  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  run_until_the_thermostat_is_answered();
  const auto &sent = heatpump_uart.written;
  ASSERT_GE(sent.size(), 3U);
  EXPECT_EQ(sent[0], bytes_of(SETTINGS_SET_REQUEST));
  EXPECT_EQ(sent[1], std::vector<uint8_t>(second.get_bytes(), second.get_bytes() + second.get_length()));
  EXPECT_EQ(sent[2], bytes_of(SHORT_SETTINGS_GET));
  ASSERT_EQ(thermostat_uart.written.size(), 3U);
  EXPECT_EQ(thermostat_uart.written.back(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, OneIncomingByteSuppressesTheOldReplyButPreservesTheNextRequest) {
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  thermostat.loop();
  heatpump.loop();
  ASSERT_TRUE(reached_the_heatpump(SHORT_SETTINGS_GET));

  auto next = frame(SETTINGS_GET_REQUEST);
  next.set_payload_byte(0, static_cast<uint8_t>(GetCommand::CURRENT_TEMP));
  thermostat_uart.push(next.get_bytes(), 1);
  heatpump.loop();  // The settings response arrives after the first byte of the temperature GET.
  EXPECT_TRUE(thermostat_uart.written.empty());
  EXPECT_TRUE(state.check_heatpump_cache<SettingsGetResponsePacket>());

  thermostat_uart.push(next.get_bytes() + 1, next.get_length() - 1);
  run_until_the_thermostat_is_answered();
  ASSERT_EQ(thermostat_uart.written.size(), 1U);
  const auto &reply = thermostat_uart.written.front();
  ASSERT_EQ(reply.size(), 22U);
  EXPECT_EQ(reply[PACKET_HEADER_INDEX_PACKET_TYPE], static_cast<uint8_t>(PacketType::GET_RESPONSE));
  EXPECT_EQ(reply[PACKET_HEADER_SIZE], next.get_command());
}

TEST_F(ThermostatToHeatpump, OnlyTheLastBufferedRequestGetsAnAnswerButTheSetStillReachesTheUnit) {
  state.cache_heatpump_packet(SettingsGetResponsePacket(frame(SETTINGS_RESPONSE)));
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  thermostat_uart.push(frame(SETTINGS_SET_REQUEST));
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  thermostat.loop();  // Cached GET
  thermostat.loop();  // Immediate SET acknowledgement
  EXPECT_TRUE(thermostat_uart.written.empty());

  run_until_the_thermostat_is_answered();
  ASSERT_GE(heatpump_uart.written.size(), 2U);
  EXPECT_EQ(heatpump_uart.written[0], bytes_of(SETTINGS_SET_REQUEST));
  EXPECT_EQ(heatpump_uart.written[1], bytes_of(SHORT_SETTINGS_GET));
  ASSERT_EQ(thermostat_uart.written.size(), 1U);
  EXPECT_EQ(thermostat_uart.written.front(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, AFullCommandQueueDoesNotDropAnAcknowledgedSet) {
  for (size_t i = 0; i < MAX_INFLIGHT_COMMANDS; ++i)
    ASSERT_TRUE(heatpump.send_command(ClimateCommand().power(false)));
  thermostat_uart.push(frame(SETTINGS_SET_REQUEST));
  thermostat.loop();
  ASSERT_EQ(thermostat_uart.written.size(), 1U);
  EXPECT_EQ(thermostat_uart.written.front(), bytes_of(SET_RESPONSE));

  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  run_until_the_thermostat_is_answered();
  EXPECT_TRUE(reached_the_heatpump(SETTINGS_SET_REQUEST));
  ASSERT_EQ(thermostat_uart.written.size(), 2U);
  EXPECT_EQ(thermostat_uart.written.back(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, ARepeatGetsTheSameAnswerWithoutAnotherRoundTripOrRenewingItsAge) {
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  thermostat.loop();
  heatpump.loop();
  heatpump.loop();  // Receive the settings at time zero.
  ASSERT_EQ(thermostat_uart.written.size(), 1U);
  heatpump_uart.written.clear();

  now_ms = 3000;
  EXPECT_TRUE(state.check_heatpump_cache<SettingsGetResponsePacket>());
  now_ms = 3001;
  EXPECT_FALSE(state.check_heatpump_cache<SettingsGetResponsePacket>());

  now_ms = 10000;
  thermostat_uart.push(GetRequestPacket::get_settings_instance().raw_packet());
  thermostat.loop();  // No heat pump loop or reply needed.
  ASSERT_EQ(thermostat_uart.written.size(), 2U);
  EXPECT_EQ(thermostat_uart.written.back(), bytes_of(SETTINGS_RESPONSE));
  EXPECT_TRUE(heatpump_uart.written.empty());

  now_ms = 10001;
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  run_until_the_thermostat_is_answered();
  EXPECT_TRUE(reached_the_heatpump(SHORT_SETTINGS_GET));
  ASSERT_EQ(thermostat_uart.written.size(), 3U);
  EXPECT_EQ(thermostat_uart.written.back(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, TheCachedAnswerUsesTheCurrentMhkSettingsWithoutChangingTheHeatpumpReading) {
  state.cache_heatpump_packet(SettingsGetResponsePacket(frame(SETTINGS_RESPONSE)));
  thermostat.enchanced_mhk(true);
  thermostat.set_auto_mode(1);
  thermostat.mhk_fahrenheit_correction(true);
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  thermostat.loop();

  SettingsGetResponsePacket expected(frame(SETTINGS_RESPONSE));
  expected.set_mode(SettingsSetRequestPacket::MODE_BYTE_AUTO);
  expected.set_target_temperature(mhk_temp_from_actual(18.0f));
  const auto &raw = expected.raw_packet();
  ASSERT_EQ(thermostat_uart.written.size(), 1U);
  EXPECT_EQ(thermostat_uart.written.back(), std::vector<uint8_t>(raw.get_bytes(), raw.get_bytes() + raw.get_length()));

  thermostat.set_auto_mode(0);
  thermostat.mhk_fahrenheit_correction(false);
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  thermostat.loop();
  ASSERT_EQ(thermostat_uart.written.size(), 2U);
  EXPECT_EQ(thermostat_uart.written.back(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, UnknownGetCommandsStillReachTheHeatpump) {
  state.cache_heatpump_packet(SettingsGetResponsePacket(frame(SETTINGS_RESPONSE)));
  auto request = frame(SETTINGS_GET_REQUEST);
  request.set_payload_byte(0, 0xFE);
  thermostat_uart.push(request);
  run_until_the_thermostat_is_answered();
  ASSERT_FALSE(heatpump_uart.written.empty());
  EXPECT_EQ(heatpump_uart.written.front(), std::vector<uint8_t>(request.get_bytes(), request.get_bytes() + 22));
}

TEST_F(ThermostatToHeatpump, AWallWriteInvalidatesSettingsForBothReadersEvenIfTheAckIsLost) {
  state.cache_heatpump_packet(SettingsGetResponsePacket(frame(SETTINGS_RESPONSE)));
  heatpump_uart.acknowledge_sets = false;
  thermostat_uart.push(frame(SETTINGS_SET_REQUEST));
  thermostat.loop();
  ASSERT_EQ(thermostat_uart.written.size(), 1U);
  EXPECT_EQ(thermostat_uart.written.front(), bytes_of(SET_RESPONSE));
  EXPECT_FALSE(state.check_heatpump_cache<SettingsGetResponsePacket>());
  heatpump.loop();
  ASSERT_TRUE(reached_the_heatpump(SETTINGS_SET_REQUEST));
  EXPECT_FALSE(state.check_heatpump_cache<SettingsGetResponsePacket>());

  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  run_until_the_thermostat_is_answered();
  EXPECT_TRUE(reached_the_heatpump(SHORT_SETTINGS_GET));
  ASSERT_EQ(thermostat_uart.written.size(), 2U);
  EXPECT_EQ(thermostat_uart.written.back(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, AQueuedAdapterWriteIsNotOvertakenEvenIfItsAckIsLost) {
  state.cache_heatpump_packet(SettingsGetResponsePacket(frame(SETTINGS_RESPONSE)));
  heatpump_uart.acknowledge_sets = false;
  ASSERT_TRUE(heatpump.send_command(ClimateCommand().power(true)));
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  run_until_the_thermostat_is_answered();

  ASSERT_FALSE(heatpump_uart.written.empty());
  EXPECT_EQ(heatpump_uart.written.front()[PACKET_HEADER_INDEX_PACKET_TYPE],
            static_cast<uint8_t>(PacketType::SET_REQUEST));
  EXPECT_TRUE(reached_the_heatpump(SHORT_SETTINGS_GET));
  ASSERT_EQ(thermostat_uart.written.size(), 1U);
  EXPECT_EQ(thermostat_uart.written.back(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, AReadAheadOfAnAdapterWriteCannotAnswerTheNextGet) {
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  thermostat.loop();
  ASSERT_TRUE(heatpump.send_command(ClimateCommand().power(false)));
  run_until_the_thermostat_is_answered();
  ASSERT_TRUE(reached_the_heatpump(SHORT_SETTINGS_GET));
  heatpump_uart.written.clear();
  EXPECT_FALSE(state.check_heatpump_cache<SettingsGetResponsePacket>());
  heatpump.loop();  // Send the queued SET after the first GET's response arrived.
  EXPECT_FALSE(state.check_heatpump_cache<SettingsGetResponsePacket>());
  thermostat_uart.push(frame(SETTINGS_GET_REQUEST));
  run_until_the_thermostat_is_answered();
  EXPECT_TRUE(reached_the_heatpump(SHORT_SETTINGS_GET));
  EXPECT_EQ(thermostat_uart.written.size(), 2U);
}
