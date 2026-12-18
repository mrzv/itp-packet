// Host tests that a thermostat's request reaches the heat pump and the heat pump's answer reaches the thermostat.
// Deliberately few and loose: they check that the bytes arrive at each end, not how or when. Build and run with
// test/run.sh.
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
  void write_array(const uint8_t *data, size_t len) override {
    FakeUart::write_array(data, len);
    const uint8_t type = data[PACKET_HEADER_INDEX_PACKET_TYPE];
    const uint8_t command = data[PACKET_HEADER_SIZE];
    if (type == static_cast<uint8_t>(PacketType::GET_REQUEST) &&
        command == static_cast<uint8_t>(GetCommand::SETTINGS)) {
      push(frame(SETTINGS_RESPONSE));
    } else if (type == static_cast<uint8_t>(PacketType::SET_REQUEST)) {
      push(frame(SET_RESPONSE));
    } else {
      RawPacket response(static_cast<PacketType>(type + 0x20), 16);
      response.set_payload_byte(0, command);
      push(response);
    }
  }
};

class ThermostatToHeatpump : public itp_test::ClockTest {
 protected:
  Unit heatpump_uart;
  FakeUart thermostat_uart;
  ITPSystemState state;
  Heatpump heatpump{&heatpump_uart, &state};
  Thermostat thermostat{&thermostat_uart, &heatpump, &state};

  // Lets both sides run until something has been written to the thermostat, or for five seconds of their time
  void run_until_the_thermostat_is_answered() {
    for (uint32_t end = now_ms + 5000; now_ms < end && thermostat_uart.written.empty(); now_ms += 10) {
      thermostat.loop();
      heatpump.loop();
    }
  }

  void expect_relay(const RawPacket &request, const RawPacket &expected) {
    heatpump_uart.written.clear();
    thermostat_uart.written.clear();
    thermostat_uart.push(request);
    run_until_the_thermostat_is_answered();

    const auto &written = heatpump_uart.written;
    const std::vector<uint8_t> bytes(expected.get_bytes(), expected.get_bytes() + expected.get_length());
    EXPECT_NE(std::find(written.begin(), written.end(), bytes), written.end()) << request.to_string();
    EXPECT_FALSE(thermostat_uart.written.empty()) << "nothing was sent back to the thermostat";
  }
};

}  // namespace

TEST_F(ThermostatToHeatpump, PaddedSettingsGetIsShortenedAndItsResponseComesBackUnchanged) {
  expect_relay(frame(SETTINGS_GET_REQUEST), frame("[FC.42.01.30.01]02 8A"));
  ASSERT_EQ(thermostat_uart.written.size(), 1u);
  EXPECT_EQ(thermostat_uart.written.front(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, OnlyKnownZeroPaddedGetsAreShortened) {
  for (GetCommand command :
       {GetCommand::SETTINGS, GetCommand::CURRENT_TEMP, GetCommand::ERROR_INFO, GetCommand::RUN_STATE}) {
    RawPacket padded(PacketType::GET_REQUEST, 16);
    padded.set_payload_byte(0, static_cast<uint8_t>(command));
    RawPacket compact(PacketType::GET_REQUEST, 1);
    compact.set_payload_byte(0, static_cast<uint8_t>(command));
    expect_relay(padded, compact);
    expect_relay(compact, compact);

    for (uint8_t i = 1; i < 16; i++) {
      RawPacket extended = padded;
      extended.set_payload_byte(i, 1);
      expect_relay(extended, extended);
    }
  }
}

TEST_F(ThermostatToHeatpump, OtherCommandsHeadersAndLengthsArePassedThrough) {
  for (uint8_t command : {0x06, 0x15, 0xA9, 0xFF}) {
    RawPacket request(PacketType::GET_REQUEST, 16);
    request.set_payload_byte(0, command);
    expect_relay(request, request);
  }
  auto variant = frame("[FC.42.01.31.10]02.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00 7A");
  expect_relay(variant, variant);
  RawPacket shorter(PacketType::GET_REQUEST, 15);
  shorter.set_payload_byte(0, static_cast<uint8_t>(GetCommand::SETTINGS));
  expect_relay(shorter, shorter);
}

TEST_F(ThermostatToHeatpump, SetRequestReachesTheHeatpumpAndItsResponseComesBack) {
  expect_relay(frame(SETTINGS_SET_REQUEST), frame(SETTINGS_SET_REQUEST));
  ASSERT_EQ(thermostat_uart.written.size(), 1u);
  EXPECT_EQ(thermostat_uart.written.front(), bytes_of(SET_RESPONSE));
}
