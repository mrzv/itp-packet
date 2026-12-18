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
    for (now_ms = 0; now_ms < 5000 && thermostat_uart.written.empty(); now_ms += 10) {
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

  EXPECT_TRUE(reached_the_heatpump(SETTINGS_GET_REQUEST));
  ASSERT_FALSE(thermostat_uart.written.empty()) << "nothing was sent back to the thermostat";
  EXPECT_EQ(thermostat_uart.written.front(), bytes_of(SETTINGS_RESPONSE));
}

TEST_F(ThermostatToHeatpump, SetRequestReachesTheHeatpumpAndItsResponseComesBack) {
  thermostat_uart.push(frame(SETTINGS_SET_REQUEST));
  run_until_the_thermostat_is_answered();

  EXPECT_TRUE(reached_the_heatpump(SETTINGS_SET_REQUEST));
  ASSERT_FALSE(thermostat_uart.written.empty()) << "nothing was sent back to the thermostat";
  EXPECT_EQ(thermostat_uart.written.front(), bytes_of(SET_RESPONSE));
}
