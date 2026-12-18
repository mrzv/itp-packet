// Host tests for what the Fahrenheit correction does to a thermostat's requests on their way to the heat pump.
// Build and run with test/run.sh.
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "host.h"
#include "itp_heatpump.h"
#include "itp_packets.h"
#include "itp_thermostat.h"

using namespace itp_packet;
using itp_test::FakeUart;
using itp_test::now_ms;

namespace {

class ThermostatFahrenheit : public itp_test::ClockTest {
 protected:
  FakeUart heatpump_uart;
  FakeUart thermostat_uart;
  ITPSystemState state;
  Heatpump heatpump{&heatpump_uart, &state};
  Thermostat thermostat{&thermostat_uart, &heatpump, &state};

  void SetUp() override {
    ClockTest::SetUp();
    thermostat.mhk_fahrenheit_correction(true);
  }

  // The thermostat sends this request. Returns the set request the heat pump is sent.
  std::vector<uint8_t> relay(const RawPacket &request) {
    thermostat_uart.push(request);
    for (const uint32_t end = now_ms + 500; now_ms < end; now_ms += 10) {
      thermostat.loop();
      heatpump.loop();
    }
    for (const auto &frame : heatpump_uart.written) {
      if (frame[PACKET_HEADER_INDEX_PACKET_TYPE] == static_cast<uint8_t>(PacketType::SET_REQUEST))
        return frame;
    }
    return {};
  }
};

std::vector<uint8_t> bytes_of(const RawPacket &packet) {
  return {packet.get_bytes(), packet.get_bytes() + packet.get_length()};
}

}  // namespace

TEST_F(ThermostatFahrenheit, ATargetTemperatureIsCorrected) {
  SettingsSetRequestPacket request;
  request.set_target_temperature(17.5f);
  SettingsSetRequestPacket expected;
  expected.set_target_temperature(18.0f);

  EXPECT_EQ(relay(request.raw_packet()), bytes_of(expected.raw_packet()));
}

TEST_F(ThermostatFahrenheit, ARequestWithNoTargetTemperatureIsNotGivenOne) {
  SettingsSetRequestPacket request;
  request.set_fan(SettingsSetRequestPacket::FAN_2);

  EXPECT_EQ(relay(request.raw_packet()), bytes_of(request.raw_packet()));
}

TEST_F(ThermostatFahrenheit, ARoomTemperatureIsCorrected) {
  RemoteTemperatureSetRequestPacket request;
  request.set_remote_temperature(17.5f);
  RemoteTemperatureSetRequestPacket expected;
  expected.set_remote_temperature(18.0f);

  EXPECT_EQ(relay(request.raw_packet()), bytes_of(expected.raw_packet()));
}

TEST_F(ThermostatFahrenheit, ARequestToUseTheInternalSensorIsNotGivenARoomTemperature) {
  RemoteTemperatureSetRequestPacket request;
  request.set_use_internal_temperature(true);

  EXPECT_EQ(relay(request.raw_packet()), bytes_of(request.raw_packet()));
}
