// Host tests for values the library can't assume are well-formed: bytes off the wire that index name tables,
// NaN temperatures, and a thermostat request relayed to the heat pump. Build and run with test/run.sh.
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "host.h"
#include "itp_shim.h"
#include "itp_packets.h"
#include "itp_heatpump.h"
#include "itp_thermostat.h"

using namespace itp_packet;
using itp_test::now_ms;

namespace {

// Payload bytes (see packets/get.h and packets/thermostat.h)
const uint8_t PL_RUN_STATE_ACTUAL_FAN = 4;
const uint8_t PL_SENSOR_STATUS_BATTERY = 6;
const uint8_t PL_STATE_UPLOAD_TIMESTAMP = 2;

// A full-size get response for the given command, as the heat pump would send it. (A packet built with no
// arguments has no length, so comparing two of them would compare nothing.)
RawPacket get_response(GetCommand command) {
  RawPacket pkt(PacketType::GET_RESPONSE, 16);
  pkt.set_payload_byte(0, static_cast<uint8_t>(command));
  return pkt;
}

TEST(NameLookups, KnownAndUnknownValues) {
  EXPECT_EQ(actual_fan_speed_name(2), "Low");
  EXPECT_EQ(actual_fan_speed_name(9), "Unknown");
  EXPECT_EQ(thermostat_battery_state_name(1), "Low");
  EXPECT_EQ(thermostat_battery_state_name(7), "Unknown");
}

TEST(NameLookups, PacketsWithUnknownValuesPrint) {
  RawPacket run_state(PacketType::GET_RESPONSE, 16);
  run_state.set_payload_byte(0, static_cast<uint8_t>(GetCommand::RUN_STATE));
  run_state.set_payload_byte(PL_RUN_STATE_ACTUAL_FAN, 0x09);
  EXPECT_NE(RunStateGetResponsePacket(std::move(run_state)).to_string().find("ActualFan:Unknown (9)"),
            std::string::npos);

  RawPacket sensor_status(PacketType::SET_REQUEST, 16);
  sensor_status.set_payload_byte(0, static_cast<uint8_t>(SetCommand::THERMOSTAT_SENSOR_STATUS));
  sensor_status.set_payload_byte(PL_SENSOR_STATUS_BATTERY, 0x07);
  EXPECT_NE(ThermostatSensorStatusPacket(std::move(sensor_status)).to_string().find("MHK Battery: Unknown(7)"),
            std::string::npos);
}

TEST(NanTemperatures, ScaleAEncoder) {
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(NAN), 0x00);
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(21.0f), 0xAA);
}

// Below 0 °C the encoder used to convert a negative float to an unsigned byte, which is undefined: built for ARM64,
// every such temperature was encoded as 0x80 (0 °C)
TEST(TempScaleA, EncodesTemperaturesBelowZero) {
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(-0.5f), 0x7F);
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(-10.0f), 0x6C);
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(-63.5f), 0x01);
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(-64.0f), 0x00);
  for (int byte = 0x01; byte <= 0xFF; byte++) {
    const float deg_c = ITPUtils::temp_scale_a_to_deg_c(byte);
    EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(deg_c), byte) << deg_c << " °C";
  }
}

TEST(NanTemperatures, SettingsResponseKeepsItsTarget) {
  SettingsGetResponsePacket settings(get_response(GetCommand::SETTINGS));
  settings.set_target_temperature(21.0f);
  SettingsGetResponsePacket settings_before = settings;
  settings.set_target_temperature(NAN);
  EXPECT_TRUE(settings == settings_before) << "a NaN target changed the packet";
  EXPECT_FLOAT_EQ(settings.get_target_temp(), 21.0f);
}

TEST(NanTemperatures, CurrentTempResponseKeepsItsTemperature) {
  CurrentTempGetResponsePacket current(get_response(GetCommand::CURRENT_TEMP));
  current.set_current_temperature(19.5f);
  CurrentTempGetResponsePacket current_before = current;
  current.set_current_temperature(NAN);
  EXPECT_TRUE(current == current_before) << "a NaN temperature changed the packet";
  EXPECT_FLOAT_EQ(current.get_current_temp(), 19.5f);
}

TEST(StateUpload, DecodesTheThermostatTimestamp) {
  // 2026-12-09 08:29:39, packed the way the thermostat sends it (big-endian)
  const uint32_t encoded = ((126u - 117u) << 26) | (12u << 22) | (9u << 17) | (8u << 12) | (29u << 6) | 39u;
  RawPacket upload(PacketType::SET_REQUEST, 16);
  upload.set_payload_byte(0, static_cast<uint8_t>(SetCommand::THERMOSTAT_STATE_UPLOAD));
  for (uint8_t i = 0; i < 4; i++) {
    upload.set_payload_byte(PL_STATE_UPLOAD_TIMESTAMP + i, (encoded >> (24 - 8 * i)) & 0xFF);
  }
  struct tm ts = ThermostatStateUploadPacket(std::move(upload)).get_thermostat_timestamp();
  EXPECT_EQ(ts.tm_year, 126);
  EXPECT_EQ(ts.tm_mon, 11);
  EXPECT_EQ(ts.tm_mday, 9);
  EXPECT_EQ(ts.tm_hour, 8);
  EXPECT_EQ(ts.tm_min, 29);
  EXPECT_EQ(ts.tm_sec, 39);
  // The fields the packet doesn't carry must be zeroed, not left uninitialised
  EXPECT_EQ(ts.tm_wday, 0);
  EXPECT_EQ(ts.tm_yday, 0);
  EXPECT_EQ(ts.tm_isdst, 0);
}

// A UART stand-in: bytes pushed to rx are what the library reads; everything it writes is kept in written.
struct FakeUart : ITPByteProvider {
  std::deque<uint8_t> rx;
  std::vector<std::vector<uint8_t>> written;
  bool echo_as_response = false;  // Act as a unit that answers every request with a response of the same command

  size_t available() override { return rx.size(); }
  bool read_byte(uint8_t *data) override { return read_array(data, 1); }
  bool read_array(uint8_t *data, size_t len) override {
    if (rx.size() < len)
      return false;
    for (size_t i = 0; i < len; i++) {
      data[i] = rx.front();
      rx.pop_front();
    }
    return true;
  }
  void write_array(const uint8_t *data, size_t len) override {
    written.emplace_back(data, data + len);
    if (echo_as_response) {
      RawPacket response(static_cast<PacketType>(data[PACKET_HEADER_INDEX_PACKET_TYPE] + 0x20), 16);
      response.set_payload_byte(0, data[PACKET_HEADER_SIZE]);
      push(response);
    }
  }
  void push(const RawPacket &packet) {
    rx.insert(rx.end(), packet.get_bytes(), packet.get_bytes() + packet.get_length());
  }
};

using ThermostatRelay = itp_test::ClockTest;

// Without enhanced_mhk, a thermostat's 0xAB request goes to the heat pump and the 0xAB response must come back.
TEST_F(ThermostatRelay, AbRequestGetsItsResponseBack) {
  FakeUart heatpump_uart, thermostat_uart;
  heatpump_uart.echo_as_response = true;
  ITPSystemState state;
  Heatpump heatpump(&heatpump_uart, &state);
  Thermostat thermostat(&thermostat_uart, &heatpump, &state);

  RawPacket request(PacketType::GET_REQUEST, 16);
  request.set_payload_byte(0, static_cast<uint8_t>(GetCommand::THERMOSTAT_GET_AB));
  thermostat_uart.push(request);

  for (now_ms = 0; now_ms < 5000 && thermostat_uart.written.empty(); now_ms += 10) {
    thermostat.loop();
    heatpump.loop();
  }

  ASSERT_FALSE(thermostat_uart.written.empty()) << "nothing was sent back to the thermostat";
  const std::vector<uint8_t> &response = thermostat_uart.written.front();
  EXPECT_EQ(response[PACKET_HEADER_INDEX_PACKET_TYPE], static_cast<uint8_t>(PacketType::GET_RESPONSE));
  EXPECT_EQ(response[PACKET_HEADER_SIZE], static_cast<uint8_t>(GetCommand::THERMOSTAT_GET_AB));
}

}  // namespace
