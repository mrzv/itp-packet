// Host tests for the packets an MHK2 exchanges with a Kumo-style adapter (enhanced MHK mode), read from and compared
// with recorded frames. Build and run with test/run.sh.
//
// "Captured" frames are from an MHK2 (firmware 01.01.01) on an MSZ-FS indoor unit. "Docs" frames are sample packets
// from the protocol documentation (muart-group.github.io, developer/it-protocol).
#include <cstdint>
#include <ctime>
#include <vector>

#include <gtest/gtest.h>

#include "captures.h"
#include "itp_packets.h"

using namespace itp_packet;
using itp_test::frame;
using itp_test::payload_of;
using itp_test::read_as;

namespace {

// Captured, except that the nine bytes of the serial number were replaced with those of a made-up one.
const char *const HELLO = "[FC.41.01.30.10]A7.34.82.F2.C3.0C.14.15.35.30.C3.0C.31.01.01.01 CF";

// Captured: 41 % humidity, good batteries, no other sensors.
const char *const SENSOR_STATUS = "[FC.41.01.30.10]A6.1C.00.00.00.29.00.01.00.00.00.00.00.00.00.00 92";
// Docs: "with IAS connected" (an indoor air sensor).
const char *const SENSOR_STATUS_WITH_INDOOR_SENSOR =
    "[FC.41.01.30.10]A6.1C.00.00.00.28.00.05.00.00.00.00.00.00.00.00 8F";

// Captured. Logged by the adapter at 15:11:30 on 2026-12-08.
const char *const UPLOAD_CLOCK = "[FC.41.01.30.10]A8.01.27.10.F2.DD.00.00.00.00.00.00.00.00.00.00 CF";
// Captured after the MHK2's batteries had been out: it has no time yet.
const char *const UPLOAD_CLOCK_NOT_SET = "[FC.41.01.30.10]A8.01.00.00.00.00.00.00.00.00.00.00.00.00.00.00 D5";
// Captured: heat to 18.5 °C, cool to 24 °C.
const char *const UPLOAD_SETPOINTS = "[FC.41.01.30.10]A8.18.00.00.00.00.00.00.A5.B0.00.00.00.00.00.00 69";
// Captured after choosing Auto at the MHK2.
const char *const UPLOAD_AUTO_MODE = "[FC.41.01.30.10]A8.04.00.00.00.00.00.01.00.00.00.00.00.00.00.00 D1";
// Captured.
const char *const UPLOAD_NOTHING = "[FC.41.01.30.10]A8.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00 D6";

// Captured: two of this library's answers to the MHK2's state download request. The MHK2 took its clock and its
// setpoints from frames like these.
const char *const DOWNLOAD_HEAT = "[FC.62.01.30.10]A9.27.14.AB.D9.00.00.A2.B0.00.07.00.00.00.00.00 9C";
const char *const DOWNLOAD_AUTO = "[FC.62.01.30.10]A9.27.10.F6.71.00.01.A3.AD.00.07.00.00.00.00.00 BE";

struct tm time_of(int year, int month, int day, int hour, int minute, int second) {
  struct tm t{};
  t.tm_year = year - 1900;
  t.tm_mon = month - 1;
  t.tm_mday = day;
  t.tm_hour = hour;
  t.tm_min = minute;
  t.tm_sec = second;
  return t;
}

}  // namespace

TEST(ThermostatHello, ReadsModelSerialAndVersion) {
  const auto hello = read_as<ThermostatHelloPacket>(HELLO);
  EXPECT_EQ(hello.get_thermostat_model(), "MHK2");
  EXPECT_EQ(hello.get_thermostat_serial(), "000TEST00001");
  EXPECT_EQ(hello.get_thermostat_version_string(), "01.01.01");
}

TEST(ThermostatSensorStatus, ReadsHumidityBatteryAndSensors) {
  const auto status = read_as<ThermostatSensorStatusPacket>(SENSOR_STATUS);
  EXPECT_EQ(status.get_indoor_humidity_percent(), 41);
  EXPECT_EQ(status.get_thermostat_battery_state(), ThermostatSensorStatusPacket::THERMOSTAT_BATTERY_OK);
  EXPECT_EQ(status.get_sensor_flags(), 0x01);

  const auto with_sensor = read_as<ThermostatSensorStatusPacket>(SENSOR_STATUS_WITH_INDOOR_SENSOR);
  EXPECT_EQ(with_sensor.get_indoor_humidity_percent(), 40);
  EXPECT_EQ(with_sensor.get_sensor_flags(), 0x05);
}

TEST(ThermostatStateUpload, ReadsTheClock) {
  const auto upload = read_as<ThermostatStateUploadPacket>(UPLOAD_CLOCK);
  EXPECT_TRUE(upload.reports_clock());
  EXPECT_FALSE(upload.reports_unset_clock());

  const struct tm clock = upload.get_thermostat_timestamp();
  EXPECT_EQ(clock.tm_year + 1900, 2026);
  EXPECT_EQ(clock.tm_mon + 1, 12);
  EXPECT_EQ(clock.tm_mday, 8);
  EXPECT_EQ(clock.tm_hour, 15);
  EXPECT_EQ(clock.tm_min, 11);
  EXPECT_EQ(clock.tm_sec, 29);
}

TEST(ThermostatStateUpload, TellsAClockThatIsNotSetFromNoClockAtAll) {
  const auto not_set = read_as<ThermostatStateUploadPacket>(UPLOAD_CLOCK_NOT_SET);
  EXPECT_TRUE(not_set.reports_clock());
  EXPECT_TRUE(not_set.reports_unset_clock());

  const auto nothing = read_as<ThermostatStateUploadPacket>(UPLOAD_NOTHING);
  EXPECT_FALSE(nothing.reports_clock());
  EXPECT_FALSE(nothing.reports_unset_clock());

  const auto setpoints = read_as<ThermostatStateUploadPacket>(UPLOAD_SETPOINTS);
  EXPECT_FALSE(setpoints.reports_clock());
  EXPECT_FALSE(setpoints.reports_unset_clock());
}

TEST(ThermostatStateUpload, ReadsSetpointsAndAutoMode) {
  const auto setpoints = read_as<ThermostatStateUploadPacket>(UPLOAD_SETPOINTS);
  EXPECT_EQ(setpoints.get_flags(), 0x18);
  EXPECT_FLOAT_EQ(setpoints.get_heat_setpoint(), 18.5f);
  EXPECT_FLOAT_EQ(setpoints.get_cool_setpoint(), 24.0f);

  const auto auto_mode = read_as<ThermostatStateUploadPacket>(UPLOAD_AUTO_MODE);
  EXPECT_EQ(auto_mode.get_flags(), 0x04);
  EXPECT_EQ(auto_mode.get_auto_mode(), 1);
}

TEST(ThermostatStateDownload, BuildsTheFramesTheMhkAccepted) {
  ThermostatStateDownloadResponsePacket heat;
  heat.set_timestamp(time_of(2026, 12, 10, 10, 47, 25)).set_heat_setpoint(17.0f).set_cool_setpoint(24.0f);
  EXPECT_EQ(heat.raw_packet(), frame(DOWNLOAD_HEAT));

  ThermostatStateDownloadResponsePacket in_auto;
  in_auto.set_timestamp(time_of(2026, 12, 8, 15, 25, 49))
      .set_auto_mode(1)
      .set_heat_setpoint(17.5f)
      .set_cool_setpoint(22.5f);
  EXPECT_EQ(in_auto.raw_packet(), frame(DOWNLOAD_AUTO));
}

// The four bytes of a time mean the same in both directions
TEST(ThermostatStateDownload, ClockBytesAreTheOnesAnUploadCarries) {
  ThermostatStateDownloadResponsePacket download;
  download.set_timestamp(time_of(2026, 12, 8, 15, 11, 29));

  const std::vector<uint8_t> sent = payload_of(download.raw_packet());
  const std::vector<uint8_t> received = payload_of(frame(UPLOAD_CLOCK));
  EXPECT_EQ(std::vector<uint8_t>(sent.begin() + 1, sent.begin() + 5),
            std::vector<uint8_t>(received.begin() + 2, received.begin() + 6));
}

TEST(ThermostatPacketTypes, EachFrameIsReadAsItsOwnTypeOnly) {
  EXPECT_TRUE(ThermostatHelloPacket::validate_type(frame(HELLO)));
  EXPECT_FALSE(ThermostatHelloPacket::validate_type(frame(SENSOR_STATUS)));
  EXPECT_FALSE(ThermostatHelloPacket::validate_type(frame(UPLOAD_CLOCK)));

  EXPECT_TRUE(ThermostatSensorStatusPacket::validate_type(frame(SENSOR_STATUS)));
  EXPECT_FALSE(ThermostatSensorStatusPacket::validate_type(frame(HELLO)));
  EXPECT_FALSE(ThermostatSensorStatusPacket::validate_type(frame(UPLOAD_CLOCK)));

  EXPECT_TRUE(ThermostatStateUploadPacket::validate_type(frame(UPLOAD_CLOCK)));
  EXPECT_FALSE(ThermostatStateUploadPacket::validate_type(frame(HELLO)));
  EXPECT_FALSE(ThermostatStateUploadPacket::validate_type(frame(SENSOR_STATUS)));

  EXPECT_TRUE(ThermostatStateDownloadResponsePacket::validate_type(frame(DOWNLOAD_HEAT)));
  EXPECT_FALSE(ThermostatStateDownloadResponsePacket::validate_type(frame(UPLOAD_CLOCK)));

  // Captured: the MHK2's remote temperature and settings requests are set requests too
  const char *const remote_temperature = "[FC.41.01.30.10]07.01.14.A4.00.00.00.00.00.00.00.00.00.00.00.00 BE";
  EXPECT_FALSE(ThermostatHelloPacket::validate_type(frame(remote_temperature)));
  EXPECT_FALSE(ThermostatSensorStatusPacket::validate_type(frame(remote_temperature)));
  EXPECT_FALSE(ThermostatStateUploadPacket::validate_type(frame(remote_temperature)));
  EXPECT_TRUE(RemoteTemperatureSetRequestPacket::validate_type(frame(remote_temperature)));
}
