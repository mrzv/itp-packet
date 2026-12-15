// Host tests for reading the heat pump's responses: each packet class is given a recorded frame and asked for the
// values that frame is known to carry. Build and run with test/run.sh.
//
// "Captured" frames are from an MSZ-FS indoor unit with an MHK2 thermostat. "Docs" frames are sample packets from the
// protocol documentation (muart-group.github.io, developer/it-protocol), with the model they are listed under.
#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "captures.h"
#include "itp_packets.h"

using namespace itp_packet;
using itp_test::frame;
using itp_test::payload_of;
using itp_test::read_as;

namespace {

// Captured. Heating to 18 °C, fan on auto.
const char *const SETTINGS_HEAT_18 = "[FC.62.01.30.10]02.00.00.01.01.0D.00.00.00.00.00.A4.00.00.00.00 A8";
const char *const SETTINGS_HEAT_17 = "[FC.62.01.30.10]02.00.00.01.01.0E.00.00.00.00.00.A2.00.00.00.00 A9";
const char *const SETTINGS_AUTO_17 = "[FC.62.01.30.10]02.00.00.01.08.0E.00.00.00.00.00.A2.00.00.00.00 A2";
const char *const SETTINGS_COOL_24 = "[FC.62.01.30.10]02.00.00.01.03.07.00.00.00.00.00.B0.00.00.00.00 A0";
const char *const SETTINGS_OFF = "[FC.62.01.30.10]02.00.00.00.01.1C.00.00.00.00.00.A7.00.00.00.00 97";
// Captured. The unit set below what the legacy byte can express: 10 °C.
const char *const SETTINGS_HEAT_10 = "[FC.62.01.30.10]02.00.00.01.01.0F.00.00.00.00.00.94.00.00.00.00 B6";

// Captured. 18 °C in the room; this unit reports no outdoor temperature and no runtime.
const char *const CURRENT_TEMP_18 = "[FC.62.01.30.10]03.00.00.08.00.01.A4.A4.FE.00.00.00.00.00.00.00 0B";
// Docs.
const char *const CURRENT_TEMP_MSZ_GS12NA = "[FC.62.01.30.10]03.00.00.0F.00.92.B2.B6.FE.42.00.01.59.7A.00.00 3D";
const char *const CURRENT_TEMP_SVZ_KP30NA = "[FC.62.01.30.10]03.00.00.0C.00.92.AC.00.00.00.00.00.00.00.00.00 10";

// Captured.
const char *const STATUS_RUNNING = "[FC.62.01.30.10]06.00.00.10.01.00.00.00.00.00.00.00.00.00.00.00 46";
const char *const STATUS_STOPPED = "[FC.62.01.30.10]06.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00 57";

// Captured.
const char *const RUN_STATE_FAN_2 = "[FC.62.01.30.10]09.00.00.00.02.00.00.00.00.00.00.00.00.00.00.00 52";
const char *const RUN_STATE_DEFROST = "[FC.62.01.30.10]09.00.00.02.00.00.00.00.00.00.00.00.00.00.00.00 52";
const char *const RUN_STATE_PREHEAT = "[FC.62.01.30.10]09.00.00.04.01.00.00.00.00.00.00.00.00.00.00.00 4F";
// Docs: "wall unit in auto, idling".
const char *const RUN_STATE_AUTO_IDLE = "[FC.62.01.30.10]09.00.00.00.01.41.00.00.00.00.00.00.00.00.00.00 12";

// Captured. No error.
const char *const ERROR_STATE_CLEAR = "[FC.62.01.30.10]04.00.00.00.80.00.00.00.00.00.00.00.00.00.00.00 D9";

// Captured, and the docs list the same frame for the MSZ-FS06NA and the MSZ-GS12NA.
const char *const CAPABILITIES_MSZ_FS = "[FC.7B.01.30.10]C9.03.00.20.00.14.07.75.8C.25.A0.BE.94.BE.A0.BE 09";
// Docs.
const char *const CAPABILITIES_SVZ_KP30NA = "[FC.7B.01.30.10]C9.03.00.20.00.0A.07.05.E4.25.A6.BC.94.B8.A6.B8 2D";
const char *const CAPABILITIES_MSZ_GE35VA = "[FC.7B.01.30.10]C9.03.00.09.04.14.07.75.00.00.00.00.00.00.00.00 DB";

// A captured frame with one payload byte changed, for a value the captures don't have
RawPacket changed(const char *text, uint8_t payload_index, uint8_t value) {
  RawPacket packet = frame(text);
  packet.set_payload_byte(payload_index, value);
  return packet;
}

// PType must accept a get response with its own command and no other
template<class PType> void expect_reads_only(GetCommand own) {
  const GetCommand commands[] = {
      GetCommand::SETTINGS,    GetCommand::CURRENT_TEMP, GetCommand::ERROR_INFO,
      GetCommand::STATUS,      GetCommand::RUN_STATE,    GetCommand::ZONE_STATE,
      GetCommand::FUNCTIONS_1, GetCommand::FUNCTIONS_2,  GetCommand::THERMOSTAT_STATE_DOWNLOAD,
  };
  for (const GetCommand command : commands) {
    RawPacket response(PacketType::GET_RESPONSE, 16);
    response.set_payload_byte(0, static_cast<uint8_t>(command));
    EXPECT_EQ(PType::validate_type(response), command == own) << "command " << +static_cast<uint8_t>(command);
  }

  // The same command byte in a packet that is not a get response
  RawPacket request(PacketType::SET_REQUEST, 16);
  request.set_payload_byte(0, static_cast<uint8_t>(own));
  EXPECT_FALSE(PType::validate_type(request));
}

}  // namespace

TEST(SettingsResponse, ReadsACapturedFrame) {
  const auto settings = read_as<SettingsGetResponsePacket>(SETTINGS_HEAT_18);
  EXPECT_EQ(settings.get_power(), 1);
  EXPECT_EQ(settings.get_mode(), SettingsSetRequestPacket::MODE_BYTE_HEAT);
  EXPECT_FLOAT_EQ(settings.get_target_temp(), 18.0f);
  EXPECT_EQ(settings.get_fan(), SettingsSetRequestPacket::FAN_AUTO);
  EXPECT_EQ(settings.get_vane(), SettingsSetRequestPacket::VANE_AUTO);
  EXPECT_EQ(settings.get_horizontal_vane(), SettingsSetRequestPacket::HV_AUTO);
  EXPECT_FALSE(settings.locked_power());
  EXPECT_FALSE(settings.locked_mode());
  EXPECT_FALSE(settings.locked_temp());
  EXPECT_FALSE(settings.is_i_see_enabled());
}

TEST(SettingsResponse, ReadsPowerModeAndTarget) {
  const auto cooling = read_as<SettingsGetResponsePacket>(SETTINGS_COOL_24);
  EXPECT_EQ(cooling.get_power(), 1);
  EXPECT_EQ(cooling.get_mode(), SettingsSetRequestPacket::MODE_BYTE_COOL);
  EXPECT_FLOAT_EQ(cooling.get_target_temp(), 24.0f);

  const auto in_auto = read_as<SettingsGetResponsePacket>(SETTINGS_AUTO_17);
  EXPECT_EQ(in_auto.get_mode(), SettingsSetRequestPacket::MODE_BYTE_AUTO);
  EXPECT_FLOAT_EQ(in_auto.get_target_temp(), 17.0f);

  const auto off = read_as<SettingsGetResponsePacket>(SETTINGS_OFF);
  EXPECT_EQ(off.get_power(), 0);
  EXPECT_FLOAT_EQ(off.get_target_temp(), 19.5f);
}

// Captured after choosing each speed at the MHK2: quiet, low, medium, high and very high
TEST(SettingsResponse, ReadsEachFanSpeed) {
  const auto fan = [](const char *text) { return read_as<SettingsGetResponsePacket>(text).get_fan(); };
  EXPECT_EQ(fan("[FC.62.01.30.10]02.00.00.01.01.0D.01.00.00.00.00.A4.00.00.00.00 A7"),
            SettingsSetRequestPacket::FAN_QUIET);
  EXPECT_EQ(fan("[FC.62.01.30.10]02.00.00.01.01.0D.02.00.00.00.00.A4.00.00.00.00 A6"), SettingsSetRequestPacket::FAN_1);
  EXPECT_EQ(fan("[FC.62.01.30.10]02.00.00.01.01.0C.03.00.00.00.00.A6.00.00.00.00 A4"), SettingsSetRequestPacket::FAN_2);
  EXPECT_EQ(fan("[FC.62.01.30.10]02.00.00.01.01.0D.05.00.00.00.00.A4.00.00.00.00 A3"), SettingsSetRequestPacket::FAN_3);
  EXPECT_EQ(fan("[FC.62.01.30.10]02.00.00.01.01.0D.06.00.00.00.00.A4.00.00.00.00 A2"), SettingsSetRequestPacket::FAN_4);
}

// The target is read from the enhanced byte when there is one: here the legacy byte can only say 16 °C
TEST(SettingsResponse, EnhancedTargetWinsOverTheLegacyByte) {
  EXPECT_FLOAT_EQ(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT_10).get_target_temp(), 10.0f);
}

// Not captured: a unit that leaves the enhanced byte at zero (the docs' capabilities samples for the MSZ-GE35VA and
// MSZ-FD25VA have no extended temperature range)
TEST(SettingsResponse, FallsBackToTheLegacyTarget) {
  const SettingsGetResponsePacket legacy_only(changed(SETTINGS_HEAT_18, 11, 0x00));
  EXPECT_FLOAT_EQ(legacy_only.get_target_temp(), 18.0f);
}

// Not captured: the prohibit flags as the docs list them (0x01 power, 0x02 mode, 0x04 temperature)
TEST(SettingsResponse, ReadsEachLock) {
  const SettingsGetResponsePacket power(changed(SETTINGS_HEAT_18, 8, 0x01));
  EXPECT_TRUE(power.locked_power());
  EXPECT_FALSE(power.locked_mode());
  EXPECT_FALSE(power.locked_temp());

  const SettingsGetResponsePacket mode(changed(SETTINGS_HEAT_18, 8, 0x02));
  EXPECT_FALSE(mode.locked_power());
  EXPECT_TRUE(mode.locked_mode());
  EXPECT_FALSE(mode.locked_temp());

  const SettingsGetResponsePacket temp(changed(SETTINGS_HEAT_18, 8, 0x04));
  EXPECT_FALSE(temp.locked_power());
  EXPECT_FALSE(temp.locked_mode());
  EXPECT_TRUE(temp.locked_temp());
}

// Not captured: the i-see modes the docs list (9 heat, 10 dry, 11 cool)
TEST(SettingsResponse, RecognisesTheISeeModes) {
  for (const uint8_t mode : {0x09, 0x0A, 0x0B})
    EXPECT_TRUE(SettingsGetResponsePacket(changed(SETTINGS_HEAT_18, 4, mode)).is_i_see_enabled()) << +mode;
  EXPECT_FALSE(read_as<SettingsGetResponsePacket>(SETTINGS_COOL_24).is_i_see_enabled());
  EXPECT_FALSE(read_as<SettingsGetResponsePacket>(SETTINGS_AUTO_17).is_i_see_enabled());
}

// Rewriting a response on its way to a thermostat: the result is the frame the unit itself sends for that state
TEST(SettingsResponse, RewrittenTargetAndModeMatchTheUnitsOwnFrames) {
  auto settings = read_as<SettingsGetResponsePacket>(SETTINGS_HEAT_18);

  settings.set_target_temperature(17.0f);
  EXPECT_EQ(settings.raw_packet(), frame(SETTINGS_HEAT_17));

  settings.set_mode(SettingsSetRequestPacket::MODE_BYTE_AUTO);
  EXPECT_EQ(settings.raw_packet(), frame(SETTINGS_AUTO_17));
}

TEST(CurrentTempResponse, ReadsACapturedFrame) {
  const auto temps = read_as<CurrentTempGetResponsePacket>(CURRENT_TEMP_18);
  EXPECT_FLOAT_EQ(temps.get_current_temp(), 18.0f);
  EXPECT_TRUE(std::isnan(temps.get_outdoor_temp()));  // 0x01: no reading
  EXPECT_EQ(temps.get_runtime_minutes(), 0u);
}

TEST(CurrentTempResponse, ReadsOutdoorTemperatureAndRuntime) {
  const auto wall_unit = read_as<CurrentTempGetResponsePacket>(CURRENT_TEMP_MSZ_GS12NA);
  EXPECT_FLOAT_EQ(wall_unit.get_current_temp(), 25.0f);
  EXPECT_FLOAT_EQ(wall_unit.get_outdoor_temp(), 9.0f);
  EXPECT_EQ(wall_unit.get_runtime_minutes(), 0x01597Au);

  const auto air_handler = read_as<CurrentTempGetResponsePacket>(CURRENT_TEMP_SVZ_KP30NA);
  EXPECT_FLOAT_EQ(air_handler.get_current_temp(), 22.0f);
  EXPECT_FLOAT_EQ(air_handler.get_outdoor_temp(), 9.0f);
  EXPECT_EQ(air_handler.get_runtime_minutes(), 0u);
}

// Not captured: per the docs, an outdoor byte of 0x00 means the unit doesn't report one
TEST(CurrentTempResponse, OutdoorTemperatureIsNanWhenUnsupported) {
  const CurrentTempGetResponsePacket unsupported(changed(CURRENT_TEMP_MSZ_GS12NA, 5, 0x00));
  EXPECT_TRUE(std::isnan(unsupported.get_outdoor_temp()));
}

// Not captured: a unit that leaves the enhanced byte at zero
TEST(CurrentTempResponse, FallsBackToTheLegacyRoomTemperature) {
  const CurrentTempGetResponsePacket legacy_only(changed(CURRENT_TEMP_18, 6, 0x00));
  EXPECT_FLOAT_EQ(legacy_only.get_current_temp(), 18.0f);
}

TEST(CurrentTempResponse, RewrittenTemperatureFillsBothBytesAndNothingElse) {
  auto temps = read_as<CurrentTempGetResponsePacket>(CURRENT_TEMP_18);
  temps.set_current_temperature(20.5f);

  std::vector<uint8_t> expected = payload_of(frame(CURRENT_TEMP_18));
  expected[3] = 0x0A;  // The pair the unit sends for 20.5 °C
  expected[6] = 0xA9;
  EXPECT_EQ(payload_of(temps.raw_packet()), expected);
  EXPECT_TRUE(temps.is_checksum_valid());
  EXPECT_FLOAT_EQ(temps.get_current_temp(), 20.5f);
}

TEST(StatusResponse, ReadsCapturedFrames) {
  const auto running = read_as<StatusGetResponsePacket>(STATUS_RUNNING);
  EXPECT_EQ(running.get_compressor_frequency(), 16);
  EXPECT_TRUE(running.get_operating());
  EXPECT_EQ(running.get_input_watts(), 0);  // This unit reports neither
  EXPECT_FLOAT_EQ(running.get_lifetime_kwh(), 0.0f);

  const auto stopped = read_as<StatusGetResponsePacket>(STATUS_STOPPED);
  EXPECT_EQ(stopped.get_compressor_frequency(), 0);
  EXPECT_FALSE(stopped.get_operating());
}

TEST(RunStateResponse, ReadsCapturedFrames) {
  const auto running = read_as<RunStateGetResponsePacket>(RUN_STATE_FAN_2);
  EXPECT_EQ(running.get_actual_fan_speed(), 2);
  EXPECT_EQ(running.get_auto_mode(), 0);
  EXPECT_FALSE(running.service_filter());
  EXPECT_FALSE(running.in_defrost());
  EXPECT_FALSE(running.in_preheat());
  EXPECT_FALSE(running.in_standby());

  const auto defrost = read_as<RunStateGetResponsePacket>(RUN_STATE_DEFROST);
  EXPECT_TRUE(defrost.in_defrost());
  EXPECT_FALSE(defrost.in_preheat());
  EXPECT_EQ(defrost.get_actual_fan_speed(), 0);

  const auto preheat = read_as<RunStateGetResponsePacket>(RUN_STATE_PREHEAT);
  EXPECT_TRUE(preheat.in_preheat());
  EXPECT_FALSE(preheat.in_defrost());
  EXPECT_EQ(preheat.get_actual_fan_speed(), 1);
}

TEST(RunStateResponse, ReadsTheAutoModeByte) {
  const auto idle = read_as<RunStateGetResponsePacket>(RUN_STATE_AUTO_IDLE);
  EXPECT_EQ(idle.get_auto_mode(), 0x41);
  EXPECT_EQ(idle.get_actual_fan_speed(), 1);
}

// Not captured: the other two status flags as the docs list them (0x01 filter, 0x08 standby)
TEST(RunStateResponse, ReadsTheFilterAndStandbyFlags) {
  const RunStateGetResponsePacket filter(changed(RUN_STATE_FAN_2, 3, 0x01));
  EXPECT_TRUE(filter.service_filter());
  EXPECT_FALSE(filter.in_defrost());
  EXPECT_FALSE(filter.in_preheat());
  EXPECT_FALSE(filter.in_standby());

  const RunStateGetResponsePacket standby(changed(RUN_STATE_FAN_2, 3, 0x08));
  EXPECT_TRUE(standby.in_standby());
  EXPECT_FALSE(standby.service_filter());
  EXPECT_FALSE(standby.in_defrost());
  EXPECT_FALSE(standby.in_preheat());
}

TEST(ErrorStateResponse, ReadsTheAllClearFrame) {
  const auto clear = read_as<ErrorStateGetResponsePacket>(ERROR_STATE_CLEAR);
  EXPECT_EQ(clear.get_error_code(), 0x8000);
  EXPECT_EQ(clear.get_raw_short_code(), 0x00);
  EXPECT_EQ(clear.get_short_code(), "A0");
  EXPECT_FALSE(clear.error_present());
}

// Not captured. Which code means what is left alone: the docs call the conversion unvalidated.
TEST(ErrorStateResponse, AnythingButAllClearIsAnError) {
  EXPECT_TRUE(ErrorStateGetResponsePacket(changed(ERROR_STATE_CLEAR, 5, 0x01)).error_present());
  EXPECT_TRUE(ErrorStateGetResponsePacket(changed(ERROR_STATE_CLEAR, 6, 0x01)).error_present());
}

TEST(CapabilitiesResponse, ReadsTheCapturedWallUnit) {
  const auto unit = read_as<CapabilitiesResponsePacket>(CAPABILITIES_MSZ_FS);
  EXPECT_FALSE(unit.is_heat_disabled());
  EXPECT_TRUE(unit.supports_vane());
  EXPECT_TRUE(unit.supports_vane_swing());
  EXPECT_FALSE(unit.is_dry_disabled());
  EXPECT_FALSE(unit.is_fan_disabled());
  EXPECT_TRUE(unit.has_extended_temperature_range());
  EXPECT_FALSE(unit.auto_fan_speed_disabled());
  EXPECT_FALSE(unit.supports_installer_settings());
  EXPECT_FALSE(unit.supports_test_mode());
  EXPECT_TRUE(unit.supports_dry_temperature());
  EXPECT_TRUE(unit.has_status_display());
  EXPECT_EQ(unit.get_supported_fan_speeds(), 5);
  EXPECT_FLOAT_EQ(unit.get_min_cool_dry_setpoint(), 16.0f);
  EXPECT_FLOAT_EQ(unit.get_max_cool_dry_setpoint(), 31.0f);
  EXPECT_FLOAT_EQ(unit.get_min_heating_setpoint(), 10.0f);
  EXPECT_FLOAT_EQ(unit.get_max_heating_setpoint(), 31.0f);
  EXPECT_FLOAT_EQ(unit.get_min_auto_setpoint(), 16.0f);
  EXPECT_FLOAT_EQ(unit.get_max_auto_setpoint(), 31.0f);
}

// The docs list this model with three fan speeds
TEST(CapabilitiesResponse, ReadsTheDocsAirHandler) {
  const auto unit = read_as<CapabilitiesResponsePacket>(CAPABILITIES_SVZ_KP30NA);
  EXPECT_FALSE(unit.is_heat_disabled());
  EXPECT_FALSE(unit.supports_vane());
  EXPECT_FALSE(unit.supports_vane_swing());
  EXPECT_TRUE(unit.has_extended_temperature_range());
  EXPECT_TRUE(unit.supports_installer_settings());
  EXPECT_TRUE(unit.supports_test_mode());
  EXPECT_TRUE(unit.supports_dry_temperature());
  EXPECT_TRUE(unit.has_status_display());
  EXPECT_EQ(unit.get_supported_fan_speeds(), 3);
  EXPECT_FLOAT_EQ(unit.get_min_cool_dry_setpoint(), 19.0f);
  EXPECT_FLOAT_EQ(unit.get_max_cool_dry_setpoint(), 30.0f);
  EXPECT_FLOAT_EQ(unit.get_min_heating_setpoint(), 10.0f);
  EXPECT_FLOAT_EQ(unit.get_max_heating_setpoint(), 28.0f);
  EXPECT_FLOAT_EQ(unit.get_min_auto_setpoint(), 19.0f);
  EXPECT_FLOAT_EQ(unit.get_max_auto_setpoint(), 28.0f);
}

TEST(CapabilitiesResponse, ReadsAUnitWithoutTheExtendedRange) {
  const auto unit = read_as<CapabilitiesResponsePacket>(CAPABILITIES_MSZ_GE35VA);
  EXPECT_FALSE(unit.has_extended_temperature_range());
  EXPECT_TRUE(unit.supports_vane());
  EXPECT_TRUE(unit.supports_vane_swing());
  EXPECT_FALSE(unit.supports_dry_temperature());
  EXPECT_FALSE(unit.has_status_display());
}

TEST(ResponseTypes, EachGetResponseReadsOnlyItsOwnCommand) {
  expect_reads_only<SettingsGetResponsePacket>(GetCommand::SETTINGS);
  expect_reads_only<CurrentTempGetResponsePacket>(GetCommand::CURRENT_TEMP);
  expect_reads_only<ErrorStateGetResponsePacket>(GetCommand::ERROR_INFO);
  expect_reads_only<StatusGetResponsePacket>(GetCommand::STATUS);
  expect_reads_only<RunStateGetResponsePacket>(GetCommand::RUN_STATE);
  expect_reads_only<ZoneGetResponsePacket>(GetCommand::ZONE_STATE);
  expect_reads_only<Functions1GetResponsePacket>(GetCommand::FUNCTIONS_1);
  expect_reads_only<Functions2GetResponsePacket>(GetCommand::FUNCTIONS_2);
  expect_reads_only<ThermostatStateDownloadResponsePacket>(GetCommand::THERMOSTAT_STATE_DOWNLOAD);
}

TEST(ResponseTypes, CapturedFramesAreReadAsTheirOwnTypeOnly) {
  EXPECT_TRUE(Packet::try_from_raw<SettingsGetResponsePacket>(frame(SETTINGS_HEAT_18)).has_value());
  EXPECT_FALSE(Packet::try_from_raw<CurrentTempGetResponsePacket>(frame(SETTINGS_HEAT_18)).has_value());
  EXPECT_FALSE(Packet::try_from_raw<CapabilitiesResponsePacket>(frame(SETTINGS_HEAT_18)).has_value());
  EXPECT_FALSE(Packet::try_from_raw<SetResponsePacket>(frame(SETTINGS_HEAT_18)).has_value());

  EXPECT_TRUE(Packet::try_from_raw<CapabilitiesResponsePacket>(frame(CAPABILITIES_MSZ_FS)).has_value());
  EXPECT_FALSE(Packet::try_from_raw<SettingsGetResponsePacket>(frame(CAPABILITIES_MSZ_FS)).has_value());

  // Captured: what this library answers the MHK2's requests with
  const char *const connect_response = "[FC.7A.01.30.01]00 54";
  const char *const set_response = "[FC.61.01.30.10]00.00.00.00.00.00.00.00.00.00.00.00.00.00.00.00 5E";
  EXPECT_TRUE(Packet::try_from_raw<ConnectResponsePacket>(frame(connect_response)).has_value());
  EXPECT_FALSE(Packet::try_from_raw<ConnectResponsePacket>(frame(set_response)).has_value());
  EXPECT_TRUE(Packet::try_from_raw<SetResponsePacket>(frame(set_response)).has_value());
  EXPECT_TRUE(read_as<SetResponsePacket>(set_response).is_successful());
  EXPECT_FALSE(Packet::try_from_raw<SetResponsePacket>(frame(connect_response)).has_value());
}
