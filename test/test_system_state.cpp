// Host tests for ITPSystemState: which packets it passes on to receivers, how long it keeps them, and what it reports
// about the heat pump's mode. Build and run with test/run.sh.
//
// The frames are captures from an MSZ-FS indoor unit with an MHK2 thermostat.
#include <optional>

#include <gtest/gtest.h>

#include "captures.h"
#include "host.h"
#include "itp_packets.h"
#include "itp_systemstate.h"

using namespace itp_packet;
using itp_test::now_ms;
using itp_test::read_as;

namespace {

// From the unit: heating to 18 °C, cooling to 24 °C, auto at 17 °C
const char *const SETTINGS_HEAT = "[FC.62.01.30.10]02.00.00.01.01.0D.00.00.00.00.00.A4.00.00.00.00 A8";
const char *const SETTINGS_COOL = "[FC.62.01.30.10]02.00.00.01.03.07.00.00.00.00.00.B0.00.00.00.00 A0";
const char *const SETTINGS_AUTO = "[FC.62.01.30.10]02.00.00.01.08.0E.00.00.00.00.00.A2.00.00.00.00 A2";
// From the unit: 18 °C in the room
const char *const CURRENT_TEMP = "[FC.62.01.30.10]03.00.00.08.00.01.A4.A4.FE.00.00.00.00.00.00.00 0B";
// From the MHK2: 18 °C and 20.5 °C at the thermostat
const char *const REMOTE_TEMP_18 = "[FC.41.01.30.10]07.01.14.A4.00.00.00.00.00.00.00.00.00.00.00.00 BE";
const char *const REMOTE_TEMP_20_5 = "[FC.41.01.30.10]07.01.19.A9.00.00.00.00.00.00.00.00.00.00.00.00 B4";
// From this library, answering the MHK2's connect request
const char *const CONNECT_RESPONSE = "[FC.7A.01.30.01]00 54";

// Keeps count of what it is sent, and the last temperatures
struct RecordingReceiver : ITPPacketReceiver {
  using ITPPacketReceiver::receive_packet;

  int settings = 0;
  int current_temps = 0;
  int remote_temps = 0;
  int untyped = 0;
  float last_target = 0;
  float last_remote_temp = 0;

  void receive_packet(const SettingsGetResponsePacket &packet) override {
    settings++;
    last_target = packet.get_target_temp();
  }
  void receive_packet(const CurrentTempGetResponsePacket &) override { current_temps++; }
  void receive_packet(const RemoteTemperatureSetRequestPacket &packet) override {
    remote_temps++;
    last_remote_temp = packet.get_remote_temperature();
  }
  void receive_packet(const Packet &) override { untyped++; }

  int total() const { return settings + current_temps + remote_temps + untyped; }
};

class SystemState : public itp_test::ClockTest {
 protected:
  ITPSystemState state;
  RecordingReceiver receiver;

  void SetUp() override {
    ClockTest::SetUp();
    state.register_receiver(&receiver);
  }
};

}  // namespace

TEST_F(SystemState, HeatpumpPacketGoesToTheReceiverForItsType) {
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  EXPECT_EQ(receiver.settings, 1);
  EXPECT_FLOAT_EQ(receiver.last_target, 18.0f);
  EXPECT_EQ(receiver.total(), 1);

  state.cache_heatpump_packet(read_as<CurrentTempGetResponsePacket>(CURRENT_TEMP));
  EXPECT_EQ(receiver.current_temps, 1);
  EXPECT_EQ(receiver.total(), 2);
}

TEST_F(SystemState, ARepeatedHeatpumpPacketIsNotPassedOnAgain) {
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  EXPECT_EQ(receiver.settings, 1);

  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_COOL));
  EXPECT_EQ(receiver.settings, 2);
  EXPECT_FLOAT_EQ(receiver.last_target, 24.0f);

  // Back to the first: that is a change too
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  EXPECT_EQ(receiver.settings, 3);
}

// One type repeating does not hold back another
TEST_F(SystemState, EachPacketTypeIsTrackedOnItsOwn) {
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  state.cache_heatpump_packet(read_as<CurrentTempGetResponsePacket>(CURRENT_TEMP));
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  state.cache_heatpump_packet(read_as<CurrentTempGetResponsePacket>(CURRENT_TEMP));
  EXPECT_EQ(receiver.settings, 1);
  EXPECT_EQ(receiver.current_temps, 1);
}

TEST_F(SystemState, EveryRegisteredReceiverIsTold) {
  RecordingReceiver second;
  state.register_receiver(&second);

  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  EXPECT_EQ(receiver.settings, 1);
  EXPECT_EQ(second.settings, 1);
}

// A connect response carries no state: it is neither kept nor passed on
TEST_F(SystemState, PacketsWithoutStateAreNotPassedOn) {
  state.cache_heatpump_packet(read_as<ConnectResponsePacket>(CONNECT_RESPONSE));
  EXPECT_EQ(receiver.total(), 0);
}

TEST_F(SystemState, ARepeatedThermostatPacketIsPassedOnOnlyWhenAsked) {
  state.cache_thermostat_packet(read_as<RemoteTemperatureSetRequestPacket>(REMOTE_TEMP_18));
  EXPECT_EQ(receiver.remote_temps, 1);
  EXPECT_FLOAT_EQ(receiver.last_remote_temp, 18.0f);

  state.cache_thermostat_packet(read_as<RemoteTemperatureSetRequestPacket>(REMOTE_TEMP_18));
  EXPECT_EQ(receiver.remote_temps, 1);

  state.cache_thermostat_packet(read_as<RemoteTemperatureSetRequestPacket>(REMOTE_TEMP_18), true);
  EXPECT_EQ(receiver.remote_temps, 2);

  state.cache_thermostat_packet(read_as<RemoteTemperatureSetRequestPacket>(REMOTE_TEMP_20_5));
  EXPECT_EQ(receiver.remote_temps, 3);
  EXPECT_FLOAT_EQ(receiver.last_remote_temp, 20.5f);
}

TEST_F(SystemState, HeatpumpCacheGivesBackAPacketUntilItIsTooOld) {
  EXPECT_FALSE(state.check_heatpump_cache<SettingsGetResponsePacket>().has_value());

  now_ms = 1000;
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_COOL));

  now_ms = 1500;
  const std::optional<SettingsGetResponsePacket> fresh = state.check_heatpump_cache<SettingsGetResponsePacket>();
  ASSERT_TRUE(fresh.has_value());
  EXPECT_FLOAT_EQ(fresh->get_target_temp(), 24.0f);
  EXPECT_FALSE(state.check_heatpump_cache<CurrentTempGetResponsePacket>().has_value());

  // The caller chooses how old is too old
  now_ms = 1000 + 5000;
  EXPECT_FALSE(state.check_heatpump_cache<SettingsGetResponsePacket>(4999).has_value());
  EXPECT_TRUE(state.check_heatpump_cache<SettingsGetResponsePacket>(5000).has_value());
}

// The unit sending the same thing again shows the packet is still current, even though receivers hear nothing
TEST_F(SystemState, ARepeatKeepsTheCachedPacketFresh) {
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));

  now_ms = 8000;
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  EXPECT_EQ(receiver.settings, 1);

  now_ms = 9000;
  EXPECT_TRUE(state.check_heatpump_cache<SettingsGetResponsePacket>(2000).has_value());
}

TEST_F(SystemState, ThermostatCacheReportsItsAge) {
  EXPECT_FALSE(state.get_thermostat_cache_age<RemoteTemperatureSetRequestPacket>().has_value());
  EXPECT_FALSE(state.check_thermostat_cache<RemoteTemperatureSetRequestPacket>().has_value());

  now_ms = 1000;
  state.cache_thermostat_packet(read_as<RemoteTemperatureSetRequestPacket>(REMOTE_TEMP_18));

  now_ms = 1750;
  EXPECT_EQ(state.get_thermostat_cache_age<RemoteTemperatureSetRequestPacket>(), 750u);
  const auto cached = state.check_thermostat_cache<RemoteTemperatureSetRequestPacket>(1000);
  ASSERT_TRUE(cached.has_value());
  EXPECT_FLOAT_EQ(cached->get_remote_temperature(), 18.0f);
  EXPECT_FALSE(state.check_thermostat_cache<RemoteTemperatureSetRequestPacket>(500).has_value());

  // The same reading again starts the age over
  now_ms = 2000;
  state.cache_thermostat_packet(read_as<RemoteTemperatureSetRequestPacket>(REMOTE_TEMP_18));
  now_ms = 2100;
  EXPECT_EQ(state.get_thermostat_cache_age<RemoteTemperatureSetRequestPacket>(), 100u);
}

TEST_F(SystemState, ReportsWhetherTheHeatpumpIsOnHeatOrCool) {
  EXPECT_FALSE(state.is_heatpump_on_heat());
  EXPECT_FALSE(state.is_heatpump_on_cool());

  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));
  EXPECT_TRUE(state.is_heatpump_on_heat());
  EXPECT_FALSE(state.is_heatpump_on_cool());

  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_COOL));
  EXPECT_FALSE(state.is_heatpump_on_heat());
  EXPECT_TRUE(state.is_heatpump_on_cool());

  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_AUTO));
  EXPECT_FALSE(state.is_heatpump_on_heat());
  EXPECT_FALSE(state.is_heatpump_on_cool());
}

// The mode is still known a few update intervals after the last settings response, and not for ever
TEST_F(SystemState, HeatOrCoolOutlivesAFewMissedUpdates) {
  state.cache_heatpump_packet(read_as<SettingsGetResponsePacket>(SETTINGS_HEAT));

  now_ms = 10 * 1000;
  EXPECT_TRUE(state.is_heatpump_on_heat());

  now_ms = 10 * 60 * 1000;
  EXPECT_FALSE(state.is_heatpump_on_heat());
}

TEST_F(SystemState, RemembersWhetherTheHeatpumpIsConnected) {
  EXPECT_FALSE(state.is_connected());
  state.set_connected(true);
  EXPECT_TRUE(state.is_connected());
  state.set_connected(false);
  EXPECT_FALSE(state.is_connected());
}
