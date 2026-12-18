// Exercise the shared link in the application's loop order: the heat pump runs before the thermostat.
#include <algorithm>
#include <cstdint>

#include <gtest/gtest.h>

#include "host.h"
#include "itp_thermostat.h"

using namespace itp_packet;
using itp_test::FakeUart;
using itp_test::now_ms;

namespace {

// Answer reads with constant data, so an unchanged value after a write is distinguishable from a cache hit.
struct Unit : FakeUart {
  bool lose_ack = false;
  bool supports_runstate = true;

  void write_array(const uint8_t *data, size_t len) override {
    FakeUart::write_array(data, len);
    const auto type = data[PACKET_HEADER_INDEX_PACKET_TYPE];
    const auto command = data[PACKET_HEADER_SIZE];
    if (type == static_cast<uint8_t>(PacketType::SET_REQUEST)) {
      if (!lose_ack)
        push(SetResponsePacket().raw_packet());
      return;
    }
    if (!supports_runstate && type == static_cast<uint8_t>(PacketType::GET_REQUEST) &&
        command == static_cast<uint8_t>(GetCommand::RUN_STATE))
      return;
    RawPacket response(static_cast<PacketType>(type + 0x20), 16);
    response.set_payload_byte(0, command);
    push(response);
  }

  int reads(GetCommand command) const {
    return std::count_if(written.begin(), written.end(), [command](const auto &frame) {
      return frame[PACKET_HEADER_INDEX_PACKET_TYPE] == static_cast<uint8_t>(PacketType::GET_REQUEST) &&
             frame[PACKET_HEADER_SIZE] == static_cast<uint8_t>(command);
    });
  }
};

struct SettingsReceiver : ITPPacketReceiver {
  int reports = 0;
  void receive_packet(const SettingsGetResponsePacket &) override { reports++; }
};

class ThermostatPolling : public itp_test::ClockTest {
 protected:
  Unit unit;
  FakeUart wall;
  SettingsReceiver receiver;
  ITPSystemState state;
  Heatpump pump{&unit, &state};
  Thermostat thermostat{&wall, &pump, &state};

  void run(uint32_t duration_ms) {
    for (uint32_t elapsed = 0; elapsed < duration_ms; elapsed += 10, now_ms += 10) {
      pump.loop();
      thermostat.loop();
    }
  }

  void SetUp() override {
    ClockTest::SetUp();
    state.register_receiver(&receiver);
    run(200);  // Connect and identify
    unit.written.clear();
  }
};

TEST_F(ThermostatPolling, SplitThermostatFrameGetsTheNextSlot) {
  now_ms = 6100;  // The first periodic update is due
  const auto &request = GetRequestPacket::get_functions_1_instance().raw_packet();
  wall.push(request.get_bytes(), PACKET_HEADER_SIZE);
  run(100);  // First unread UART bytes, then a partial frame in the parser
  wall.push(request.get_bytes() + PACKET_HEADER_SIZE, request.get_length() - PACKET_HEADER_SIZE);
  run(500);
  ASSERT_FALSE(unit.written.empty());
  EXPECT_EQ(unit.written.front()[PACKET_HEADER_SIZE], static_cast<uint8_t>(GetCommand::FUNCTIONS_1));
  EXPECT_EQ(wall.written.size(), 1u);
  EXPECT_GT(unit.reads(GetCommand::STATUS), 0);
}

TEST_F(ThermostatPolling, ThermostatReadAtTheYieldLimitStillReplacesThePoll) {
  now_ms = 6100;
  const auto &request = GetRequestPacket::get_runstate_instance().raw_packet();
  wall.push(request.get_bytes(), PACKET_HEADER_SIZE);
  run(340);
  wall.push(request.get_bytes() + PACKET_HEADER_SIZE, request.get_length() - PACKET_HEADER_SIZE);
  run(500);
  EXPECT_EQ(wall.written.size(), 1u);
  EXPECT_EQ(unit.reads(GetCommand::RUN_STATE), 1);
  EXPECT_GT(unit.reads(GetCommand::STATUS), 0);
}

TEST_F(ThermostatPolling, ConstantThermostatTrafficLeavesRoomForPeriodicReads) {
  for (int i = 0; i < 300; ++i)
    wall.push(GetRequestPacket::get_functions_1_instance().raw_packet());
  now_ms = 6100;
  run(3000);
  EXPECT_GT(wall.written.size(), 50u);
  EXPECT_GT(unit.reads(GetCommand::STATUS), 0);
  EXPECT_GT(unit.reads(GetCommand::ERROR_INFO), 0);
}

TEST_F(ThermostatPolling, ThermostatArrivingDuringAPollDoesNotWaitForAnotherPoll) {
  now_ms = 6100;
  run(10);  // A poll is awaiting its response
  wall.push(GetRequestPacket::get_functions_2_instance().raw_packet());
  run(500);
  ASSERT_GE(unit.written.size(), 2u);
  EXPECT_EQ(unit.written[1][PACKET_HEADER_SIZE], static_cast<uint8_t>(GetCommand::FUNCTIONS_2));
  EXPECT_EQ(wall.written.size(), 1u);
}

TEST_F(ThermostatPolling, FreshReadsReplaceBackgroundPollsButNeverThermostatRequests) {
  wall.push(GetRequestPacket::get_settings_instance().raw_packet());
  wall.push(GetRequestPacket::get_settings_instance().raw_packet());
  wall.push(GetRequestPacket::get_runstate_instance().raw_packet());
  wall.push(GetRequestPacket::get_current_temp_instance().raw_packet());
  wall.push(GetRequestPacket::get_error_info_instance().raw_packet());
  wall.push(GetRequestPacket::get_status_instance().raw_packet());
  run(7000);
  EXPECT_EQ(wall.written.size(), 6u);
  EXPECT_EQ(unit.reads(GetCommand::SETTINGS), 2);
  EXPECT_EQ(unit.reads(GetCommand::RUN_STATE), 1);
  EXPECT_EQ(unit.reads(GetCommand::CURRENT_TEMP), 1);
  EXPECT_EQ(unit.reads(GetCommand::ERROR_INFO), 1);
  EXPECT_GT(unit.reads(GetCommand::STATUS), 1);
  run(6000);
  EXPECT_GT(unit.reads(GetCommand::SETTINGS), 2);
  EXPECT_EQ(unit.reads(GetCommand::CURRENT_TEMP), 1);
  run(6000);
  EXPECT_GT(unit.reads(GetCommand::RUN_STATE), 1);
  EXPECT_GT(unit.reads(GetCommand::CURRENT_TEMP), 1);
  EXPECT_EQ(unit.reads(GetCommand::ERROR_INFO), 1);
  run(20000);  // Include a full polling interval after the 30 s error cache expires
  EXPECT_GT(unit.reads(GetCommand::ERROR_INFO), 1);
}

TEST_F(ThermostatPolling, ReadBeforeAWriteCannotConfirmItEvenIfTheAcknowledgementIsLost) {
  wall.push(GetRequestPacket::get_settings_instance().raw_packet());
  run(20);  // The response is in transit when the command is queued
  unit.lose_ack = true;
  ASSERT_TRUE(pump.send_command(ClimateCommand().power(true)));
  run(1500);
  EXPECT_EQ(unit.reads(GetCommand::SETTINGS), 2);
  EXPECT_EQ(receiver.reports, 2);  // The unit didn't adopt the new value
}

TEST_F(ThermostatPolling, SettingsWriteDuringAnUpdateIsReadBackBeforeTheNextStatusReport) {
  now_ms = 6100;
  for (int i = 0; i < 20 && !unit.reads(GetCommand::SETTINGS); ++i)
    run(10);
  ASSERT_EQ(unit.reads(GetCommand::SETTINGS), 1);
  ASSERT_TRUE(pump.send_command(ClimateCommand().power(true)));
  for (int i = 0; i < 20 && !unit.reads(GetCommand::STATUS); ++i)
    run(10);
  ASSERT_GT(unit.reads(GetCommand::STATUS), 0);
  EXPECT_EQ(receiver.reports, 2);
}

TEST_F(ThermostatPolling, WallCanSupplyItsOwnReadback) {
  wall.push(SettingsSetRequestPacket().set_power(true).raw_packet());
  wall.push(GetRequestPacket::get_settings_instance().raw_packet());
  run(500);
  EXPECT_EQ(wall.written.size(), 2u);
  EXPECT_EQ(unit.reads(GetCommand::SETTINGS), 1);
  EXPECT_EQ(receiver.reports, 1);
  wall.push(SettingsSetRequestPacket().set_power(true).raw_packet());
  run(500);
  EXPECT_EQ(unit.reads(GetCommand::SETTINGS), 2);
  EXPECT_EQ(receiver.reports, 2);
}

TEST_F(ThermostatPolling, FilterAndZoneWritesRefreshOnlyTheirOwnValues) {
  pump.enable_zones();
  ASSERT_TRUE(pump.set_remote_temperature(21));
  ASSERT_TRUE(pump.reset_filter());
  ASSERT_TRUE(pump.set_zone_active(0));
  run(500);
  EXPECT_EQ(unit.reads(GetCommand::RUN_STATE), 1);
  EXPECT_EQ(unit.reads(GetCommand::ZONE_STATE), 1);
  EXPECT_EQ(unit.reads(GetCommand::SETTINGS), 0);
  EXPECT_EQ(unit.reads(GetCommand::CURRENT_TEMP), 0);
}

TEST_F(ThermostatPolling, RepeatedSettingsWritesLeaveRoomForZoneConfirmation) {
  pump.enable_zones();
  ASSERT_TRUE(pump.set_zone_active(0));
  ASSERT_TRUE(pump.send_command(ClimateCommand().power(true)));
  for (int i = 0; i < 100; ++i) {
    const int reads = unit.reads(GetCommand::SETTINGS);
    run(10);
    if (unit.reads(GetCommand::SETTINGS) > reads) {
      ASSERT_TRUE(pump.send_command(ClimateCommand().power(reads % 2)));
    }
  }
  EXPECT_GT(unit.reads(GetCommand::SETTINGS), 2);
  EXPECT_EQ(unit.reads(GetCommand::ZONE_STATE), 1);
}

TEST_F(ThermostatPolling, DisablingZonesDuringAnUpdateCancelsThePendingZoneRead) {
  pump.enable_zones();
  now_ms = 6100;
  run(10);
  pump.enable_zones(false);
  run(500);
  EXPECT_GT(unit.reads(GetCommand::STATUS), 0);
  EXPECT_EQ(unit.reads(GetCommand::ZONE_STATE), 0);
}

TEST_F(ThermostatPolling, FilterResetAheadOfTheFifthAttemptDoesNotCauseASixth) {
  unit.supports_runstate = false;
  for (int i = 0; i < 4; ++i) {
    ASSERT_TRUE(pump.reset_filter());
    run(1150);
  }
  ASSERT_EQ(unit.reads(GetCommand::RUN_STATE), 4);
  now_ms = 6100;
  wall.push(GetRequestPacket::get_settings_instance().raw_packet().get_bytes(), PACKET_HEADER_SIZE);
  run(350);
  ASSERT_TRUE(pump.reset_filter());
  run(5000);
  EXPECT_EQ(unit.reads(GetCommand::RUN_STATE), 5);
  EXPECT_GT(unit.reads(GetCommand::STATUS), 0);
}

TEST_F(ThermostatPolling, UnsupportedRunStateStopsAtFiveMissesEvenWithFilterResets) {
  unit.supports_runstate = false;
  run(45000);
  ASSERT_TRUE(pump.reset_filter());
  run(10000);
  EXPECT_EQ(unit.reads(GetCommand::RUN_STATE), 5);
  EXPECT_GT(unit.reads(GetCommand::STATUS), 5);
}

TEST_F(ThermostatPolling, TruncatedFrameCannotBlockCommandsOrStarvePollingAcrossClockWrap) {
  now_ms = UINT32_MAX - 150;
  wall.push(GetRequestPacket::get_settings_instance().raw_packet().get_bytes(), PACKET_HEADER_SIZE);
  ASSERT_TRUE(pump.send_command(ClimateCommand().power(true)));
  run(100);
  ASSERT_FALSE(unit.written.empty());
  EXPECT_EQ(unit.written.front()[PACKET_HEADER_INDEX_PACKET_TYPE], static_cast<uint8_t>(PacketType::SET_REQUEST));
  run(3000);
  EXPECT_GT(unit.reads(GetCommand::STATUS), 0);
  EXPECT_GT(unit.reads(GetCommand::SETTINGS), 0);
}

TEST_F(ThermostatPolling, RepeatedWritesDoNotPostponePeriodicReadsIndefinitely) {
  for (int i = 0; i < 100; ++i) {
    ASSERT_TRUE(pump.send_command(ClimateCommand().power(i % 2)));
    run(100);
  }
  EXPECT_GT(unit.reads(GetCommand::STATUS), 0);
  EXPECT_GT(unit.reads(GetCommand::CURRENT_TEMP), 0);
}

}  // namespace
