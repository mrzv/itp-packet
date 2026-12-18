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
  bool supports_runstate = true;

  void write_array(const uint8_t *data, size_t len) override {
    FakeUart::write_array(data, len);
    const auto type = data[PACKET_HEADER_INDEX_PACKET_TYPE];
    const auto command = data[PACKET_HEADER_SIZE];
    if (type == static_cast<uint8_t>(PacketType::SET_REQUEST)) {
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

class ThermostatPolling : public itp_test::ClockTest {
 protected:
  Unit unit;
  FakeUart wall;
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
    run(200);  // Connect and identify
    unit.written.clear();
  }
};

TEST_F(ThermostatPolling, ThermostatArrivingDuringAPollDoesNotWaitForAnotherPoll) {
  now_ms = 6100;
  run(10);  // A poll is awaiting its response
  wall.push(GetRequestPacket::get_functions_2_instance().raw_packet());
  run(500);
  ASSERT_GE(unit.written.size(), 2u);
  EXPECT_EQ(unit.written[1][PACKET_HEADER_SIZE], static_cast<uint8_t>(GetCommand::FUNCTIONS_2));
  EXPECT_EQ(wall.written.size(), 1u);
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

TEST_F(ThermostatPolling, UnsupportedRunStateStopsAtFiveMissesEvenWithFilterResets) {
  unit.supports_runstate = false;
  run(45000);
  ASSERT_TRUE(pump.reset_filter());
  run(10000);
  EXPECT_EQ(unit.reads(GetCommand::RUN_STATE), 5);
  EXPECT_GT(unit.reads(GetCommand::STATUS), 5);
}

}  // namespace
