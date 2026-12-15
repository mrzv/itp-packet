// Host tests for the time an enhanced MHK is given in the state download response. An MHK2 adopts any time it is
// sent, so without a time source the timestamp has to stay zeroed. Build and run with test/run.sh.
#include <cstdint>
#include <ctime>
#include <vector>

#include <gtest/gtest.h>

#include "host.h"
#include "itp_shim.h"
#include "itp_packets.h"
#include "itp_heatpump.h"
#include "itp_thermostat.h"

using namespace itp_packet;
using itp_test::FakeUart;
using itp_test::now_ms;

namespace {

// Payload bytes of the state download response (see packets/thermostat.h)
const uint8_t PL_TIMESTAMP = 1;
const uint8_t PL_HEAT_SETPOINT = 7;
const uint8_t PL_FLAGS = 10;

// The timestamp as the thermostat packs it
uint32_t pack(uint32_t year, uint32_t mon, uint32_t day, uint32_t hour, uint32_t min, uint32_t sec) {
  return ((year - 2017) << 26) | (mon << 22) | (day << 17) | (hour << 12) | (min << 6) | sec;
}

uint32_t sent_timestamp(const std::vector<uint8_t> &payload) {
  return ((uint32_t) payload[PL_TIMESTAMP] << 24) | ((uint32_t) payload[PL_TIMESTAMP + 1] << 16) |
         ((uint32_t) payload[PL_TIMESTAMP + 2] << 8) | payload[PL_TIMESTAMP + 3];
}

struct tm time_of(int year, int mon, int day, int hour, int min, int sec) {
  struct tm t{};
  t.tm_year = year - 1900;
  t.tm_mon = mon - 1;
  t.tm_mday = day;
  t.tm_hour = hour;
  t.tm_min = min;
  t.tm_sec = sec;
  return t;
}

// An enhanced MHK connected to the library, with no heat pump answering.
class ThermostatClock : public itp_test::ClockTest {
 protected:
  FakeUart heatpump_uart, thermostat_uart;
  ITPSystemState state;
  Heatpump heatpump{&heatpump_uart, &state};
  Thermostat thermostat{&thermostat_uart, &heatpump, &state};

  void SetUp() override {
    ClockTest::SetUp();
    thermostat.enchanced_mhk(true);
  }

  // Sends a packet from the thermostat and runs the library until it answers (or 2 s pass).
  void send_packet(const RawPacket &packet) {
    thermostat_uart.written.clear();
    thermostat_uart.push(packet);
    for (uint32_t end = now_ms + 2000; now_ms < end && thermostat_uart.written.empty(); now_ms += 10) {
      thermostat.loop();
    }
  }

  // Asks for a state download and returns the response's payload (empty if none came).
  std::vector<uint8_t> state_download() {
    RawPacket request(PacketType::GET_REQUEST, 16);
    request.set_payload_byte(0, static_cast<uint8_t>(GetCommand::THERMOSTAT_STATE_DOWNLOAD));
    send_packet(request);
    if (thermostat_uart.written.empty())
      return {};
    const std::vector<uint8_t> &response = thermostat_uart.written.front();
    return std::vector<uint8_t>(response.begin() + PACKET_HEADER_SIZE, response.end() - 1);
  }

  // The timestamp in the next state download, which must be answered.
  uint32_t downloaded_timestamp() {
    const std::vector<uint8_t> payload = state_download();
    EXPECT_EQ(payload.size(), 16u) << "state download was not answered";
    return payload.size() == 16 ? sent_timestamp(payload) : 0xFFFFFFFF;
  }

  // Sends the thermostat's periodic clock upload (flags 0x01) with the given packed timestamp.
  void clock_upload(uint32_t packed) {
    RawPacket upload(PacketType::SET_REQUEST, 16);
    upload.set_payload_byte(0, static_cast<uint8_t>(SetCommand::THERMOSTAT_STATE_UPLOAD));
    upload.set_payload_byte(1, 0x01);
    for (uint8_t i = 0; i < 4; i++) {
      upload.set_payload_byte(2 + i, (packed >> (24 - 8 * i)) & 0xFF);
    }
    send_packet(upload);
  }

  // The thermostat (re)connecting
  void hello() {
    RawPacket packet(PacketType::SET_REQUEST, 16);
    packet.set_payload_byte(0, static_cast<uint8_t>(SetCommand::THERMOSTAT_HELLO));
    send_packet(packet);
  }
};

TEST_F(ThermostatClock, NoTimeSourceLeavesTheTimestampZeroed) {
  thermostat.set_heat_setpoint(17.0f);

  const std::vector<uint8_t> payload = state_download();
  ASSERT_EQ(payload.size(), 16u) << "state download was not answered";
  EXPECT_EQ(sent_timestamp(payload), 0u);
  EXPECT_EQ(payload[PL_FLAGS], 0x00) << "timestamp flags are set";
  EXPECT_NE(payload[PL_HEAT_SETPOINT], 0x00) << "the setpoint is no longer sent";
}

TEST_F(ThermostatClock, TimeSourceIsSentOnceItIsSet) {
  thermostat.set_heat_setpoint(17.0f);
  EXPECT_EQ(downloaded_timestamp(), 0u) << "before the time source is set";

  thermostat.set_timestruct_source([]() { return time_of(2026, 12, 10, 9, 40, 35); });
  const std::vector<uint8_t> payload = state_download();
  ASSERT_EQ(payload.size(), 16u) << "state download was not answered";
  EXPECT_EQ(sent_timestamp(payload), pack(2026, 12, 10, 9, 40, 35));
  EXPECT_EQ(payload[PL_FLAGS], 0x07);
}

// An MHK2 shows WAIT while the state downloads carry no time. Without a time source it is sent a clock started
// from the first time it reports after connecting, or from the placeholder if it reports none.
TEST_F(ThermostatClock, NothingIsSentBeforeTheMhkReports) { EXPECT_EQ(downloaded_timestamp(), 0u); }

TEST_F(ThermostatClock, MhkClockIsSentBackAndKeepsRunning) {
  clock_upload(pack(2026, 12, 10, 11, 21, 39));
  const uint32_t start = 0;  // the upload arrived at 0 ms

  now_ms = start + 5000;
  const std::vector<uint8_t> payload = state_download();
  ASSERT_EQ(payload.size(), 16u) << "state download was not answered";
  EXPECT_EQ(sent_timestamp(payload), pack(2026, 12, 10, 11, 21, 44)) << "5 s after the report";
  EXPECT_EQ(payload[PL_FLAGS], 0x07);

  // Its later reports (which now follow the fallback clock) don't restart it
  clock_upload(pack(2026, 12, 10, 11, 21, 40));
  now_ms = start + 65000;
  EXPECT_EQ(downloaded_timestamp(), pack(2026, 12, 10, 11, 22, 44)) << "65 s after the report";

  // Through midnight, a month end and a year end
  now_ms = start + 65000 + 21u * 86400u * 1000u + 13u * 3600u * 1000u;  // + 21 days 13 hours
  EXPECT_EQ(downloaded_timestamp(), pack(2027, 1, 1, 0, 22, 44)) << "over the year end";
}

TEST_F(ThermostatClock, FallbackClockKnowsLeapYears) {
  clock_upload(pack(2028, 2, 28, 23, 59, 58));
  now_ms = 4000;
  EXPECT_EQ(downloaded_timestamp(), pack(2028, 2, 29, 0, 0, 2));
}

TEST_F(ThermostatClock, HelloStartsOverAndAnMhkWithoutAClockGetsThePlaceholder) {
  clock_upload(pack(2026, 12, 10, 11, 21, 39));
  EXPECT_NE(downloaded_timestamp(), 0u);

  hello();
  EXPECT_EQ(downloaded_timestamp(), 0u) << "after a Hello, before a new report";

  const uint32_t start = now_ms;
  clock_upload(0);
  now_ms = start + 9000;
  const std::vector<uint8_t> payload = state_download();
  ASSERT_EQ(payload.size(), 16u) << "state download was not answered";
  EXPECT_EQ(sent_timestamp(payload), pack(2024, 1, 1, 0, 0, 9)) << "the placeholder, 9 s on";
  EXPECT_EQ(payload[PL_FLAGS], 0x07);
}

TEST_F(ThermostatClock, RealTimeWinsOverTheFallbackClock) {
  clock_upload(pack(2028, 2, 28, 23, 59, 58));
  thermostat.set_timestruct_source([]() { return time_of(2026, 12, 10, 11, 14, 0); });
  EXPECT_EQ(downloaded_timestamp(), pack(2026, 12, 10, 11, 14, 0));
}

// The MHK normally reports its clock within seconds of connecting. If it never does, it must not be left on WAIT.
TEST_F(ThermostatClock, PlaceholderIsSentIfTheMhkNeverReports) {
  // The wait runs from the first download that had no time to send
  state_download();
  now_ms = 25000;
  EXPECT_EQ(downloaded_timestamp(), 0u) << "no report for 25 s";

  now_ms = 35000;
  const std::vector<uint8_t> payload = state_download();
  ASSERT_EQ(payload.size(), 16u) << "state download was not answered";
  EXPECT_EQ(sent_timestamp(payload), pack(2024, 1, 1, 0, 0, 0)) << "no report for 30 s";
  EXPECT_EQ(payload[PL_FLAGS], 0x07);

  now_ms = 35000 + 20000;
  EXPECT_EQ(downloaded_timestamp(), pack(2024, 1, 1, 0, 0, 20)) << "the placeholder keeps running";
}

TEST_F(ThermostatClock, HelloRestartsTheWaitForTheMhkClock) {
  state_download();
  now_ms = 35000;
  EXPECT_NE(downloaded_timestamp(), 0u) << "the placeholder, after the first wait ran out";

  hello();
  const uint32_t start = now_ms;
  EXPECT_EQ(downloaded_timestamp(), 0u) << "straight after the Hello";
  now_ms = start + 20000;
  EXPECT_EQ(downloaded_timestamp(), 0u) << "20 s after the Hello";

  // A report inside the wait is used, not the placeholder (compared by date: the time of day has moved on)
  clock_upload(pack(2026, 12, 10, 14, 30, 0));
  now_ms = start + 200000;
  EXPECT_EQ(downloaded_timestamp() >> 17, pack(2026, 12, 10, 0, 0, 0) >> 17);
}

}  // namespace
