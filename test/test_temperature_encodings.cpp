// Host tests for the temperature encodings in ITPUtils: the byte a temperature is sent as, and back.
// Build and run with test/run.sh.
//
// The captured values are from an MSZ-FS indoor unit with an MHK2 thermostat. A captured frame often carries the
// same temperature in two encodings, which is what ties the bytes below to a temperature.
#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "itp_utils.h"

using itp_packet::ITPUtils;

namespace {

const float NO_VALUE = std::nanf("");

// Two bytes for the same temperature, and the temperature each should decode to
struct CapturedPair {
  uint8_t legacy;
  uint8_t scale_a;
  float legacy_deg_c;
  float scale_a_deg_c;
};

// Target temperature in Settings responses from the unit (payload bytes 5 and 11)
const CapturedPair CAPTURED_TARGETS[] = {
    {0x07, 0xB0, 24.0f, 24.0f}, {0x0A, 0xAA, 21.0f, 21.0f}, {0x0C, 0xA6, 19.0f, 19.0f},
    {0x0D, 0xA4, 18.0f, 18.0f}, {0x0E, 0xA2, 17.0f, 17.0f}, {0x1A, 0xAB, 21.5f, 21.5f},
    {0x1C, 0xA7, 19.5f, 19.5f}, {0x1D, 0xA5, 18.5f, 18.5f}, {0x1E, 0xA3, 17.5f, 17.5f},
};

// The same, with the unit set below 16 °C: the legacy byte stays at its lowest value
const CapturedPair CAPTURED_TARGETS_BELOW_LEGACY_RANGE[] = {
    {0x0F, 0x9F, 16.0f, 15.5f},
    {0x0F, 0x9A, 16.0f, 13.0f},
    {0x0F, 0x94, 16.0f, 10.0f},
};

// Room temperature in Current Temp responses from the unit (payload bytes 3 and 6): the legacy byte is whole degrees
const CapturedPair CAPTURED_ROOM_TEMPS[] = {
    {0x03, 0x9B, 13.0f, 13.5f}, {0x04, 0x9C, 14.0f, 14.0f}, {0x04, 0x9D, 14.0f, 14.5f}, {0x06, 0xA1, 16.0f, 16.5f},
    {0x08, 0xA4, 18.0f, 18.0f}, {0x0A, 0xA8, 20.0f, 20.0f}, {0x0B, 0xAB, 21.0f, 21.5f},
};

// Room temperature in Remote Temperature Set requests from the MHK2 (payload bytes 2 and 3)
const CapturedPair CAPTURED_THERMOSTAT_ROOM_TEMPS[] = {
    {0x0B, 0x9B, 13.5f, 13.5f}, {0x10, 0xA0, 16.0f, 16.0f}, {0x14, 0xA4, 18.0f, 18.0f},
    {0x17, 0xA7, 19.5f, 19.5f}, {0x19, 0xA9, 20.5f, 20.5f},
};

}  // namespace

// Scale A: half degrees from -63.5 °C (0x01) to 63.5 °C (0xFF); 0x00 means no value.

TEST(TempScaleA, DecodesCapturedBytes) {
  for (const auto &c : CAPTURED_TARGETS)
    EXPECT_FLOAT_EQ(ITPUtils::temp_scale_a_to_deg_c(c.scale_a), c.scale_a_deg_c) << "byte " << +c.scale_a;
  for (const auto &c : CAPTURED_TARGETS_BELOW_LEGACY_RANGE)
    EXPECT_FLOAT_EQ(ITPUtils::temp_scale_a_to_deg_c(c.scale_a), c.scale_a_deg_c) << "byte " << +c.scale_a;
  for (const auto &c : CAPTURED_ROOM_TEMPS)
    EXPECT_FLOAT_EQ(ITPUtils::temp_scale_a_to_deg_c(c.scale_a), c.scale_a_deg_c) << "byte " << +c.scale_a;
}

TEST(TempScaleA, EncodesCapturedTemperatures) {
  for (const auto &c : CAPTURED_TARGETS)
    EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(c.scale_a_deg_c), c.scale_a) << c.scale_a_deg_c << " °C";
  for (const auto &c : CAPTURED_ROOM_TEMPS)
    EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(c.scale_a_deg_c), c.scale_a) << c.scale_a_deg_c << " °C";
}

TEST(TempScaleA, StepsByHalfADegree) {
  EXPECT_FLOAT_EQ(ITPUtils::temp_scale_a_to_deg_c(0x80), 0.0f);
  EXPECT_FLOAT_EQ(ITPUtils::temp_scale_a_to_deg_c(0x81), 0.5f);
  EXPECT_FLOAT_EQ(ITPUtils::temp_scale_a_to_deg_c(0x7F), -0.5f);
  EXPECT_FLOAT_EQ(ITPUtils::temp_scale_a_to_deg_c(0xFF), 63.5f);
  EXPECT_FLOAT_EQ(ITPUtils::temp_scale_a_to_deg_c(0x01), -63.5f);
}

// From 0 °C up. Encoding a temperature below zero converts a negative float to an unsigned byte, which C++ leaves
// undefined, and the result depends on the processor; that is fixed, with its own test, in #35.
TEST(TempScaleA, EveryByteFromZeroDegreesUpSurvivesARoundTrip) {
  for (int byte = 0x80; byte <= 0xFF; byte++) {
    const float deg_c = ITPUtils::temp_scale_a_to_deg_c(byte);
    EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(deg_c), byte) << deg_c << " °C";
  }
}

TEST(TempScaleA, OutOfRangeTemperaturesAreClamped) {
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(63.5f), 0xFF);
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(64.0f), 0xFF);
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(1000.0f), 0xFF);
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(-64.5f), 0x00);
  EXPECT_EQ(ITPUtils::deg_c_to_temp_scale_a(-1000.0f), 0x00);
}

// Legacy target temperature: 16 to 31 °C counted down from 31 in the low nibble, with 0x10 added for a half degree.

TEST(LegacyTargetTemp, DecodesCapturedBytes) {
  for (const auto &c : CAPTURED_TARGETS)
    EXPECT_FLOAT_EQ(ITPUtils::legacy_target_temp_to_deg_c(c.legacy), c.legacy_deg_c) << "byte " << +c.legacy;
  for (const auto &c : CAPTURED_TARGETS_BELOW_LEGACY_RANGE)
    EXPECT_FLOAT_EQ(ITPUtils::legacy_target_temp_to_deg_c(c.legacy), c.legacy_deg_c) << "byte " << +c.legacy;
}

TEST(LegacyTargetTemp, EncodesCapturedTemperatures) {
  for (const auto &c : CAPTURED_TARGETS)
    EXPECT_EQ(ITPUtils::deg_c_to_legacy_target_temp(c.legacy_deg_c), c.legacy) << c.legacy_deg_c << " °C";
}

// What the unit itself sends in the legacy byte when its target is below 16 °C
TEST(LegacyTargetTemp, BelowRangeEncodesLikeTheUnit) {
  for (const auto &c : CAPTURED_TARGETS_BELOW_LEGACY_RANGE)
    EXPECT_EQ(ITPUtils::deg_c_to_legacy_target_temp(c.scale_a_deg_c), c.legacy) << c.scale_a_deg_c << " °C";
}

TEST(LegacyTargetTemp, EveryByteSurvivesARoundTrip) {
  for (int byte = 0x00; byte <= 0x1F; byte++) {
    const float deg_c = ITPUtils::legacy_target_temp_to_deg_c(byte);
    EXPECT_EQ(ITPUtils::deg_c_to_legacy_target_temp(deg_c), byte) << deg_c << " °C";
  }
}

TEST(LegacyTargetTemp, EndsOfTheRange) {
  EXPECT_FLOAT_EQ(ITPUtils::legacy_target_temp_to_deg_c(0x0F), 16.0f);
  EXPECT_FLOAT_EQ(ITPUtils::legacy_target_temp_to_deg_c(0x00), 31.0f);
  EXPECT_FLOAT_EQ(ITPUtils::legacy_target_temp_to_deg_c(0x10), 31.5f);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_target_temp(32.0f), 0x10);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_target_temp(1000.0f), 0x10);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_target_temp(-5.0f), 0x0F);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_target_temp(NO_VALUE), 0x0F);
}

// Legacy room temperature from the heat pump: whole degrees from 10 °C (0x00) to 41 °C (0x1F).

TEST(LegacyHeatpumpRoomTemp, DecodesCapturedBytes) {
  for (const auto &c : CAPTURED_ROOM_TEMPS)
    EXPECT_FLOAT_EQ(ITPUtils::legacy_hp_room_temp_to_deg_c(c.legacy), c.legacy_deg_c) << "byte " << +c.legacy;
}

// The unit drops the half degree its other byte carries (14.5 °C is sent as 14); so does the encoder
TEST(LegacyHeatpumpRoomTemp, EncodesHalfDegreesLikeTheUnit) {
  for (const auto &c : CAPTURED_ROOM_TEMPS)
    EXPECT_EQ(ITPUtils::deg_c_to_legacy_hp_room_temp(c.scale_a_deg_c), c.legacy) << c.scale_a_deg_c << " °C";
}

TEST(LegacyHeatpumpRoomTemp, EveryByteSurvivesARoundTrip) {
  for (int byte = 0x00; byte <= 0x1F; byte++) {
    const float deg_c = ITPUtils::legacy_hp_room_temp_to_deg_c(byte);
    EXPECT_EQ(ITPUtils::deg_c_to_legacy_hp_room_temp(deg_c), byte) << deg_c << " °C";
  }
}

TEST(LegacyHeatpumpRoomTemp, EndsOfTheRange) {
  EXPECT_FLOAT_EQ(ITPUtils::legacy_hp_room_temp_to_deg_c(0x00), 10.0f);
  EXPECT_FLOAT_EQ(ITPUtils::legacy_hp_room_temp_to_deg_c(0x1F), 41.0f);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_hp_room_temp(42.0f), 0x1F);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_hp_room_temp(1000.0f), 0x1F);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_hp_room_temp(9.5f), 0x00);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_hp_room_temp(-20.0f), 0x00);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_hp_room_temp(NO_VALUE), 0x00);
}

// Legacy room temperature from a thermostat: half degrees from 8 °C (0x00) to 39.5 °C (0x3F).

TEST(LegacyThermostatRoomTemp, DecodesCapturedBytes) {
  for (const auto &c : CAPTURED_THERMOSTAT_ROOM_TEMPS) {
    EXPECT_FLOAT_EQ(ITPUtils::legacy_ts_room_temp_to_deg_c(c.legacy), c.legacy_deg_c) << "byte " << +c.legacy;
    EXPECT_FLOAT_EQ(ITPUtils::temp_scale_a_to_deg_c(c.scale_a), c.scale_a_deg_c) << "byte " << +c.scale_a;
  }
}

TEST(LegacyThermostatRoomTemp, EncodesCapturedTemperatures) {
  for (const auto &c : CAPTURED_THERMOSTAT_ROOM_TEMPS)
    EXPECT_EQ(ITPUtils::deg_c_to_legacy_ts_room_temp(c.legacy_deg_c), c.legacy) << c.legacy_deg_c << " °C";
}

TEST(LegacyThermostatRoomTemp, EveryByteSurvivesARoundTrip) {
  for (int byte = 0x00; byte <= 0x3F; byte++) {
    const float deg_c = ITPUtils::legacy_ts_room_temp_to_deg_c(byte);
    EXPECT_EQ(ITPUtils::deg_c_to_legacy_ts_room_temp(deg_c), byte) << deg_c << " °C";
  }
}

TEST(LegacyThermostatRoomTemp, EndsOfTheRange) {
  EXPECT_FLOAT_EQ(ITPUtils::legacy_ts_room_temp_to_deg_c(0x00), 8.0f);
  EXPECT_FLOAT_EQ(ITPUtils::legacy_ts_room_temp_to_deg_c(0x3F), 39.5f);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_ts_room_temp(40.0f), 0x3F);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_ts_room_temp(1000.0f), 0x3F);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_ts_room_temp(7.5f), 0x00);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_ts_room_temp(-20.0f), 0x00);
  EXPECT_EQ(ITPUtils::deg_c_to_legacy_ts_room_temp(NO_VALUE), 0x00);
}
