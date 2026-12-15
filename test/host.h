// Shared by the host tests: the clock that stands in for the device's, a base for tests that use it, and a UART
// stand-in.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

#include <gtest/gtest.h>

#include "itp_rawpacket.h"
#include "itp_requests.h"

namespace itp_test {

// What itp_millis() returns. Tests move it forward themselves, so nothing waits on real time.
extern uint32_t now_ms;

// Base for tests that depend on the clock: each one starts at 0 ms.
class ClockTest : public ::testing::Test {
 protected:
  void SetUp() override { now_ms = 0; }
};

// A UART stand-in: bytes pushed to rx are what the library reads; everything it writes is kept in written.
struct FakeUart : itp_packet::ITPByteProvider {
  std::deque<uint8_t> rx;
  std::vector<std::vector<uint8_t>> written;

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
  void write_array(const uint8_t *data, size_t len) override { written.emplace_back(data, data + len); }

  void push(const uint8_t *data, size_t len) { rx.insert(rx.end(), data, data + len); }
  void push(const std::vector<uint8_t> &bytes) { push(bytes.data(), bytes.size()); }
  void push(const itp_packet::RawPacket &packet) { push(packet.get_bytes(), packet.get_length()); }
};

}  // namespace itp_test
