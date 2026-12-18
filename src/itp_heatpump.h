#pragma once

#include "itp_requests.h"
#include "itp_packets.h"
#include "itp_systemstate.h"
#include <coroutine>
#include <expected>
#include <deque>
#include <optional>
#include <memory>
#include <variant>

namespace itp_packet {

static constexpr char HEATPUMP_TAG[] = "mitsubishi_itp.heatpump";

const size_t MAX_INFLIGHT_COMMANDS = 4;

// Requests in a row that may time out before the heat pump is treated as disconnected and the connect handshake
// is sent again. Deliberately high: some units never answer certain requests, and one answer resets the count.
const uint8_t MAX_CONSECUTIVE_TIMEOUTS = 15;

class Heatpump;

class ClimateCommand {
 public:
  ClimateCommand() {};
  Task send(Heatpump &target);

  ClimateCommand &fan_speed(SettingsSetRequestPacket::FanByte fan_speed) {
    fan_speed_ = fan_speed;
    return *this;
  }

  ClimateCommand &power(bool power_on) {
    power_ = power_on;
    return *this;
  }

  ClimateCommand &mode(SettingsSetRequestPacket::ModeByte mode) {
    mode_ = mode;
    return *this;
  }

  ClimateCommand &target_temperature_degC(float target_temperature_degC) {
    target_temperature_degC_ = target_temperature_degC;
    return *this;
  }

  ClimateCommand &vane(SettingsSetRequestPacket::VaneByte vane) {
    vane_ = vane;
    return *this;
  }

  ClimateCommand &horizontal_vane(SettingsSetRequestPacket::HorizontalVaneByte horizontal_vane) {
    horizontal_vane_ = horizontal_vane;
    return *this;
  }

 private:
  std::optional<SettingsSetRequestPacket::FanByte> fan_speed_ = std::nullopt;
  std::optional<bool> power_ = std::nullopt;
  std::optional<SettingsSetRequestPacket::ModeByte> mode_ = std::nullopt;
  std::optional<float> target_temperature_degC_ = std::nullopt;
  std::optional<SettingsSetRequestPacket::VaneByte> vane_ = std::nullopt;
  std::optional<SettingsSetRequestPacket::HorizontalVaneByte> horizontal_vane_ = std::nullopt;
};

class Heatpump : public ITPPacketReader {
 public:
  Heatpump(ITPByteProvider *byte_provider, ITPSystemState *sys_state);

  // Called to tick sending queued requests and reading bytes
  void loop();

  // Enqueues a request to be sent to the heatpump
  void enqueue_request(std::unique_ptr<RequestContext> req);

  void enable_zones(bool enable = true) { zones_enabled_ = enable; };

  // Wait this long between completion of an update and the start of the next update
  void set_update_interval(uint32_t interval_ms) { update_interval_ms_ = interval_ms; };

  // Checks to see if there is room in command_tasks_ then executes comand and stores the Task
  bool send_command(ClimateCommand command);

  bool reset_filter();

  bool set_remote_temperature(float degC);
  bool use_internal_temperature();
  bool set_zone_active(uint8_t zone, bool active = true);

 private:
  ITPByteProvider &byte_provider_;  // UART for Heatpump
  ITPSystemState &sys_state_;       // System cache / notifier
  friend class Thermostat;
  const ITPPacketReader *thermostat_ = nullptr;  // Non-owning; registered for the thermostat's lifetime

  std::deque<std::unique_ptr<RequestContext>> request_queue_;
  Task hp_task_;  // Currently running task (for connecting and getting updates)
  std::unique_ptr<RequestContext> current_request_ctx_ = nullptr;  // Currently in-flight request to heatpump
  uint32_t update_completed_millis_ = 0;
  uint32_t packet_sent_millis_ = 0;

  bool connected_ = false;
  uint8_t consecutive_timeouts_ = 0;  // Requests timed out since the last response

  bool zones_enabled_ = false;

  uint32_t update_interval_ms_ = 6000;

  enum Poll : uint8_t { RUN = 1, SETTINGS = 2, STATUS = 4, TEMP = 8, ERRORS = 16, ZONES = 32 };
  uint8_t pending_polls_ = 0;   // Remaining periodic reads
  uint8_t readbacks_ = 0;       // Writes not yet covered by a read
  uint8_t readback_batch_ = 0;  // Snapshot to drain before repeating a type
  bool periodic_update_ = false;
  bool readback_last_ = false;
  std::optional<uint32_t> poll_wait_since_;
  std::optional<size_t> requests_ahead_;  // Existing FIFO entries ahead of a reserved poll slot

  void write_raw_packet_(const RawPacket &packet_to_send) const;  // Write out packet to heatpump UART

  void schedule_updates_();
  void invalidate_after_write_(const RawPacket &request);
  bool poll_readback_();
  bool poll_next_(uint8_t due);
  template<class Response> bool poll_if_due_(uint8_t poll, uint32_t max_age_ms, GetRequestPacket &(*request)());
  template<class Response> Task poll_(GetRequestPacket &request);
  Task do_connect();

  // Tasks for currently-in-flight-commands (held so that the coroutine frame lives)
  std::vector<Task> command_tasks_;
  // Returns true if command_tasks_ is smaller than MAX_INFLIGHT_COMMANDS
  bool check_command_queue_();

  // Creates the appropriate coroutine structure for a packet and enqueues it
  template<class ResponsePacket> Task enqueue_packet(Packet packet) {
    std::unique_ptr<RequestContext> req = std::make_unique<RequestContext>(packet);

    std::optional<ResponsePacket> response_pkt =
        co_await RequestAwaiter<ResponsePacket, Heatpump>(std::move(req), *this);

    if (!response_pkt) {
      ITP_LOGW(HEATPUMP_TAG, "No response to enqueued heatpump packet!");
    }
  };

  // Not all equipment seems to support runstate, track how many missed runstate responses so we can stop asking if it's
  // unsupported.
  uint8_t runstate_misses_ = 0;
};

}  // namespace itp_packet