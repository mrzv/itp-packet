#include "itp_heatpump.h"

namespace itp_packet {

Task ClimateCommand::send(Heatpump &target) {
  SettingsSetRequestPacket set_request_packet = SettingsSetRequestPacket();
  if (fan_speed_) {
    set_request_packet.set_fan(*fan_speed_);
  }
  if (power_) {
    set_request_packet.set_power(*power_);
  }
  if (mode_) {
    set_request_packet.set_mode(*mode_);
  }
  if (target_temperature_degC_) {
    set_request_packet.set_target_temperature(*target_temperature_degC_);
  }
  if (vane_) {
    set_request_packet.set_vane(*vane_);
  }
  if (horizontal_vane_) {
    set_request_packet.set_horizontal_vane(*horizontal_vane_);
  }

  std::unique_ptr<RequestContext> req = std::make_unique<RequestContext>(set_request_packet);

  std::optional<SetResponsePacket> response_pkt =
      co_await RequestAwaiter<SetResponsePacket, Heatpump>(std::move(req), target);

  if (!response_pkt) {
    ITP_LOGW(HEATPUMP_TAG, "No response from set request!");
  }
}

Heatpump::Heatpump(ITPByteProvider *byte_provider, ITPSystemState *sys_state)
    : ITPPacketReader(byte_provider, "Heatpump"), byte_provider_{*byte_provider}, sys_state_{*sys_state} {}

void Heatpump::loop() {
  // If we're disconnected try to connect
  // If we're connected, periodically ask for updates
  if (!connected_ && !hp_task_.is_running()) {
    hp_task_ = do_connect();
  } else if (connected_ && !current_request_ctx_ && !hp_task_.is_running()) {
    schedule_updates_();
  }

  if (current_request_ctx_) {
    // If there's a request in-flight, but it's been too long, timeout
    if (itp_millis() - packet_sent_millis_ > 1000) {
      ITP_LOGW(HEATPUMP_TAG,
               "Timed out waiting for %x packet! Please check connection to heat pump as this often "
               "indicates a communication issue.",
               current_request_ctx_->request.get_packet_type());
      current_request_ctx_->handle.resume();
      current_request_ctx_ = nullptr;

      // A unit that has stopped answering altogether (restarted, unplugged) needs the connect handshake again
      // before it will answer anything, so go back to connecting.
      if (connected_ && ++consecutive_timeouts_ >= MAX_CONSECUTIVE_TIMEOUTS) {
        ITP_LOGW(HEATPUMP_TAG, "No response to %u requests in a row, reconnecting to heat pump.",
                 (unsigned) consecutive_timeouts_);
        connected_ = false;
        consecutive_timeouts_ = 0;
        sys_state_.set_connected(false);
      }
    }

    // Otherwise, try to read a response packet
    else if (std::optional<RawPacket> pkt = check_for_packet()) {
      if (pkt->is_response_to(current_request_ctx_->request.raw_packet())) {
        // If we get the response, read it into the context and resume the awaiter
        consecutive_timeouts_ = 0;
        current_request_ctx_->raw_response = pkt;
        current_request_ctx_->handle.resume();
        current_request_ctx_ = nullptr;
      } else {
        // Anything else is the late response to a request that already timed out. Taking it as this request's
        // response would leave every following request one response behind, so drop it and keep waiting.
        ITP_LOGW(HEATPUMP_TAG, "Discarding unexpected %x packet while waiting for response to %x packet.",
                 pkt->get_packet_type(), current_request_ctx_->request.get_packet_type());
      }
    }
    // If we don't get one and haven't timed out, we'll keep waiting...
  } else if (!request_queue_.empty()) {
    // Otherwise if there's a request in the queue, pop and send.
    current_request_ctx_ = std::move(request_queue_.front());
    request_queue_.pop_front();
    if (requests_ahead_ && *requests_ahead_)
      --*requests_ahead_;

    // The heat pump only speaks when spoken to, so anything already waiting was meant for an earlier request.
    if (size_t discarded = discard_pending_bytes()) {
      ITP_LOGW(HEATPUMP_TAG, "Discarded %u stale byte(s) from heat pump before sending request.", (unsigned) discarded);
    }

    const auto &request = current_request_ctx_->request.raw_packet();
    write_raw_packet_(request);
    packet_sent_millis_ = itp_millis();
    if (request.get_packet_type() == static_cast<uint8_t>(PacketType::SET_REQUEST))
      invalidate_after_write_(request);
  }
}

void Heatpump::enqueue_request(std::unique_ptr<RequestContext> req) { request_queue_.push_back(std::move(req)); }

Task Heatpump::do_connect() {
  // Send connect packet
  std::unique_ptr<RequestContext> connect_req = std::make_unique<RequestContext>(ConnectRequestPacket::instance());
  std::optional<ConnectResponsePacket> connect_res =
      co_await RequestAwaiter<ConnectResponsePacket, Heatpump>(std::move(connect_req), *this);

  if (connect_res) {
    connected_ = true;  // Connected!
    sys_state_.set_connected(true);

    // Once we're connected, try once to discover
    std::unique_ptr<RequestContext> disc_req = std::make_unique<RequestContext>(CapabilitiesRequestPacket::instance());
    std::optional<CapabilitiesResponsePacket> disc_res =
        co_await RequestAwaiter<CapabilitiesResponsePacket, Heatpump>(std::move(disc_req), *this);

    if (disc_res) {
      ITP_LOGV(HEATPUMP_TAG, "Received %s", disc_res->to_string().c_str());
      sys_state_.cache_heatpump_packet(*disc_res);
    } else {
      ITP_LOGI(HEATPUMP_TAG, "Capability packets not supported.");
    }
  }
}

// Both controllers share this link. Invalidate at transmission, not enqueue or acknowledgement: an earlier
// in-flight read can still complete before the write, and the unit can apply a write even if its reply is lost.
void Heatpump::invalidate_after_write_(const RawPacket &request) {
  switch (static_cast<SetCommand>(request.get_command())) {
    case SetCommand::SETTINGS:
      sys_state_.invalidate_heatpump_cache<SettingsGetResponsePacket>();
      readbacks_ |= SETTINGS;
      break;
    case SetCommand::RUN_STATE:
      sys_state_.invalidate_heatpump_cache<RunStateGetResponsePacket>();
      readbacks_ |= RUN;
      break;
    case SetCommand::ZONE_STATE:
      if (zones_enabled_) {
        sys_state_.invalidate_heatpump_cache<ZoneGetResponsePacket>();
        readbacks_ |= ZONES;
      }
      break;
    default:
      break;  // In particular, remote temperature reports aren't settings changes.
  }
}

void Heatpump::schedule_updates_() {
  const uint32_t now = itp_millis();
  // Only a completed periodic batch starts a new interval. Early readbacks don't postpone it.
  if (periodic_update_ && !pending_polls_) {
    periodic_update_ = false;
    update_completed_millis_ = now;
  }
  if (!periodic_update_ && now - update_completed_millis_ > update_interval_ms_) {
    periodic_update_ = true;
    pending_polls_ = RUN | SETTINGS | STATUS | TEMP | ERRORS;
    if (zones_enabled_)
      pending_polls_ |= ZONES;
  }
  if (!pending_polls_ && !readbacks_)
    return;

  // Heatpump::loop can run before Thermostat::loop. Yield to incoming frames and queued work, but
  // reserve a slot after 350 ms so a truncated frame or a continuous stream can't starve polling.
  if (!requests_ahead_ && (!request_queue_.empty() || (thermostat_ && thermostat_->input_pending()))) {
    if (!poll_wait_since_)
      poll_wait_since_ = now;
    if (now - *poll_wait_since_ < 350)
      return;
    requests_ahead_ = request_queue_.size();
  }
  if (requests_ahead_ && *requests_ahead_)
    return;
  requests_ahead_.reset();
  poll_wait_since_.reset();

  // Decide what to read only when the slot opens. An earlier thermostat GET can satisfy a poll,
  // a SET can invalidate one, and the unit's capabilities can change while we wait.
  if (runstate_misses_ >= 5) {
    pending_polls_ &= ~RUN;
    readbacks_ &= ~RUN;
  }
  if (!zones_enabled_) {
    pending_polls_ &= ~ZONES;
    readbacks_ &= ~ZONES;
  }

  // Allow one priority readback between periodic reads, without restarting the batch on every write.
  if (!readback_last_ && readbacks_ && poll_readback_()) {
    readback_last_ = pending_polls_ != 0;
  } else {
    readback_last_ = false;
    if (!poll_next_(pending_polls_) && readbacks_)
      poll_readback_();
  }
}

bool Heatpump::poll_readback_() {
  // Finish the previous set before taking new writes, so repeated settings changes can't starve zones.
  if (readback_batch_ && poll_next_(readback_batch_ & readbacks_))
    return true;
  readback_batch_ = readbacks_;
  return readback_batch_ && poll_next_(readback_batch_);
}

bool Heatpump::poll_next_(uint8_t due) {
  // Keep status and zones at the original window; neither is reliably read by a thermostat.
  return poll_if_due_<RunStateGetResponsePacket>(due & RUN, 15000, GetRequestPacket::get_runstate_instance) ||
         poll_if_due_<SettingsGetResponsePacket>(due & SETTINGS, 10000, GetRequestPacket::get_settings_instance) ||
         poll_if_due_<StatusGetResponsePacket>(due & STATUS, 3000, GetRequestPacket::get_status_instance) ||
         poll_if_due_<CurrentTempGetResponsePacket>(due & TEMP, 15000, GetRequestPacket::get_current_temp_instance) ||
         poll_if_due_<ErrorStateGetResponsePacket>(due & ERRORS, 30000, GetRequestPacket::get_error_info_instance) ||
         poll_if_due_<ZoneGetResponsePacket>(due & ZONES, 3000, GetRequestPacket::get_zone_instance);
}

template<class Response>
bool Heatpump::poll_if_due_(uint8_t poll, uint32_t max_age_ms, GetRequestPacket &(*request)()) {
  if (!poll)
    return false;
  pending_polls_ &= ~poll;
  readbacks_ &= ~poll;
  readback_batch_ &= ~poll;
  // With no thermostat, keep the existing cache window for all polls.
  if (auto cached = sys_state_.check_heatpump_cache<Response>(thermostat_ ? max_age_ms : 3000)) {
    ITP_LOGV(HEATPUMP_TAG, "Cache hit %s", cached->to_string().c_str());
    return false;
  }
  hp_task_ = poll_<Response>(request());
  // The awaiter appends to the FIFO. Any other entries arrived after we reserved this slot.
  if (request_queue_.size() > 1) {
    request_queue_.push_front(std::move(request_queue_.back()));
    request_queue_.pop_back();
  }
  return true;
}

template<class Response> Task Heatpump::poll_(GetRequestPacket &request) {
  auto req = std::make_unique<RequestContext>(request);
  auto response = co_await RequestAwaiter<Response, Heatpump>(std::move(req), *this);
  if constexpr (std::is_same_v<Response, RunStateGetResponsePacket>) {
    if (response) {
      runstate_misses_ = 0;
    } else if (++runstate_misses_ < 5) {
      ITP_LOGW(HEATPUMP_TAG, "RunState Packet not received! (Attempt %i of 5)", runstate_misses_);
    } else {
      ITP_LOGI(HEATPUMP_TAG, "RunState Packet not received in (5) attempts; probably not supported by heat pump.");
    }
  } else if (!response) {
    if constexpr (std::is_same_v<Response, ZoneGetResponsePacket>) {
      ITP_LOGI(HEATPUMP_TAG, "Zone info packet not received (may not be supported).");
    } else {
      ITP_LOGW(HEATPUMP_TAG, "No response to GET %02X", request.raw_packet().get_command());
    }
  }
  if (response) {
    ITP_LOGV(HEATPUMP_TAG, "Received %s", response->to_string().c_str());
    sys_state_.cache_heatpump_packet(*response);
  }
}

void Heatpump::write_raw_packet_(const RawPacket &packet_to_send) const {
  byte_provider_.write_array(packet_to_send.get_bytes(), packet_to_send.get_length());
}

bool Heatpump::check_command_queue_() {
  // Clear finished tasks
  std::erase_if(command_tasks_, [](const Task &t) { return !t.is_running(); });
  return command_tasks_.size() < MAX_INFLIGHT_COMMANDS;
}

bool Heatpump::send_command(ClimateCommand cmd) {
  if (check_command_queue_()) {
    command_tasks_.push_back(cmd.send(*this));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    return false;
  }
}

bool Heatpump::reset_filter() {
  if (check_command_queue_()) {
    SetRunStatePacket set_packet = SetRunStatePacket();
    set_packet.set_filter_reset(true);
    command_tasks_.push_back(enqueue_packet<SetResponsePacket>(set_packet));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    return false;
  }
}

bool Heatpump::set_remote_temperature(float degC) {
  if (check_command_queue_()) {
    RemoteTemperatureSetRequestPacket set_packet = RemoteTemperatureSetRequestPacket();
    set_packet.set_remote_temperature(degC);
    command_tasks_.push_back(enqueue_packet<SetResponsePacket>(set_packet));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    return false;
  }
}

bool Heatpump::use_internal_temperature() {
  if (check_command_queue_()) {
    RemoteTemperatureSetRequestPacket set_packet = RemoteTemperatureSetRequestPacket();
    set_packet.set_use_internal_temperature(true);
    command_tasks_.push_back(enqueue_packet<SetResponsePacket>(set_packet));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    return false;
  }
}

bool Heatpump::set_zone_active(uint8_t zone, bool active) {
  if (check_command_queue_()) {
    ZoneSetRequestPacket set_packet = ZoneSetRequestPacket();
    set_packet.set_zone_active(zone, active);
    command_tasks_.push_back(enqueue_packet<SetResponsePacket>(set_packet));
    return true;
  } else {
    ITP_LOGW(HEATPUMP_TAG, "Command task queue full!");
    return false;
  }
}

}  // namespace itp_packet