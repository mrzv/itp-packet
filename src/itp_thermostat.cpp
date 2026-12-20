#include "itp_thermostat.h"

namespace itp_packet {

// Sent when there is no real time and the MHK has none of its own: 2024-01-01 00:00:00
static const tm FALLBACK_CLOCK_PLACEHOLDER = {.tm_mday = 1, .tm_mon = 0, .tm_year = 124};

Thermostat::Thermostat(ITPByteProvider *byte_provider, Heatpump *connected_heatpump, ITPSystemState *sys_state)
    : ITPPacketReader(byte_provider, "Thermostat"), connected_heatpump_{*connected_heatpump}, sys_state_{*sys_state} {}

void Thermostat::loop() {
  if (in_flight_request_.is_running())
    return;

  if (std::optional<RawPacket> rp = check_for_packet()) {
    in_flight_request_ = handle_thermostat_request(rp.value());
  }
}

Task Thermostat::handle_thermostat_request(RawPacket &raw_request_packet) {
  // If temperature correction is on, adjust temperatures
  if (mhk_fahrenheit_correction_) {
    raw_request_packet = adjust_mhk_temperature(raw_request_packet);
  }

  // Let the wall use the last reading while the adapter polls for a fresher one.
  constexpr uint32_t WALL_MAX_AGE_MS = 10000;
  switch (static_cast<PacketType>(raw_request_packet.get_packet_type())) {
    case PacketType::CONNECT_REQUEST:
      return send_to_heatpump<ConnectRequestPacket, ConnectResponsePacket>(raw_request_packet);
    case PacketType::IDENTIFY_REQUEST:
      return send_to_heatpump<IdentifyCDRequestPacket, IdentifyCDResponsePacket>(raw_request_packet);
    case PacketType::GET_REQUEST:
      switch (static_cast<GetCommand>(raw_request_packet.get_command())) {
        case GetCommand::SETTINGS:
          if (auto cached = sys_state_.check_heatpump_cache<SettingsGetResponsePacket>(WALL_MAX_AGE_MS)) {
            if (enhanced_mhk_ && auto_mode_)
              cached->set_mode(SettingsSetRequestPacket::MODE_BYTE_AUTO);
            return send_immediately(*cached);
          }
          // If enhanced_mhk_ && auto_mode_ , we need to tell the MHK2 that we're in "auto" mode, despite the actual
          // mode
          if (enhanced_mhk_ && auto_mode_) {
            return send_to_heatpump<GetRequestPacket, SettingsGetResponsePacket>(
                raw_request_packet, [this](SettingsGetResponsePacket &response_pkt) {
                  response_pkt.set_mode(SettingsSetRequestPacket::MODE_BYTE_AUTO);
                });
          }
          return send_to_heatpump<GetRequestPacket, SettingsGetResponsePacket>(raw_request_packet);
        case GetCommand::CURRENT_TEMP:
          if (auto cached = sys_state_.check_heatpump_cache<CurrentTempGetResponsePacket>(WALL_MAX_AGE_MS))
            return send_immediately(*cached);
          return send_to_heatpump<GetRequestPacket, CurrentTempGetResponsePacket>(raw_request_packet);
        case GetCommand::ERROR_INFO:
          if (auto cached = sys_state_.check_heatpump_cache<ErrorStateGetResponsePacket>(WALL_MAX_AGE_MS))
            return send_immediately(*cached);
          return send_to_heatpump<GetRequestPacket, ErrorStateGetResponsePacket>(raw_request_packet);
        case GetCommand::RUN_STATE:
          if (auto cached = sys_state_.check_heatpump_cache<RunStateGetResponsePacket>(WALL_MAX_AGE_MS))
            return send_immediately(*cached);
          return send_to_heatpump<GetRequestPacket, RunStateGetResponsePacket>(raw_request_packet);
        case GetCommand::STATUS:
          if (auto cached = sys_state_.check_heatpump_cache<StatusGetResponsePacket>(WALL_MAX_AGE_MS))
            return send_immediately(*cached);
          return send_to_heatpump<GetRequestPacket, StatusGetResponsePacket>(raw_request_packet);
        case GetCommand::FUNCTIONS_1:
          if (auto cached = sys_state_.check_heatpump_cache<Functions1GetResponsePacket>(WALL_MAX_AGE_MS))
            return send_immediately(*cached);
          return send_to_heatpump<GetRequestPacket, Functions1GetResponsePacket>(raw_request_packet);
        case GetCommand::FUNCTIONS_2:
          if (auto cached = sys_state_.check_heatpump_cache<Functions2GetResponsePacket>(WALL_MAX_AGE_MS))
            return send_immediately(*cached);
          return send_to_heatpump<GetRequestPacket, Functions2GetResponsePacket>(raw_request_packet);
        case GetCommand::ZONE_STATE:
          if (auto cached = sys_state_.check_heatpump_cache<ZoneGetResponsePacket>(WALL_MAX_AGE_MS))
            return send_immediately(*cached);
          return send_to_heatpump<GetRequestPacket, ZoneGetResponsePacket>(raw_request_packet);
        case GetCommand::THERMOSTAT_STATE_DOWNLOAD:
          if (enhanced_mhk_) {
            return send_immediately(get_state_download_response());
          } else {
            return send_to_heatpump<GetRequestPacket, ThermostatStateDownloadResponsePacket>(raw_request_packet);
          }
        case GetCommand::THERMOSTAT_GET_AB:
          if (enhanced_mhk_) {
            return send_immediately(ThermostatABGetResponsePacket());
          } else {
            return send_to_heatpump<GetRequestPacket, ThermostatABGetResponsePacket>(raw_request_packet);
          }
        default:
          // Unknown GET_REQUEST goes to default
          goto unknown_packet;
      }
    case PacketType::SET_REQUEST:
      switch (static_cast<SetCommand>(raw_request_packet.get_command())) {
        case SetCommand::REMOTE_TEMPERATURE:
          if (intercept_remote_temp_) {
            // If we're intercepting, cache in incoming packet (to notify MITP for temperature recording)
            sys_state_.cache_thermostat_packet(RemoteTemperatureSetRequestPacket(std::move(raw_request_packet)), true);
            // And immediately return a response without contacting heatpump
            return send_immediately(SetResponsePacket());
          } else {
            return forward_set<RemoteTemperatureSetRequestPacket>(raw_request_packet);
          }
        case SetCommand::SETTINGS:
          if (enhanced_mhk_) {
            raw_request_packet = keep_adapter_setpoint(raw_request_packet);
          }
          // Send to cache for ThermostatCommandReceivedSensor
          sys_state_.cache_thermostat_packet(SettingsSetRequestPacket(std::move(raw_request_packet)), true);
          return forward_set<SettingsSetRequestPacket>(raw_request_packet);
        case SetCommand::THERMOSTAT_SENSOR_STATUS:
          if (enhanced_mhk_) {
            // No processing to be done here, it's just forwarded to sensors
            sys_state_.cache_thermostat_packet(ThermostatSensorStatusPacket(std::move(raw_request_packet)), true);
            return send_immediately(SetResponsePacket());
          } else {
            return forward_set<ThermostatSensorStatusPacket>(raw_request_packet);
          }
        case SetCommand::THERMOSTAT_HELLO:
          // TODO: Log this info?
          if (enhanced_mhk_) {
            // The MHK has (re)connected, perhaps after losing its clock: take the fallback clock from it again
            fallback_clock_set_ = false;
            fallback_clock_awaited_ = false;
            sys_state_.cache_thermostat_packet(ThermostatHelloPacket(std::move(raw_request_packet)), true);
            return send_immediately(SetResponsePacket());
          } else {
            return forward_set<ThermostatHelloPacket>(raw_request_packet);
          }

        case SetCommand::THERMOSTAT_STATE_UPLOAD:
          if (enhanced_mhk_) {
            handle_state_upload(raw_request_packet);
            return send_immediately(SetResponsePacket());
          } else {
            return forward_set<ThermostatStateUploadPacket>(raw_request_packet);
          }
        case SetCommand::ZONE_STATE:
          return forward_set<ZoneSetRequestPacket>(raw_request_packet);
        case SetCommand::THERMOSTAT_SET_AA:
          if (enhanced_mhk_) {
            return send_immediately(SetResponsePacket());
          } else {
            return forward_set<ThermostatAASetRequestPacket>(raw_request_packet);
          }
        default:
          return forward_set<Packet>(raw_request_packet);
      }

    default:
    unknown_packet:
      ITP_LOGI(THERMOSTAT_TAG, "Unexpected thermostat packet type %02X/%02X", raw_request_packet.get_packet_type(),
               raw_request_packet.get_command());
      return send_to_heatpump<Packet, UnknownPacket>(raw_request_packet);
  };
}

Task Thermostat::send_immediately(Packet packet) {
  if (mhk_fahrenheit_correction_ && packet.get_packet_type() == static_cast<uint8_t>(PacketType::GET_RESPONSE)) {
    write_raw_packet_(adjust_mhk_temperature(packet.raw_packet()));
  } else {
    write_raw_packet_(packet.raw_packet());
  }
  co_return;
}

void Thermostat::write_raw_packet_(const RawPacket &packet_to_send) const {
  // Don't let the thermostat mistake this reply for the answer to its next request.
  if (byte_provider_.available()) {
    ITP_LOGD(THERMOSTAT_TAG, "Skipping thermostat reply %02X/%02X: incoming data", packet_to_send.get_packet_type(),
             packet_to_send.get_command());
    return;
  }
  byte_provider_.write_array(packet_to_send.get_bytes(), packet_to_send.get_length());
}

// Compare with a complete padded request so neither parameters nor a different header are stripped.
void Thermostat::compact_get_(RawPacket &request) {
  const uint8_t command = request.get_command();
  switch (static_cast<GetCommand>(command)) {
    case GetCommand::SETTINGS:
    case GetCommand::CURRENT_TEMP:
    case GetCommand::ERROR_INFO:
    case GetCommand::RUN_STATE:
      if (request == RawPacket(PacketType::GET_REQUEST, 16).set_payload_byte(0, command)) {
        // Use the same one-byte payload as our polls, saving 15 bytes (~69 ms at 2400 baud, 8E1).
        request = RawPacket(PacketType::GET_REQUEST, 1);
        request.set_payload_byte(0, command);
      }
      break;
    default:
      break;
  }
}

RawPacket Thermostat::adjust_mhk_temperature(RawPacket &raw_pkt) {
  // Set Remote
  if (raw_pkt.get_packet_type() == static_cast<uint8_t>(PacketType::SET_REQUEST) &&
      raw_pkt.get_command() == static_cast<uint8_t>(SetCommand::REMOTE_TEMPERATURE)) {
    RemoteTemperatureSetRequestPacket temp_pkt = RemoteTemperatureSetRequestPacket(std::move(raw_pkt));
    if (temp_pkt.get_use_internal_temperature()) {
      // No temperature in this request, and setting one would turn it into a room temperature
      return temp_pkt.raw_packet();
    }
    ITP_LOGV(THERMOSTAT_TAG, "Adjusting MHK temp from %f", temp_pkt.get_remote_temperature());
    temp_pkt.set_remote_temperature(mhk_temp_to_actual(temp_pkt.get_remote_temperature()));
    ITP_LOGV(THERMOSTAT_TAG, "Adjusted MHK temp to %f", temp_pkt.get_remote_temperature());
    return temp_pkt.raw_packet();
  }
  // Set Target
  else if (raw_pkt.get_packet_type() == static_cast<uint8_t>(PacketType::SET_REQUEST) &&
           raw_pkt.get_command() == static_cast<uint8_t>(SetCommand::SETTINGS)) {
    SettingsSetRequestPacket temp_pkt = SettingsSetRequestPacket(std::move(raw_pkt));
    if (!(temp_pkt.get_flags() & 0x04)) {
      // No target temperature in this request (e.g. only the fan), and setting one would add it
      return temp_pkt.raw_packet();
    }
    ITP_LOGV(THERMOSTAT_TAG, "Adjusting MHK temp from %f", temp_pkt.get_target_temp());
    temp_pkt.set_target_temperature(mhk_temp_to_actual(temp_pkt.get_target_temp()));
    ITP_LOGV(THERMOSTAT_TAG, "Adjusted MHK temp to %f", temp_pkt.get_target_temp());
    return temp_pkt.raw_packet();
  }
  // Get Current
  else if (raw_pkt.get_packet_type() == static_cast<uint8_t>(PacketType::GET_RESPONSE) &&
           raw_pkt.get_command() == static_cast<uint8_t>(GetCommand::CURRENT_TEMP)) {
    CurrentTempGetResponsePacket temp_pkt = CurrentTempGetResponsePacket(std::move(raw_pkt));
    ITP_LOGV(THERMOSTAT_TAG, "Adjusting MHK temp from %f", temp_pkt.get_current_temp());
    temp_pkt.set_current_temperature(mhk_temp_from_actual(temp_pkt.get_current_temp()));
    ITP_LOGV(THERMOSTAT_TAG, "Adjusted MHK temp to %f", temp_pkt.get_current_temp());
    return temp_pkt.raw_packet();
  }
  // Get Target
  else if (raw_pkt.get_packet_type() == static_cast<uint8_t>(PacketType::GET_RESPONSE) &&
           raw_pkt.get_command() == static_cast<uint8_t>(GetCommand::SETTINGS)) {
    SettingsGetResponsePacket temp_pkt = SettingsGetResponsePacket(std::move(raw_pkt));
    ITP_LOGV(THERMOSTAT_TAG, "Adjusting MHK temp from %f", temp_pkt.get_target_temp());
    temp_pkt.set_target_temperature(mhk_temp_from_actual(temp_pkt.get_target_temp()));
    ITP_LOGV(THERMOSTAT_TAG, "Adjusted MHK temp to %f", temp_pkt.get_target_temp());
    return temp_pkt.raw_packet();
  } else {
    return raw_pkt;
  }
}

RawPacket Thermostat::keep_adapter_setpoint(RawPacket &raw_pkt) {
  SettingsSetRequestPacket settings_pkt = SettingsSetRequestPacket(std::move(raw_pkt));
  if (settings_pkt.get_flags() & 0x04) {  // target temperature is set
    const float requested = settings_pkt.get_target_temp();
    const float resolved = mhk_resolve_target_temp(requested, mhk_state_, heat_setpoint_, cooldry_setpoint_);
    if (resolved != requested) {
      ITP_LOGD(THERMOSTAT_TAG, "MHK has not adopted the new setpoint yet, sending %f instead of %f", resolved,
               requested);
      settings_pkt.set_target_temperature(resolved);
    }
  }
  return settings_pkt.raw_packet();
}

void Thermostat::handle_state_upload(RawPacket &raw_pkt) {
  auto packet = ThermostatStateUploadPacket(std::move(raw_pkt));
  if (packet.reports_clock() && !fallback_clock_set_) {
    // Start the fallback clock from the MHK's own, or from a placeholder if it has none
    start_fallback_clock_(packet.reports_unset_clock() ? FALLBACK_CLOCK_PLACEHOLDER
                                                       : packet.get_thermostat_timestamp());
  }
  if (packet.get_flags() & 0x04) {
    auto_mode_ = packet.get_auto_mode();
  }
  if (packet.get_flags() & 0x08) {
    heat_setpoint_ =
        mhk_fahrenheit_correction_ ? mhk_temp_to_actual(packet.get_heat_setpoint()) : packet.get_heat_setpoint();
    mhk_state_.heat_setpoint = heat_setpoint_;
    if (mhk_fahrenheit_correction_) {
      ITP_LOGD(THERMOSTAT_TAG, "handle_state_upload Fahrenheit Conversion %f -> %f", packet.get_heat_setpoint(),
               mhk_temp_to_actual(packet.get_heat_setpoint()));
    }
  }
  if (packet.get_flags() & 0x10) {
    cooldry_setpoint_ =
        mhk_fahrenheit_correction_ ? mhk_temp_to_actual(packet.get_cool_setpoint()) : packet.get_cool_setpoint();
    mhk_state_.cool_setpoint = cooldry_setpoint_;
    if (mhk_fahrenheit_correction_) {
      ITP_LOGD(THERMOSTAT_TAG, "handle_state_upload Fahrenheit Conversion %f -> %f", packet.get_cool_setpoint(),
               mhk_temp_to_actual(packet.get_cool_setpoint()));
    }
  }

  sys_state_.cache_thermostat_packet(packet);  // Don't always notify to reduce repeated timestamp processing
}

void Thermostat::start_fallback_clock_(const tm &from) {
  fallback_clock_ = from;
  fallback_clock_millis_ = itp_millis();
  fallback_clock_set_ = true;
}

// Moves the fallback clock on to now and returns it.
tm Thermostat::fallback_clock_now_() {
  static const uint8_t DAYS_IN_MONTH[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  const uint32_t now = itp_millis();
  const uint32_t elapsed_s = (now - fallback_clock_millis_) / 1000;
  fallback_clock_millis_ += elapsed_s * 1000;  // Keep the remainder for next time

  tm &t = fallback_clock_;
  uint32_t seconds = t.tm_hour * 3600 + t.tm_min * 60 + t.tm_sec + elapsed_s;
  for (; seconds >= 86400; seconds -= 86400) {
    const int year = t.tm_year + 1900;
    const bool leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
    if (++t.tm_mday > DAYS_IN_MONTH[t.tm_mon] + (t.tm_mon == 1 && leap ? 1 : 0)) {
      t.tm_mday = 1;
      if (++t.tm_mon > 11) {
        t.tm_mon = 0;
        t.tm_year++;
      }
    }
  }
  t.tm_hour = seconds / 3600;
  t.tm_min = seconds / 60 % 60;
  t.tm_sec = seconds % 60;
  return t;
}

ThermostatStateDownloadResponsePacket Thermostat::get_state_download_response() {
  ThermostatStateDownloadResponsePacket response = ThermostatStateDownloadResponsePacket();

  if (get_timestruct_) {
    response = response.set_timestamp(get_timestruct_());
  } else {
    // No real time to give, but the MHK shows WAIT while it is sent none. Its own clock is the one to send, and
    // it has not reported that yet when it asks for its first downloads, so those go out without a time.
    if (!fallback_clock_set_) {
      if (!fallback_clock_awaited_) {
        fallback_clock_awaited_ = true;
        fallback_clock_awaited_millis_ = itp_millis();
      } else if (itp_millis() - fallback_clock_awaited_millis_ >= FALLBACK_CLOCK_TIMEOUT_MS) {
        ITP_LOGW(THERMOSTAT_TAG, "The MHK has not reported its clock, sending a placeholder time");
        start_fallback_clock_(FALLBACK_CLOCK_PLACEHOLDER);
      }
    }
    if (fallback_clock_set_) {
      ITP_LOGD(THERMOSTAT_TAG, "No time source, sending the fallback clock");
      response = response.set_timestamp(fallback_clock_now_());
    }
  }

  response.set_auto_mode(auto_mode_);
  response.set_cool_setpoint(mhk_fahrenheit_correction_ ? mhk_temp_from_actual(cooldry_setpoint_) : cooldry_setpoint_);
  if (mhk_fahrenheit_correction_) {
    ITP_LOGD(THERMOSTAT_TAG, "get_state_download_response Fahrenheit Conversion %f -> %f", cooldry_setpoint_,
             mhk_temp_from_actual(cooldry_setpoint_));
  }
  response.set_heat_setpoint(mhk_fahrenheit_correction_ ? mhk_temp_from_actual(heat_setpoint_) : heat_setpoint_);
  if (mhk_fahrenheit_correction_) {
    ITP_LOGD(THERMOSTAT_TAG, "get_state_download_response Fahrenheit Conversion %f -> %f", heat_setpoint_,
             mhk_temp_from_actual(heat_setpoint_));
  }

  ITP_LOGD(THERMOSTAT_TAG, "Sending %s", response.to_string().c_str());

  return response;
}

}  // namespace itp_packet