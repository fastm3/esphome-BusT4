#include "cover.h"
#include "../sensor/sensor.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"
#include <cmath>
#include <string>
#include <algorithm>
#include <cctype>

namespace esphome::bus_t4 {

static const char *TAG = "bus_t4.cover";

cover::CoverTraits BusT4Cover::get_traits() {
  auto traits = cover::CoverTraits();
  traits.set_is_assumed_state(false);  // We track actual state now
  traits.set_supports_position(true);
  traits.set_supports_tilt(false);
  traits.set_supports_toggle(false);
  traits.set_supports_stop(true);
  return traits;
}

void BusT4Cover::setup() {
  // Initialize with unknown position
  this->position = cover::COVER_OPEN;
  this->current_operation = cover::COVER_OPERATION_IDLE;

  // Load learned durations from flash
  load_learned_durations();

  if (address_pinned_) {
    ESP_LOGI(TAG, "Control unit pinned to 0x%02X.%02X, skipping discovery",
             target_address_.address, target_address_.endpoint);
    controller_found_ = true;
    init_step_ = 1;
  }
}

void BusT4Cover::loop() {
  uint32_t now = millis();

  // Initialization state machine with exponential backoff
  // Step 0 (discovery) uses longer intervals to avoid flooding the bus
  // Other steps use shorter intervals since we're talking to a known device
  if (!init_ok_) {
    uint32_t retry_interval = (init_step_ == 0) ? get_discovery_interval() : 500;
    if (now - last_init_attempt_ > retry_interval) {
      last_init_attempt_ = now;
      init_device();
    }
  }

  // Periodic status refresh every 15 seconds
  // This helps recover from missed packets and keeps state in sync
  if (init_ok_ && (now - last_status_refresh_ > 15000)) {
    last_status_refresh_ = now;

    // If idle, request current status
    if (current_operation == cover::COVER_OPERATION_IDLE) {
      ESP_LOGV(TAG, "Periodic status refresh");
      request_status();
      // Ask for the position even before the encoder has been seen. Gating this on
      // has_encoder_ made a single missed reply at boot disable encoder tracking until the
      // next manoeuvre, because nothing else would ever ask for the position again - the
      // cover then stayed on time-based estimation for days.
      if (!is_robus_) {
        request_position();
      }
    }
  }

  // Time-based position tracking during movement
  if (movement_start_time_ > 0 && current_operation != cover::COVER_OPERATION_IDLE) {
    uint32_t elapsed = now - movement_start_time_;
    float new_position = position_at_start_;

    if (current_operation == cover::COVER_OPERATION_OPENING) {
      // Opening: position increases from start position toward 1.0
      float travel = (float)elapsed / (float)open_duration_;
      new_position = position_at_start_ + travel;
      if (new_position > 1.0f) new_position = 1.0f;
    } else if (current_operation == cover::COVER_OPERATION_CLOSING) {
      // Closing: position decreases from start position toward 0.0
      float travel = (float)elapsed / (float)close_duration_;
      new_position = position_at_start_ - travel;
      if (new_position < 0.0f) new_position = 0.0f;
    }

    // Only use time-based position if we don't have recent encoder data
    // Encoder data is more accurate, so prioritize it when available
    bool use_time_based = true;
    if (has_encoder_ && (now - last_encoder_update_ < 2000)) {
      // We have recent encoder data, don't override with time-based estimate
      use_time_based = false;
    }

    if (use_time_based) {
      this->position = new_position;
    }

    // Rate-limit position publishing
    if (now - last_position_publish_ >= position_report_interval_) {
      last_position_publish_ = now;
      publish_state_if_changed();
    }

    // Leaves at the stop in the travel direction: the end-of-travel event is due now.
    const bool at_stop = (current_operation == cover::COVER_OPERATION_OPENING && this->position >= 0.995f) ||
                         (current_operation == cover::COVER_OPERATION_CLOSING && this->position <= 0.005f);
    if (!at_stop) {
      at_stop_since_ = 0;
    } else if (at_stop_since_ == 0) {
      at_stop_since_ = now;
    }

    // Poll encoder position during movement (for devices that support it)
    // Robus devices don't support position queries during movement. Not once the leaves are
    // at the stop: that is exactly when the control unit sends its end-of-travel event, and a
    // request on the wire at that instant can collide with it (the bus has no arbitration).
    if (!is_robus_ && init_ok_ && !at_stop) {
      if (now - last_position_update_ >= position_report_interval_) {
        last_position_update_ = now;
        request_position();
      }
    }

    // A lost end-of-travel event left the cover "opening" until the next event (seen once:
    // 57 s at 100 %, with a frame discarded at that moment). Ask for the status when the
    // manoeuvre overruns its learned duration, or the leaves have sat at the stop for a while.
    const uint32_t expected =
        (current_operation == cover::COVER_OPERATION_OPENING ? open_duration_ : close_duration_) + MOVEMENT_OVERRUN_MS;
    const bool overdue = elapsed > expected;
    const bool stuck_at_stop = at_stop_since_ != 0 && now - at_stop_since_ >= AT_STOP_GRACE_MS;
    if (init_ok_ && (overdue || stuck_at_stop) && now - last_recovery_request_ >= STATUS_RECOVERY_INTERVAL_MS) {
      last_recovery_request_ = now;
      ESP_LOGD(TAG, "No end-of-travel event yet (%s, %lu ms into the manoeuvre), asking for the status",
               overdue ? "overdue" : "at the stop", (unsigned long) elapsed);
      request_status();
    }

    // Check if we've reached target position (always check, don't rate-limit)
    if (target_position_ >= 0.0f) {
      bool target_reached = false;
      if (current_operation == cover::COVER_OPERATION_OPENING && this->position >= target_position_) {
        target_reached = true;
      } else if (current_operation == cover::COVER_OPERATION_CLOSING && this->position <= target_position_) {
        target_reached = true;
      }

      if (target_reached) {
        ESP_LOGI(TAG, "Target position %.0f%% reached, stopping", target_position_ * 100);
        send_cmd(CMD_STOP);
        target_position_ = -1.0f;
      }
    }
  }
}

void BusT4Cover::dump_config() {
  LOG_COVER("", "Bus T4 Cover", this);
  ESP_LOGCONFIG(TAG, "  Initialized: %s", init_ok_ ? "Yes" : "No");
  const char *address_note = address_pinned_      ? " (pinned)"
                             : controller_found_  ? ""
                                                  : " (not discovered yet)";
  ESP_LOGCONFIG(TAG, "  Controller address: 0x%02X.%02X%s",
                target_address_.address, target_address_.endpoint, address_note);
  ESP_LOGCONFIG(TAG, "  Auto-learn timing: %s", auto_learn_timing_ ? "Yes" : "No");
  ESP_LOGCONFIG(TAG, "  Open duration: %.1fs", open_duration_ / 1000.0f);
  ESP_LOGCONFIG(TAG, "  Close duration: %.1fs", close_duration_ / 1000.0f);
  if (init_ok_) {
    const char *type_str = "Unknown";
    switch (motor_type_) {
      case MOTOR_SLIDING: type_str = "Sliding"; break;
      case MOTOR_SECTIONAL: type_str = "Sectional"; break;
      case MOTOR_SWING: type_str = "Swing"; break;
      case MOTOR_BARRIER: type_str = "Barrier"; break;
      case MOTOR_UPANDOVER: type_str = "Up-and-over"; break;
    }
    ESP_LOGCONFIG(TAG, "  Motor type: %s", type_str);
    const char *range_note = pos_max_from_cu_ ? ""
                             : pos_max_learned_ ? " (open position learned at full open)"
                                                : " (open position not reported)";
    ESP_LOGCONFIG(TAG, "  Position range: %d - %d%s", pos_min_, pos_max_, range_note);
    if (encoder_max_ > 0) {
      ESP_LOGCONFIG(TAG, "  Encoder max: %d", encoder_max_);
    }

    // Device identification
    if (!manufacturer_.empty()) {
      ESP_LOGCONFIG(TAG, "  Manufacturer: %s", manufacturer_.c_str());
    }
    if (!product_name_.empty()) {
      ESP_LOGCONFIG(TAG, "  Product: %s", product_name_.c_str());
    }
    if (!firmware_version_.empty()) {
      ESP_LOGCONFIG(TAG, "  Firmware: %s", firmware_version_.c_str());
    }

    // Device-specific modes
    if (is_walky_) {
      ESP_LOGCONFIG(TAG, "  Mode: Walky (1-byte position)");
    }
    if (is_robus_) {
      ESP_LOGCONFIG(TAG, "  Mode: Robus (no position query during movement)");
    }
    if (is_mc824h_) {
      ESP_LOGCONFIG(TAG, "  Mode: MC824H (per-motor parameters use a motor argument)");
    }

    // Position tracking mode
    if (force_estimated_position_) {
      ESP_LOGCONFIG(TAG, "  Position source: Time-based estimation (encoder ignored)");
    } else if (has_encoder_) {
      ESP_LOGCONFIG(TAG, "  Position source: Encoder (primary)");
    } else {
      ESP_LOGCONFIG(TAG, "  Position source: Time-based estimation");
    }

    // OXI receiver info
    if (has_oxi_) {
      ESP_LOGCONFIG(TAG, "  OXI Address: 0x%02X.%02X", oxi_address_.address, oxi_address_.endpoint);
      if (!oxi_product_.empty()) {
        ESP_LOGCONFIG(TAG, "  OXI Product: %s", oxi_product_.c_str());
      }
      if (!oxi_firmware_.empty()) {
        ESP_LOGCONFIG(TAG, "  OXI Firmware: %s", oxi_firmware_.c_str());
      }
    }
  }
}

void BusT4Cover::control(const cover::CoverCall &call) {
  if (call.get_stop()) {
    ESP_LOGD(TAG, "Stopping cover");
    send_cmd(CMD_STOP);
    return;
  }

  if (call.get_position().has_value()) {
    float pos = *call.get_position();

    if (pos == cover::COVER_OPEN) {
      if (current_operation != cover::COVER_OPERATION_OPENING) {
        ESP_LOGD(TAG, "Opening cover");
        send_cmd(CMD_OPEN);
      }
    } else if (pos == cover::COVER_CLOSED) {
      if (current_operation != cover::COVER_OPERATION_CLOSING) {
        ESP_LOGD(TAG, "Closing cover");
        send_cmd(CMD_CLOSE);
      }
    } else {
      // Partial position requested - calculate target encoder position
      // For now, we just open/close based on direction
      target_position_ = pos;
      if (pos > this->position) {
        if (current_operation != cover::COVER_OPERATION_OPENING) {
          ESP_LOGD(TAG, "Opening cover to %.0f%%", pos * 100);
          send_cmd(CMD_OPEN);
        }
      } else {
        if (current_operation != cover::COVER_OPERATION_CLOSING) {
          ESP_LOGD(TAG, "Closing cover to %.0f%%", pos * 100);
          send_cmd(CMD_CLOSE);
        }
      }
    }
  }
}

void BusT4Cover::on_packet(const T4Packet &packet) {
  // Check if this is an OXI receiver packet (remote control)
  // These packets have target FOR_OXI (0x0A) in byte 9
  if (packet.size >= 14 && packet.data[9] == FOR_OXI) {
    parse_oxi_packet(packet);
    return;
  }

  // During initialization, accept packets from any source (for device discovery)
  // After init, only process packets from our target controller
  if (init_ok_ && packet.header.from != target_address_) {
    return;
  }

  ESP_LOGV(TAG, "Received packet from 0x%02X.%02X, protocol=%d",
           packet.header.from.address, packet.header.from.endpoint, packet.header.protocol);

  if (packet.header.protocol == DEP) {
    parse_dep_packet(packet);
  } else if (packet.header.protocol == DMP) {
    parse_dmp_packet(packet);
  }
}

void BusT4Cover::parse_dep_packet(const T4Packet &packet) {
  // DEP packets contain command responses and status updates
  // Structure after header: [device] [command] [status/data...]
  // Data layout:
  //   data[7] = device
  //   data[8] = command
  //   data[9+] = payload

  if (packet.size < 10) return;

  uint8_t device = packet.message.device;
  uint8_t command = packet.message.command;

  ESP_LOGD(TAG, "DEP packet: device=0x%02X, command=0x%02X, size=%d", device, command, packet.size);
  ESP_LOGV(TAG, "DEP raw: %02X %02X %02X %02X %02X %02X",
           packet.data[7], packet.data[8], packet.data[9], packet.data[10],
           packet.data[11], packet.data[12]);

  // DEP payload starts at data[9]
  const uint8_t DEP_DATA_OFFSET = 9;

  // Check for RUN command responses (command byte may have 0x80 subtracted)
  if (command == RUN || command == (RUN - 0x80) || command == OP_STOP || command == OP_OPEN || command == OP_CLOSE) {
    uint8_t status = packet.data[DEP_DATA_OFFSET];
    this->state_ = status;

    // State event (command 0x02): 04 02 <state> <cause> 00 00 [<fault> 00] (spec 3.4).
    // The spec shows the short 6-byte form with a zero cause, but the MC824H sends the cause
    // in it too: 04 02 06 19 00 00 when an order arrives over the bus (25 = bus command),
    // 04 02 06 01 00 00 for a remote (1 = radio). The events that follow (opening, open, ...)
    // carry cause 0, so only a non-zero cause replaces the last one. The fault code is only in
    // the long form.
    if (command == (RUN - 0x80) && packet.size >= 12) {
      const uint8_t cause = packet.data[DEP_DATA_OFFSET + 1];
      if (cause != 0) {
        this->last_cause_ = cause;
        ESP_LOGI(TAG, "State %s, cause: %s (%u)", state_name(status), cause_name(cause), (unsigned) cause);
      }
      if (packet.size >= 16) {
        this->last_result_ = packet.data[DEP_DATA_OFFSET + 4];
      }
    }

    ESP_LOGD(TAG, "RUN/Command response: status=0x%02X", status);

    // Parse operation status
    switch (status) {
      case STA_OPENING:
      case STA_OPENING_ALT:  // Alternate code used by Road 400 and others
        ESP_LOGI(TAG, "Gate opening");
        if (current_operation != cover::COVER_OPERATION_OPENING) {
          movement_start_time_ = millis();
          position_at_start_ = this->position;
          // Start learning if opening from fully closed
          if (auto_learn_timing_ && this->position <= CLOSED_POSITION_THRESHOLD) {
            start_learning_open();
          }
        }
        current_operation = cover::COVER_OPERATION_OPENING;
        break;

      case STA_CLOSING:
      case STA_CLOSING_ALT:  // Alternate code used by Road 400 and others
        ESP_LOGI(TAG, "Gate closing");
        if (current_operation != cover::COVER_OPERATION_CLOSING) {
          movement_start_time_ = millis();
          position_at_start_ = this->position;
          // Start learning if closing from fully open
          if (auto_learn_timing_ && this->position >= (1.0f - CLOSED_POSITION_THRESHOLD)) {
            start_learning_close();
          }
        }
        current_operation = cover::COVER_OPERATION_CLOSING;
        break;

      case STA_OPENED:
        ESP_LOGI(TAG, "Gate fully open");
        learn_open_position();
        // Finish learning open duration if we were learning
        if (learning_open_) {
          finish_learning_open();
        }
        cancel_learning();  // Cancel any other learning
        current_operation = cover::COVER_OPERATION_IDLE;
        this->position = cover::COVER_OPEN;
        target_position_ = -1.0f;
        movement_start_time_ = 0;
        break;

      case STA_CLOSED:
        ESP_LOGI(TAG, "Gate fully closed");
        // Finish learning close duration if we were learning
        if (learning_close_) {
          finish_learning_close();
        }
        cancel_learning();  // Cancel any other learning
        current_operation = cover::COVER_OPERATION_IDLE;
        this->position = cover::COVER_CLOSED;
        target_position_ = -1.0f;
        movement_start_time_ = 0;
        break;

      case STA_STOPPED:
      case OP_STOPPED:
        ESP_LOGI(TAG, "Gate stopped (mid-movement)");
        cancel_learning();  // Stopped mid-movement, can't learn
        last_operation_ = current_operation;
        current_operation = cover::COVER_OPERATION_IDLE;
        target_position_ = -1.0f;
        movement_start_time_ = 0;
        // Don't trust time-based position at endpoints - it may have "completed" falsely
        // Clamp to mid-range until confirmation
        if (this->position <= 0.02f) {
          this->position = 0.05f;  // Show as slightly open until confirmed
          ESP_LOGD(TAG, "Position clamped from 0%% to 5%% pending confirmation");
        } else if (this->position >= 0.98f) {
          this->position = 0.95f;  // Show as slightly closed until confirmed
          ESP_LOGD(TAG, "Position clamped from 100%% to 95%% pending confirmation");
        }
        // Request actual status to confirm position
        request_status_confirmation();
        break;  // Publish now with clamped position, update when confirmed

      case STA_PREFLASH:
        // The order was accepted and the leaves start once the pre-flash time (0x95 / 0x99)
        // has elapsed: a start, not an end. Keep the current state and wait for OPENING /
        // CLOSING. Up to v1.3.6 this code was read as "ended by timeout", which published IDLE
        // with a clamped position for those seconds - and v1.3.3's guard only covered orders
        // sent by this component, not a remote or the keypad.
        ESP_LOGI(TAG, "Gate pre-flashing, movement about to start");
        break;

      case STA_PAUSED:
        ESP_LOGI(TAG, "Gate open, paused before automatic close");
        current_operation = cover::COVER_OPERATION_IDLE;
        target_position_ = -1.0f;
        movement_start_time_ = 0;
        break;

      case STA_PART_OPENED:
        ESP_LOGI(TAG, "Gate partially open");
        cancel_learning();  // Partial movement, can't learn
        current_operation = cover::COVER_OPERATION_IDLE;
        target_position_ = -1.0f;
        movement_start_time_ = 0;
        break;
    }

    publish_state_if_changed();
  }

  // Check for STA (status during movement) packets
  if (command == STA) {
    uint8_t status = packet.data[DEP_DATA_OFFSET];
    uint16_t pos = 0;

    // Position data handling varies by device type
    if (is_walky_) {
      // Walky uses 1-byte position
      if (packet.size >= 11) {
        pos = packet.data[DEP_DATA_OFFSET + 1];
      }
    } else {
      // Standard 2-byte big-endian position
      if (packet.size >= 12) {
        pos = (packet.data[DEP_DATA_OFFSET + 1] << 8) | packet.data[DEP_DATA_OFFSET + 2];
      }
    }

    ESP_LOGD(TAG, "STA packet: status=0x%02X, pos=%d", status, pos);

    switch (status) {
      case STA_OPENING:
      case STA_OPENING_ALT:  // Alternate code used by Road 400 and others
        current_operation = cover::COVER_OPERATION_OPENING;
        break;
      case STA_CLOSING:
      case STA_CLOSING_ALT:  // Alternate code used by Road 400 and others
        current_operation = cover::COVER_OPERATION_CLOSING;
        break;
      case STA_OPENED:
        current_operation = cover::COVER_OPERATION_IDLE;
        this->position = cover::COVER_OPEN;
        break;
      case STA_CLOSED:
        current_operation = cover::COVER_OPERATION_IDLE;
        this->position = cover::COVER_CLOSED;
        break;
      case STA_STOPPED:
      case STA_PAUSED:
        current_operation = cover::COVER_OPERATION_IDLE;
        break;
      case STA_PREFLASH:  // movement about to start, nothing to change yet
        break;
    }

    if (pos > 0) {
      update_position(pos);
    }
    if (status == STA_OPENED) {
      learn_open_position();
    }
    publish_state_if_changed();
  }
}

void BusT4Cover::parse_dmp_packet(const T4Packet &packet) {
  // DMP packets contain info responses
  // Structure: [device] [command] [flags] [sequence] [status] [data...]

  // A 13-byte reply carries no payload, which is how ERR_UNSUPPORTED arrives
  if (packet.size < 13) return;

  // DMP payload data starts at data[12] (after header + message header)
  const uint8_t DATA_OFFSET = 12;
  const uint8_t payload_len = t4_dmp_payload_len(packet);

  uint8_t device = packet.message.device;
  uint8_t command = packet.message.command;
  uint8_t flags = packet.message.dmp.flags;
  uint8_t sequence = packet.message.dmp.sequence;
  uint8_t status = packet.message.dmp.status;

  ESP_LOGD(TAG, "DMP packet: dev=0x%02X, cmd=0x%02X, flags=0x%02X, seq=%d, status=0x%02X",
           device, command, flags, sequence, status);

  if (payload_len > 0 && packet.size >= DATA_OFFSET + payload_len) {
    ESP_LOGV(TAG, "DMP payload (%d): %s", payload_len,
             t4_hex(packet.data + DATA_OFFSET, payload_len).c_str());
  }

  // Check for errors
  if (status != ERR_NONE) {
    // Loud while identifying the controller, quiet afterwards - a rejected poll repeats forever
    if (init_ok_) {
      ESP_LOGD(TAG, "DMP error 0x%02X for cmd=0x%02X", status, command);
    } else {
      ESP_LOGW(TAG, "DMP error 0x%02X for cmd=0x%02X", status, command);
    }
    return;
  }

  // Descriptor replies (INFO) are only logged
  if (flags == RSP_INFO) {
    if (payload_len > 0 && packet.size >= DATA_OFFSET + payload_len) {
      this->log_descriptor_(command, packet.data + DATA_OFFSET, payload_len);
    }
    return;
  }

  // Only process GET responses (0x19 = complete, 0x18 = incomplete)
  if (flags != RSP_GET_COMPLETE && flags != RSP_GET_INCOMPLETE) {
    ESP_LOGV(TAG, "Ignoring non-GET response: flags=0x%02X", flags);
    return;
  }

  // Every handler below reads at least one payload byte
  if (payload_len == 0) {
    ESP_LOGV(TAG, "Empty DMP payload for cmd=0x%02X", command);
    return;
  }

  // Raw parameter readers first: their registers have no dedicated handler, and
  // a register may legitimately be one the switch below does handle
  for (auto *reader : this->register_readers_) {
    if (reader != nullptr && reader->get_register() == command) {
      reader->publish_reply(packet.data + DATA_OFFSET, payload_len);
    }
  }

  // Handle incomplete responses - request continuation with new offset
  // The sequence byte contains the next offset to request
  if (flags == RSP_GET_INCOMPLETE) {
    ESP_LOGD(TAG, "Incomplete response for cmd=0x%02X, requesting continuation at offset %d",
             command, sequence);
    // Build continuation request with the next offset
    uint8_t cont_msg[5] = { device, command, REQ_GET, sequence, 0x00 };
    T4Packet cont_packet(target_address_, parent_->get_address(), DMP, cont_msg, sizeof(cont_msg));
    queue_packet_(&cont_packet);
    // Still process the partial data we received
  }

  switch (command) {
    case INF_TYPE: {
      // Motor type response
      uint8_t mtype = packet.data[DATA_OFFSET];
      motor_type_ = static_cast<T4MotorType>(mtype);
      ESP_LOGI(TAG, "Motor type: 0x%02X", mtype);
      break;
    }

    case INF_WHO: {
      // Device discovery response
      // First byte of payload is the device type that responded
      uint8_t responder_type = packet.data[DATA_OFFSET];
      ESP_LOGI(TAG, "INF_WHO response: device_type=0x%02X from 0x%02X.%02X",
               responder_type, packet.header.from.address, packet.header.from.endpoint);

      if (responder_type == RADIO) {
        // Track the OXI whatever its endpoint, so its identity is not filed as the CU's
        if (!has_oxi_ || oxi_address_ != packet.header.from) {
          ESP_LOGI(TAG, "Found OXI/RADIO device at 0x%02X.%02X (not using as target)",
                   packet.header.from.address, packet.header.from.endpoint);
          oxi_address_ = packet.header.from;
          has_oxi_ = true;
          init_oxi_device();
        }
        break;
      }

      if (responder_type == CONTROLLER) {
        accept_controller(packet.header.from, "device type 0x04");
        break;
      }

      // Trust the conventional endpoint only once a type match has had time to arrive
      if (!controller_found_ && discovery_attempts_ >= DISCOVERY_TYPE_ATTEMPTS &&
          packet.header.from.endpoint == 0x03) {
        ESP_LOGW(TAG, "No control unit answered 0x04 in %d attempts; accepting 0x%02X.%02X "
                      "which answered 0x%02X. Please report this with your controller model.",
                 discovery_attempts_, packet.header.from.address,
                 packet.header.from.endpoint, responder_type);
        accept_controller(packet.header.from, "endpoint 0x03 fallback");
      }
      break;
    }

    case INF_STATUS: {
      // Gate status response
      uint8_t gate_status = packet.data[DATA_OFFSET];
      this->state_ = gate_status;
      // 04/01 is <state> <flags> <last manoeuvre result> <advanced diagnostic> (spec 8.1)
      if (payload_len >= 4) {
        if (packet.data[DATA_OFFSET + 2] != this->last_result_ ||
            packet.data[DATA_OFFSET + 3] != this->advanced_diag_) {
          ESP_LOGI(TAG, "Last manoeuvre result: %s, diagnostic: %s",
                   result_name(packet.data[DATA_OFFSET + 2]), advanced_diag_name(packet.data[DATA_OFFSET + 3]));
        }
        this->last_result_ = packet.data[DATA_OFFSET + 2];
        this->advanced_diag_ = packet.data[DATA_OFFSET + 3];
      }
      ESP_LOGI(TAG, "Gate status: 0x%02X%s", gate_status,
               awaiting_confirmation_ ? " (confirmation)" : "");

      switch (gate_status) {
        case STA_OPENED:
          learn_open_position();
          current_operation = cover::COVER_OPERATION_IDLE;
          this->position = cover::COVER_OPEN;
          if (awaiting_confirmation_) {
            ESP_LOGI(TAG, "Confirmed: gate is fully open");
          }
          break;
        case STA_CLOSED:
          current_operation = cover::COVER_OPERATION_IDLE;
          this->position = cover::COVER_CLOSED;
          if (awaiting_confirmation_) {
            ESP_LOGI(TAG, "Confirmed: gate is fully closed");
          }
          break;
        case STA_OPENING:
          current_operation = cover::COVER_OPERATION_OPENING;
          break;
        case STA_CLOSING:
          current_operation = cover::COVER_OPERATION_CLOSING;
          break;
        case STA_PREFLASH:
          break;  // movement about to start
        case STA_PAUSED:
        case STA_STOPPED:
        case STA_UNKNOWN:
        case STA_PART_OPENED:
          current_operation = cover::COVER_OPERATION_IDLE;
          if (awaiting_confirmation_) {
            // Gate stopped mid-movement - position is uncertain
            // Keep the time-based estimate but log it
            ESP_LOGW(TAG, "Gate stopped at unknown position (estimated %.0f%%)", this->position * 100);
          }
          break;
      }
      awaiting_confirmation_ = false;
      publish_state_if_changed();
      break;
    }

    case INF_CUR_POS: {
      uint16_t pos;
      if (!read_position_value(packet, &pos)) break;
      ESP_LOGD(TAG, "Current position: %d", pos);
      update_position(pos);
      break;
    }

    case INF_POS_MAX: {
      // Programmed open position - the reference for 100%
      uint16_t pos;
      if (!read_position_value(packet, &pos, false)) break;
      if (pos > 0) {
        pos_max_ = pos;
        pos_max_from_cu_ = true;
        pos_max_learned_ = false;
        ESP_LOGI(TAG, "Open position: %d", pos_max_);
      }
      break;
    }

    // The MC824H does not implement INF_POS_MIN: it reports the fully closed
    // position through INF_MIN_CLS instead. The reply carries the motor index
    // ahead of the 2-byte value, which read_position_value() strips.
    case INF_MIN_CLS:
    case INF_POS_MIN: {
      // Programmed close position - the reference for 0%
      uint16_t pos;
      if (!read_position_value(packet, &pos, false)) break;
      // Only meaningful once an open position is known
      if ((pos_max_from_cu_ || pos_max_learned_ || encoder_max_ > 0) && pos >= pos_max_) {
        // An inverted range freezes every later position update
        ESP_LOGW(TAG, "Ignoring close position %d - not below open position %d", pos, pos_max_);
        break;
      }
      pos_min_ = pos;
      ESP_LOGI(TAG, "Close position: %d", pos_min_);
      break;
    }

    case INF_MAX_OPN: {
      // Physical encoder limit, which sits past the programmed open point
      uint16_t pos;
      if (!read_position_value(packet, &pos)) break;
      encoder_max_ = pos;
      ESP_LOGI(TAG, "Max encoder position: %d", encoder_max_);
      if (!pos_max_from_cu_ && !pos_max_learned_ && pos > 0) {
        pos_max_ = pos;
        ESP_LOGD(TAG, "Using encoder max as open position (INF_POS_MAX unavailable)");
      }
      break;
    }

    case INF_IO: {
      // Input/Output state - includes limit switches
      // Limit switch state is at data[16] = DATA_OFFSET + 4
      // This is consistent across most Nice controllers
      const uint8_t IO_LIMIT_OFFSET = DATA_OFFSET + 4;  // = 16

      // Log raw data for debugging
      ESP_LOGD(TAG, "INF_IO raw: %02X %02X %02X %02X %02X",
               packet.data[DATA_OFFSET], packet.data[DATA_OFFSET + 1],
               packet.data[DATA_OFFSET + 2], packet.data[DATA_OFFSET + 3],
               packet.data[DATA_OFFSET + 4]);

      // Check if we have enough data for the limit switch byte
      if (packet.size > IO_LIMIT_OFFSET) {
        uint8_t limit_state = packet.data[IO_LIMIT_OFFSET];

        switch (limit_state) {
          case 0x00:
            ESP_LOGD(TAG, "INF_IO: No limit switch active");
            // No limit switch info - INF_STATUS will handle confirmation
            break;
          case 0x01:
            ESP_LOGI(TAG, "Limit switch: CLOSED");
            this->position = cover::COVER_CLOSED;
            current_operation = cover::COVER_OPERATION_IDLE;
            if (awaiting_confirmation_) {
              ESP_LOGI(TAG, "Confirmed by limit switch: gate is fully closed");
            }
            awaiting_confirmation_ = false;
            publish_state_if_changed();
            break;
          case 0x02:
            ESP_LOGI(TAG, "Limit switch: OPEN");
            this->position = cover::COVER_OPEN;
            current_operation = cover::COVER_OPERATION_IDLE;
            if (awaiting_confirmation_) {
              ESP_LOGI(TAG, "Confirmed by limit switch: gate is fully open");
            }
            awaiting_confirmation_ = false;
            publish_state_if_changed();
            break;
          default:
            ESP_LOGD(TAG, "INF_IO: Unknown limit state 0x%02X", limit_state);
            break;
        }
      } else {
        ESP_LOGW(TAG, "INF_IO packet too short for limit switch data");
      }
      break;
    }

    case INF_MAN: {
      // Manufacturer name response (null-terminated string)
      size_t str_len = packet.size - DATA_OFFSET - 1;  // -1 for checksum
      if (str_len > 0 && str_len < 64) {
        manufacturer_.assign(reinterpret_cast<const char*>(&packet.data[DATA_OFFSET]), str_len);
        // Remove null terminators and trailing garbage
        size_t null_pos = manufacturer_.find('\0');
        if (null_pos != std::string::npos) {
          manufacturer_.resize(null_pos);
        }
        ESP_LOGI(TAG, "Manufacturer: %s", manufacturer_.c_str());
      }
      break;
    }

    case INF_PRD: {
      // Product name response (null-terminated string)
      size_t str_len = packet.size - DATA_OFFSET - 1;  // -1 for checksum
      if (str_len > 0 && str_len < 64) {
        // Check if this is from OXI device
        if (has_oxi_ && packet.header.from == oxi_address_) {
          oxi_product_.assign(reinterpret_cast<const char*>(&packet.data[DATA_OFFSET]), str_len);
          size_t null_pos = oxi_product_.find('\0');
          if (null_pos != std::string::npos) {
            oxi_product_.resize(null_pos);
          }
          ESP_LOGI(TAG, "OXI Product: %s", oxi_product_.c_str());
        } else {
          // Product response from motor controller
          product_name_.assign(reinterpret_cast<const char*>(&packet.data[DATA_OFFSET]), str_len);
          // Remove null terminators and trailing garbage
          size_t null_pos = product_name_.find('\0');
          if (null_pos != std::string::npos) {
            product_name_.resize(null_pos);
          }
          ESP_LOGI(TAG, "Product: %s", product_name_.c_str());

          // Detect device-specific modes based on product name prefix
          if (product_name_.find(PRODUCT_WALKY) == 0) {
            is_walky_ = true;
            ESP_LOGI(TAG, "Detected Walky device - using 1-byte position mode");
          }
          if (product_name_.find(PRODUCT_ROBUS) == 0) {
            is_robus_ = true;
            ESP_LOGI(TAG, "Detected Robus device - position queries disabled during movement");
          }
          if (product_name_.find(PRODUCT_MC824H) == 0) {
            is_mc824h_ = true;
            ESP_LOGI(TAG, "Detected MC824H device - per-motor parameters use a motor argument");
          }
        }
      }
      break;
    }

    case INF_FRM: {
      // Firmware version response (null-terminated string)
      size_t str_len = packet.size - DATA_OFFSET - 1;  // -1 for checksum
      if (str_len > 0 && str_len < 64) {
        // Check if this is from OXI device
        if (has_oxi_ && packet.header.from == oxi_address_) {
          oxi_firmware_.assign(reinterpret_cast<const char*>(&packet.data[DATA_OFFSET]), str_len);
          size_t null_pos = oxi_firmware_.find('\0');
          if (null_pos != std::string::npos) {
            oxi_firmware_.resize(null_pos);
          }
          ESP_LOGI(TAG, "OXI Firmware: %s", oxi_firmware_.c_str());
        } else {
          // Firmware response from motor controller
          firmware_version_.assign(reinterpret_cast<const char*>(&packet.data[DATA_OFFSET]), str_len);
          // Remove null terminators and trailing garbage
          size_t null_pos = firmware_version_.find('\0');
          if (null_pos != std::string::npos) {
            firmware_version_.resize(null_pos);
          }
          ESP_LOGI(TAG, "Firmware: %s", firmware_version_.c_str());
        }
      }
      break;
    }
  }
}

void BusT4Cover::parse_oxi_packet(const T4Packet &packet) {
  // OXI receiver packets contain remote control information
  // OXI packet format:
  //   data[9] = FOR_OXI (0x0A)
  //   data[10] = command (0x25 = remote list, 0x26 = button read)
  //   data[11] = subcommand
  //   data[12] = sequence/length
  //   data[13] = status
  //   data[14+] = payload

  if (packet.size < 15) return;

  uint8_t command = packet.data[10];
  uint8_t subcommand = packet.data[11];
  uint8_t sequence = packet.data[12];
  uint8_t status = packet.data[13];

  // Only process successful responses
  if (status != ERR_NONE) {
    return;
  }

  // Payload starts at data[14]
  const uint8_t* payload = &packet.data[14];

  // Remote control list packet (0x25)
  // Contains info about a remote that triggered an action
  if (command == OXI_REMOTE_LIST && subcommand == 0x01 && sequence == 0x0A) {
    // Remote serial number (4 bytes, little endian)
    uint32_t remote_serial = (payload[5] << 24) | (payload[4] << 16) | (payload[3] << 8) | payload[2];
    uint8_t remote_command = payload[8] >> 4;  // High nibble
    uint8_t remote_button = payload[5] >> 4;   // High nibble of byte 5
    uint8_t remote_mode = payload[7] + 1;
    uint8_t press_count = payload[6];

    ESP_LOGI(TAG, "Remote: serial=%08X, cmd=%d, btn=%d, mode=%d, presses=%d",
             (unsigned) remote_serial, remote_command, remote_button, remote_mode, press_count);
  }

  // Button read packet (0x26, 0x41)
  // Direct button press detection
  if (command == OXI_BUTTON_READ && subcommand == 0x41 && sequence == 0x08) {
    uint8_t button = payload[0] >> 4;  // High nibble
    uint32_t remote_serial = (payload[0] & 0x0F) | (payload[1] << 4) | (payload[2] << 12) | (payload[3] << 20);

    ESP_LOGI(TAG, "Button press: btn=%d, remote=%05X", button, (unsigned) remote_serial);
  }
}

void BusT4Cover::init_device() {
  // State machine for gradual initialization
  // Each call advances one step to avoid flooding the bus

  switch (init_step_) {
    case 0: {
      // Step 0: Discover devices on the bus
      // Saturate rather than wrap, which would drop the backoff back to 1s
      if (discovery_attempts_ < 255) discovery_attempts_++;
      ESP_LOGI(TAG, "Initializing device - discovering... (attempt %d)", discovery_attempts_);
      T4Source broadcast{0xFF, 0xFF};
      uint8_t who_msg[5] = { FOR_ALL, INF_WHO, REQ_GET, 0x00, 0x00 };
      T4Packet who_packet(broadcast, parent_->get_address(), DMP, who_msg, sizeof(who_msg));
      queue_packet_(&who_packet);
      break;
    }

    case 1:
      // Step 1: Request motor type
      ESP_LOGD(TAG, "Init step 1: requesting motor type");
      send_info_request(FOR_CU, INF_TYPE);
      init_step_ = 2;
      break;

    case 2:
      // Step 2: Request product name (for device-specific behavior detection)
      ESP_LOGD(TAG, "Init step 2: requesting product name");
      send_info_request(FOR_ALL, INF_PRD);
      init_step_ = 3;
      break;

    case 3:
      // Step 3: Request manufacturer
      ESP_LOGD(TAG, "Init step 3: requesting manufacturer");
      send_info_request(FOR_ALL, INF_MAN);
      init_step_ = 4;
      break;

    case 4:
      // Step 4: Request firmware version
      ESP_LOGD(TAG, "Init step 4: requesting firmware version");
      send_info_request(FOR_ALL, INF_FRM);
      init_step_ = 5;
      break;

    case 5:
      // Step 5: Request open/close positions
      ESP_LOGD(TAG, "Init step 5: requesting position limits");
      if (is_mc824h_) {
        // The MC824H answers these per motor and only when the motor index is
        // passed as an argument; it does not support INF_POS_MIN (INF_MIN_CLS
        // is used for the fully closed position instead).
        const uint8_t args[1] = {1};
        send_info_request(FOR_CU, INF_POS_MAX, args, 1);
        send_info_request(FOR_CU, INF_MIN_CLS, args, 1);
      } else {
        send_info_request(FOR_CU, INF_POS_MAX);
        send_info_request(FOR_CU, INF_POS_MIN);
      }
      init_step_ = 6;
      break;

    case 6:
      // Step 6: Request max encoder position
      ESP_LOGD(TAG, "Init step 6: requesting max encoder position");
      if (is_mc824h_) {
        const uint8_t args[1] = {1};
        send_info_request(FOR_CU, INF_MAX_OPN, args, 1);
      } else {
        send_info_request(FOR_CU, INF_MAX_OPN);
      }
      init_step_ = 7;
      break;

    case 7:
      // Step 7: Request status and the current position.
      // The position is what tells us the control unit has an encoder, so it has to be asked
      // here rather than waited for: a boot that never asks stays on time-based estimation
      // until the gate happens to move.
      ESP_LOGD(TAG, "Init step 7: requesting status and position");
      send_info_request(FOR_CU, INF_STATUS);
      request_position();
      init_step_ = 8;
      break;

    case 8:
      // Step 8: Initialization complete
      ESP_LOGI(TAG, "Device initialization complete");
      init_ok_ = true;
      init_step_ = 9;
      publish_state_if_changed();
      break;

    default:
      // Already initialized
      break;
  }
}

void BusT4Cover::init_oxi_device() {
  if (!has_oxi_) return;

  ESP_LOGI(TAG, "Querying OXI device at 0x%02X.%02X",
           oxi_address_.address, oxi_address_.endpoint);

  // Query OXI device info
  // Build packets targeting the OXI address
  uint8_t prd_msg[5] = { FOR_ALL, INF_PRD, REQ_GET, 0x00, 0x00 };
  T4Packet prd_packet(oxi_address_, parent_->get_address(), DMP, prd_msg, sizeof(prd_msg));
  queue_packet_(&prd_packet);

  uint8_t hwr_msg[5] = { FOR_ALL, INF_HWR, REQ_GET, 0x00, 0x00 };
  T4Packet hwr_packet(oxi_address_, parent_->get_address(), DMP, hwr_msg, sizeof(hwr_msg));
  queue_packet_(&hwr_packet);

  uint8_t frm_msg[5] = { FOR_ALL, INF_FRM, REQ_GET, 0x00, 0x00 };
  T4Packet frm_packet(oxi_address_, parent_->get_address(), DMP, frm_msg, sizeof(frm_msg));
  queue_packet_(&frm_packet);
}

void BusT4Cover::request_position() {
  if (parent_ == nullptr || force_estimated_position_) return;
  if (is_mc824h_) {
    // Without the motor index the MC824H answers with a value that does not
    // follow the gate (observed: a constant 1 for the whole manoeuvre), which
    // leaves the cover position stuck.
    const uint8_t args[1] = {1};
    send_info_request(FOR_CU, INF_CUR_POS, args, 1);
  } else {
    send_info_request(FOR_CU, INF_CUR_POS);
  }
}

void BusT4Cover::request_descriptor(uint8_t reg) {
  if (parent_ == nullptr) return;
  uint8_t msg[5] = {FOR_CU, reg, REQ_GET_SUPP, 0x00, 0x00};
  T4Packet packet(target_address_, parent_->get_address(), DMP, msg, sizeof(msg));
  queue_packet_(&packet);
}

// Descriptor layout (bust4 spec 4.5): size | type | unit | flags | [index count] | list or
// range. A range is min, max, step (each "size" bytes, big-endian), then an optional 2-byte
// scale. The raw bytes are always logged, so a layout this decoder gets wrong stays readable.
void BusT4Cover::log_descriptor_(uint8_t reg, const uint8_t *data, uint8_t len) {
  ESP_LOGI(TAG, "Descriptor 04/%02X raw: %s", reg, t4_hex(data, len).c_str());
  if (len < 4) return;
  const uint8_t size = data[0] & 0x7F;
  const uint8_t type = data[1];
  const uint8_t unit = data[2];
  const uint8_t flags = data[3];
  uint8_t p = 4;
  uint32_t indexes = 0;
  if (flags & 0x80) {
    const uint8_t w = flags & 0x03;
    for (uint8_t i = 0; i < w && p < len; i++) indexes = (indexes << 8) | data[p++];
  }
  auto read = [&](uint32_t *out) {
    if (size == 0 || size > 4 || p + size > len) return false;
    uint32_t v = 0;
    for (uint8_t i = 0; i < size; i++) v = (v << 8) | data[p++];
    *out = v;
    return true;
  };
  if (flags & 0x40) {
    if (p >= len) return;
    const uint8_t count = data[p++];
    ESP_LOGI(TAG, "Descriptor 04/%02X: %u byte(s), unit 0x%02X, list of %u value(s)%s%s", reg, size, unit, count,
             (flags & 0x20) ? ", the wire value is the item" : ", the wire value is the position in the list",
             indexes ? ", per index" : "");
    return;
  }
  uint32_t min_v, max_v, step;
  if (!read(&min_v) || !read(&max_v) || !read(&step)) {
    ESP_LOGI(TAG, "Descriptor 04/%02X: %u byte(s), type 0x%02X, unit 0x%02X, flags 0x%02X (no range)", reg, size,
             type, unit, flags);
    return;
  }
  uint16_t scale = 0;
  if (p + 2 <= len) scale = (data[p] << 8) | data[p + 1];
  if (scale != 0) {
    ESP_LOGI(TAG, "Descriptor 04/%02X: %u byte(s)%s, range %lu..%lu step %lu, unit 0x%02X, %s %u", reg, size,
             indexes ? " per index" : "", (unsigned long) min_v, (unsigned long) max_v, (unsigned long) step, unit,
             (flags & 0x10) ? "divide by" : "multiply by", scale);
  } else {
    ESP_LOGI(TAG, "Descriptor 04/%02X: %u byte(s)%s, range %lu..%lu step %lu, unit 0x%02X", reg, size,
             indexes ? " per index" : "", (unsigned long) min_v, (unsigned long) max_v, (unsigned long) step, unit);
  }
}

void BusT4Cover::request_status() {
  if (parent_ == nullptr) return;
  send_info_request(FOR_CU, INF_STATUS);
}

void BusT4Cover::register_register_reader(BusT4RegisterSensor *reader) {
  if (reader == nullptr) return;
  this->register_readers_.push_back(reader);
  ESP_LOGD(TAG, "Register reader attached for 0x%02X", reader->get_register());
}

void BusT4Cover::request_register(uint8_t reg, int8_t motor) {
  if (parent_ == nullptr) return;
  if (motor < 0) {
    send_info_request(FOR_CU, static_cast<T4InfoCommand>(reg));
    return;
  }
  // Per-motor parameter: the motor index travels as the request argument
  const uint8_t args[1] = {static_cast<uint8_t>(motor)};
  send_info_request(FOR_CU, static_cast<T4InfoCommand>(reg), args, 1);
}

void BusT4Cover::request_status_confirmation() {
  if (parent_ == nullptr) return;
  ESP_LOGD(TAG, "Requesting I/O state and status for confirmation");
  awaiting_confirmation_ = true;
  // Request both - I/O for limit switches (if supported), status as fallback
  send_info_request(FOR_CU, INF_IO);
  send_info_request(FOR_CU, INF_STATUS);
}

void BusT4Cover::update_position(uint16_t encoder_pos) {
  if (encoder_pos == POSITION_UNKNOWN) {
    ESP_LOGD(TAG, "Controller reports no position");
    return;
  }

  pos_current_ = encoder_pos;

  if (force_estimated_position_) {
    // Keep the raw value for diagnostics without letting it drive the cover
    ESP_LOGV(TAG, "Ignoring encoder position %d (force_estimated_position)", encoder_pos);
    return;
  }

  // Mark that we have encoder support and update timestamp
  if (!has_encoder_) {
    // Say it when it happens: `dump_config` prints the position source at boot, before any
    // reply could have arrived, so the boot line alone cannot tell an encoder controller from
    // a time-based one.
    ESP_LOGI(TAG, "Encoder support detected (position %d), tracking from the encoder", encoder_pos);
  }
  has_encoder_ = true;
  last_encoder_update_ = millis();

  // Convert encoder position to percentage
  if (pos_max_ > pos_min_) {
    float pos = static_cast<float>(encoder_pos - pos_min_) / static_cast<float>(pos_max_ - pos_min_);
    pos = std::max(0.0f, std::min(1.0f, pos));  // Clamp to 0-1

    // Consider very small values as fully closed
    if (pos < CLOSED_POSITION_THRESHOLD) {
      pos = cover::COVER_CLOSED;
    }

    this->position = pos;
    ESP_LOGD(TAG, "Encoder position: %d -> %.1f%%", encoder_pos, pos * 100);
  }

  // Check if we've reached target position
  if (target_position_ >= 0.0f) {
    bool reached = false;
    if (current_operation == cover::COVER_OPERATION_OPENING && this->position >= target_position_) {
      reached = true;
    } else if (current_operation == cover::COVER_OPERATION_CLOSING && this->position <= target_position_) {
      reached = true;
    }

    if (reached) {
      ESP_LOGI(TAG, "Reached target position, stopping");
      send_cmd(CMD_STOP);
      target_position_ = -1.0f;
    }
  }

  publish_state_if_changed();
}

void BusT4Cover::publish_state_if_changed() {
  // Reset target position when idle
  if (current_operation == cover::COVER_OPERATION_IDLE) {
    target_position_ = -1.0f;
  }

  // Only publish if something changed
  if (last_published_op_ != current_operation || last_published_pos_ != this->position) {
    this->publish_state();
    last_published_op_ = current_operation;
    last_published_pos_ = this->position;
  }
}

void BusT4Cover::start_learning_open() {
  if (!auto_learn_timing_) return;

  ESP_LOGI(TAG, "Starting to learn open duration (gate opening from closed)");
  learning_open_ = true;
  learning_close_ = false;
  learning_start_time_ = millis();
}

void BusT4Cover::start_learning_close() {
  if (!auto_learn_timing_) return;

  ESP_LOGI(TAG, "Starting to learn close duration (gate closing from open)");
  learning_close_ = true;
  learning_open_ = false;
  learning_start_time_ = millis();
}

void BusT4Cover::finish_learning_open() {
  if (!learning_open_ || learning_start_time_ == 0) return;

  uint32_t learned_duration = millis() - learning_start_time_;

  // Validate the learned duration
  if (learned_duration < MIN_LEARNED_DURATION) {
    ESP_LOGW(TAG, "Learned open duration too short (%.1fs), ignoring", learned_duration / 1000.0f);
    return;
  }
  if (learned_duration > MAX_LEARNED_DURATION) {
    ESP_LOGW(TAG, "Learned open duration too long (%.1fs), ignoring", learned_duration / 1000.0f);
    return;
  }

  // Check if this differs significantly from current value
  float deviation = std::abs((float)learned_duration - (float)open_duration_) / (float)open_duration_;

  if (deviation > LEARNING_DEVIATION_THRESHOLD || open_duration_ == 20000) {
    ESP_LOGI(TAG, "Learned new open duration: %.1fs (was %.1fs, deviation %.0f%%)",
             learned_duration / 1000.0f, open_duration_ / 1000.0f, deviation * 100);
    open_duration_ = learned_duration;
    save_learned_durations();
  } else {
    ESP_LOGD(TAG, "Open duration unchanged (learned %.1fs, current %.1fs, deviation %.0f%%)",
             learned_duration / 1000.0f, open_duration_ / 1000.0f, deviation * 100);
  }

  learning_open_ = false;
  learning_start_time_ = 0;
}

void BusT4Cover::finish_learning_close() {
  if (!learning_close_ || learning_start_time_ == 0) return;

  uint32_t learned_duration = millis() - learning_start_time_;

  // Validate the learned duration
  if (learned_duration < MIN_LEARNED_DURATION) {
    ESP_LOGW(TAG, "Learned close duration too short (%.1fs), ignoring", learned_duration / 1000.0f);
    return;
  }
  if (learned_duration > MAX_LEARNED_DURATION) {
    ESP_LOGW(TAG, "Learned close duration too long (%.1fs), ignoring", learned_duration / 1000.0f);
    return;
  }

  // Check if this differs significantly from current value
  float deviation = std::abs((float)learned_duration - (float)close_duration_) / (float)close_duration_;

  if (deviation > LEARNING_DEVIATION_THRESHOLD || close_duration_ == 20000) {
    ESP_LOGI(TAG, "Learned new close duration: %.1fs (was %.1fs, deviation %.0f%%)",
             learned_duration / 1000.0f, close_duration_ / 1000.0f, deviation * 100);
    close_duration_ = learned_duration;
    save_learned_durations();
  } else {
    ESP_LOGD(TAG, "Close duration unchanged (learned %.1fs, current %.1fs, deviation %.0f%%)",
             learned_duration / 1000.0f, close_duration_ / 1000.0f, deviation * 100);
  }

  learning_close_ = false;
  learning_start_time_ = 0;
}

void BusT4Cover::cancel_learning() {
  if (learning_open_ || learning_close_) {
    ESP_LOGD(TAG, "Learning cancelled (movement interrupted)");
  }
  learning_open_ = false;
  learning_close_ = false;
  learning_start_time_ = 0;
}

void BusT4Cover::save_learned_durations() {
  LearnedDurations data;
  data.open_duration = open_duration_;
  data.close_duration = close_duration_;
  data.valid = true;

  if (pref_.save(&data)) {
    ESP_LOGI(TAG, "Saved learned durations to flash (open: %.1fs, close: %.1fs)",
             open_duration_ / 1000.0f, close_duration_ / 1000.0f);
  } else {
    ESP_LOGW(TAG, "Failed to save learned durations to flash");
  }
}

void BusT4Cover::load_learned_durations() {
  // Initialize preferences with a unique hash based on component
  pref_ = global_preferences->make_preference<LearnedDurations>(fnv1_hash("bus_t4_cover_timing"));

  LearnedDurations data;
  if (pref_.load(&data) && data.valid) {
    // Validate loaded values
    if (data.open_duration >= MIN_LEARNED_DURATION && data.open_duration <= MAX_LEARNED_DURATION) {
      open_duration_ = data.open_duration;
      ESP_LOGI(TAG, "Loaded open duration from flash: %.1fs", open_duration_ / 1000.0f);
    }
    if (data.close_duration >= MIN_LEARNED_DURATION && data.close_duration <= MAX_LEARNED_DURATION) {
      close_duration_ = data.close_duration;
      ESP_LOGI(TAG, "Loaded close duration from flash: %.1fs", close_duration_ / 1000.0f);
    }
  } else {
    ESP_LOGD(TAG, "No saved timing data found, using defaults");
  }
}

// Motor controller configuration commands (SET)
// These change the motor controller's settings via the Nice Bus T4 protocol

void BusT4Cover::set_auto_close(bool enable) {
  ESP_LOGI(TAG, "Setting auto-close (L1) to %s", enable ? "ON" : "OFF");
  send_config_set(CFG_AUTOCLS, enable ? 0x01 : 0x00);
}

void BusT4Cover::set_photo_close(bool enable) {
  ESP_LOGI(TAG, "Setting photo-close (L2) to %s", enable ? "ON" : "OFF");
  send_config_set(CFG_PH_CLS, enable ? 0x01 : 0x00);
}

void BusT4Cover::set_always_close(bool enable) {
  ESP_LOGI(TAG, "Setting always-close (L3) to %s", enable ? "ON" : "OFF");
  send_config_set(CFG_ALW_CLS, enable ? 0x01 : 0x00);
}

void BusT4Cover::set_standby(bool enable) {
  ESP_LOGI(TAG, "Setting standby mode to %s", enable ? "ON" : "OFF");
  send_config_set(CFG_STANDBY, enable ? 0x01 : 0x00);
}

void BusT4Cover::set_peak_mode(bool enable) {
  ESP_LOGI(TAG, "Setting peak mode to %s", enable ? "ON" : "OFF");
  send_config_set(CFG_PEAK, enable ? 0x01 : 0x00);
}

void BusT4Cover::set_pre_flash(bool enable) {
  ESP_LOGI(TAG, "Setting pre-flash warning to %s", enable ? "ON" : "OFF");
  send_config_set(CFG_PRE_FLASH, enable ? 0x01 : 0x00);
}

void BusT4Cover::send_raw_cmd(const std::string &data) {
  // Parse hex string - remove all non-hex characters and convert pairs to bytes
  // Accepts formats like "55.0C.00.FF..." or "550C00FF..."
  std::string hex_data = data;
  hex_data.erase(std::remove_if(hex_data.begin(), hex_data.end(),
      [](unsigned char c) { return !std::isxdigit(c); }), hex_data.end());

  if (hex_data.empty() || hex_data.size() % 2 != 0) {
    ESP_LOGW(TAG, "Invalid raw command: %s", data.c_str());
    return;
  }

  std::vector<uint8_t> bytes;
  for (size_t i = 0; i + 1 < hex_data.size(); i += 2) {
    bytes.push_back(static_cast<uint8_t>(std::strtol(hex_data.substr(i, 2).c_str(), nullptr, 16)));
  }

  if (bytes.empty()) return;

  ESP_LOGI(TAG, "Sending raw command: %s", t4_hex(bytes).c_str());
  parent_->write_raw(bytes.data(), bytes.size());
}

bool BusT4Cover::read_position_value(const T4Packet &packet, uint16_t *out,
                                     bool walky_one_byte) const {
  // Width varies by controller: 1 byte on Walky, 2 on a single encoder, 3 on dual-encoder
  // units where the leading byte selects the encoder
  const uint8_t DATA_OFFSET = 12;
  const uint8_t len = t4_dmp_payload_len(packet);
  if (len < 1) {
    ESP_LOGW(TAG, "Position reply for cmd=0x%02X carries no payload", packet.message.command);
    return false;
  }

  uint16_t value;
  // 1-byte scales use the full range, so 0xFF there is a real position
  if ((walky_one_byte && is_walky_) || len == 1) {
    value = packet.data[DATA_OFFSET];
  } else if (len == 3) {
    ESP_LOGV(TAG, "Encoder selector 0x%02X", packet.data[DATA_OFFSET]);
    value = (packet.data[DATA_OFFSET + 1] << 8) | packet.data[DATA_OFFSET + 2];
  } else {
    // 2 bytes, and wider payloads read from the front
    value = (packet.data[DATA_OFFSET] << 8) | packet.data[DATA_OFFSET + 1];
  }

  if (value == POSITION_UNKNOWN) {
    ESP_LOGD(TAG, "Controller reports no position for cmd=0x%02X", packet.message.command);
    return false;
  }

  *out = value;
  return true;
}

void BusT4Cover::learn_open_position() {
  // A controller that reports no open position leaves the scale on a compiled-in default,
  // so take the reading at the one point where the gate's position is known
  if (pos_max_from_cu_ || !has_encoder_ || pos_current_ <= pos_min_) return;
  if (pos_max_ == pos_current_) return;
  if (millis() - last_encoder_update_ > 2 * position_report_interval_) return;

  pos_max_ = pos_current_;
  pos_max_learned_ = true;
  ESP_LOGI(TAG, "Learned open position: %d", pos_max_);
}

void BusT4Cover::accept_controller(T4Source addr, const char *via) {
  if (controller_found_) {
    if (target_address_ != addr) {
      ESP_LOGW(TAG, "Ignoring second control unit at 0x%02X.%02X, already using 0x%02X.%02X",
               addr.address, addr.endpoint, target_address_.address, target_address_.endpoint);
    }
    return;
  }

  ESP_LOGI(TAG, "Found motor controller at 0x%02X.%02X (via %s)",
           addr.address, addr.endpoint, via);
  target_address_ = addr;
  controller_found_ = true;
  if (init_step_ == 0) {
    init_step_ = 1;           // Move to next init step
    discovery_attempts_ = 0;  // Reset backoff on success
  }
}

void BusT4Cover::rediscover() {
  if (current_operation != cover::COVER_OPERATION_IDLE) {
    ESP_LOGW(TAG, "Not restarting discovery while the gate is moving");
    return;
  }

  ESP_LOGI(TAG, "Restarting bus discovery");
  // Clear everything discovery derives so stale state cannot mask a failed round
  has_oxi_ = false;
  oxi_address_ = T4Source{0x00, 0x00};
  oxi_product_.clear();
  oxi_firmware_.clear();
  product_name_.clear();
  manufacturer_.clear();
  firmware_version_.clear();
  is_walky_ = false;
  is_robus_ = false;
  pos_max_ = 2048;
  pos_min_ = 0;
  encoder_max_ = 0;
  pos_max_from_cu_ = false;
  pos_max_learned_ = false;
  discovery_attempts_ = 0;
  init_ok_ = false;
  last_init_attempt_ = 0;

  if (address_pinned_) {
    init_step_ = 1;
  } else {
    target_address_ = T4Source{0x00, 0x03};
    controller_found_ = false;
    init_step_ = 0;
  }
}

uint32_t BusT4Cover::get_discovery_interval() const {
  // Exponential backoff: 1s, 2s, 4s, 8s, then cap at 10s
  // This avoids flooding the bus while still retrying periodically
  static const uint32_t intervals[] = {1000, 2000, 4000, 8000, 10000};
  uint8_t idx = std::min(discovery_attempts_, (uint8_t)4);
  return intervals[idx];
}

// Labels from the sebo-b/bust4 specification (Apache-2.0), chapter 7. Codes not listed there
// are reported as "Unknown", never guessed.
const char *BusT4Cover::state_name(uint8_t state) {
  switch (state) {
    case 1: return "Stopped";
    case 2: return "Opening";
    case 3: return "Closing";
    case 4: return "Open";
    case 5: return "Closed";
    case 6: return "Pre-flashing";
    case 7: return "Paused before automatic close";
    case 8: return "Searching devices";
    case 9: return "Searching positions";
    case 10: return "Device search finished";
    case 11: return "Position search finished";
    case 12: return "Device search failed";
    case 13: return "Position search failed";
    case 16: return "Stopped in partial 1";
    case 17: return "Stopped in partial 2";
    case 18: return "Stopped in partial 3";
    case 131: return "Opened by command";
    case 132: return "Closed by command";
    default: return "Unknown";
  }
}

const char *BusT4Cover::cause_name(uint8_t cause) {
  switch (cause) {
    case 0: return "None";
    case 1: return "Radio";
    case 2: case 3: case 4: case 5: return "BlueBus key";
    case 6: return "Sensitive edge";
    case 7: case 8: case 9: case 32: case 35: case 36: return "Input";
    case 10: case 11: case 12: case 13: case 14: case 15: case 16: return "Photocell";
    case 17: case 18: return "Photo open";
    case 19: case 20: case 21: return "Edge sensor";
    case 22: case 23: case 24: return "Edge sensor, halt";
    case 25: return "Bus command";
    case 26: case 27: case 28: case 29: return "Bus command input";
    case 30: case 31: return "Loop";
    case 33: case 34: return "Test box button";
    case 37: case 38: return "Limit switch";
    case 101: case 102: case 103: case 104: case 105: return "Radio command";
    default: return "Unknown";
  }
}

const char *BusT4Cover::result_name(uint8_t result) {
  static const char *const NAMES[] = {
      "No fault", "BlueBus error", "Photocell intervention", "Obstacle (force limiter)",
      "STOP input", "Internal parameter error", "Maximum manoeuvres per hour", "Electric anomaly",
      "Blocking command already present", "Automation blocked", "Obstacle (encoder)", "Motor fault",
  };
  return result < sizeof(NAMES) / sizeof(NAMES[0]) ? NAMES[result] : "Unknown";
}

const char *BusT4Cover::advanced_diag_name(uint8_t code) {
  static const char *const NAMES[] = {
      "None", "Logic board not provisioned", "Logic/motor board mismatch",
      "Product or hardware code missing", "Hardware version not supported", "Hardware error on slave",
      "Both limit switches active", "Short circuit on BlueBus input", "Position programming error",
      "I/O expansion mismatch", "Anti-burglary activated", "Release input on sliding gate",
      "Obstacle (current)", "Obstacle (encoder)", "Safety fault during position search",
      "Release input during position search", "Inconsistent manoeuvre times",
      "Open photo active before manoeuvre", "Open photo (coast) active before manoeuvre",
      "Open phototest failure", "Open phototest failure", "Open phototest failure",
      "Open phototest failure", "Close photo active before manoeuvre",
      "Close photo (coast) active before manoeuvre", "Close phototest failure",
      "Close phototest failure", "Close phototest failure", "Close phototest failure",
      "BlueBus device search failed", "BlueBus scan failed at start-up",
      "Halt input safety test failed", "Obstacle (force map)",
      "Safety fault during sectional position search", "Safety fault during manoeuvre",
      "Motor low input voltage", "Work-time timeout", "Floor not found", "Motor address mismatch",
      "I/O expansion mismatch at start-up", "Motor board provisioning inconsistent",
      "Motor board not responding", "Radio board not responding", "Motor board scan failed",
      "Motor command set mismatch", "Motor hardware kit incorrect", "Parameter transfer to motor failed",
      "Motor overcurrent", "Motor disconnected", "Radio command set mismatch",
      "Integrated radio not answering", "Integrated Wi-Fi not answering", "Product table mismatch",
      "Module configuration complete", "Firmware upgrade incomplete",
      "Module replaced with a non-spare part", "All modules replaced with spare parts",
      "Motor over temperature",
  };
  return code < sizeof(NAMES) / sizeof(NAMES[0]) ? NAMES[code] : "Unknown";
}

} // namespace esphome::bus_t4
