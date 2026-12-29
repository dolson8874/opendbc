#pragma once

// Only this trial channel is affected. State is covered by redundant safety copies.
static void landrover_byte_withdraw(void) {
  safety.landrover.byte_active = false;
  safety.landrover.byte_neutral = false;
}

static bool landrover_byte_identity(void) {
  return safety.landrover.landrover_cruise_hud_bench && safety.landrover.byte_build14 &&
    ((safety.landrover.adas_input_mask & 0x40U) != 0U) &&
    (safety_get_ts_elapsed(safety_ts, safety.landrover.adas_input_ts[6]) < 3000000U);
}

static bool landrover_byte_context(void) {
  bool fresh = (safety.landrover.adas_input_mask & 0x1FU) == 0x1FU;
  for (uint8_t i = 0U; i < 5U; i++) {
    fresh = fresh && (safety_get_ts_elapsed(safety_ts, safety.landrover.adas_input_ts[i]) < 200000U);
  }
  return fresh && landrover_byte_identity() && safety.landrover.byte_park &&
    safety.landrover.adas_wheels_stopped[0] && safety.landrover.adas_wheels_stopped[1] &&
    !safety.landrover.byte_gas && !safety.landrover.byte_brake &&
    safety.landrover.landrover_hud_transport_valid && (safety.landrover.landrover_hud_state == LANDROVER_HUD_OFF) &&
    (safety_get_ts_elapsed(safety_ts, safety.landrover.landrover_hud_received) < LANDROVER_HUD_TIMEOUT_US) &&
    !safety.vehicle_moving && !safety.gas_pressed && !safety.brake_pressed &&
    !safety.controls_allowed && !safety.controls_allowed_lateral && !safety.safety_rx_checks_invalid;
}

static bool landrover_byte_format(const CANPacket_t *msg) {
  uint8_t crc = 0U;
  for (uint8_t i = 1U; i < 8U; i++) {
    crc ^= msg->data[i];
    for (uint8_t bit = 0U; bit < 8U; bit++) {
      crc = (uint8_t)((crc << 1U) ^ (((crc & 0x80U) != 0U) ? 0x1DU : 0U));
    }
  }
  bool valid = !msg->extended && (GET_LEN(msg) == 8U) && ((crc ^ 0xCCU) == msg->data[0]);
  const uint8_t kind = msg->data[2];
  if (kind == 0U) {
    for (uint8_t i = 3U; i < 8U; i++) { valid = valid && (msg->data[i] == 0U); }
  } else if (kind == 0x50U) {
    const uint8_t coordinate = msg->data[4];
    const uint8_t index = (coordinate >> 1U) & 0x1FU;
    const bool c2 = (coordinate & 1U) != 0U;
    const uint8_t mask = msg->data[5];
    const uint8_t value = msg->data[6];
    const uint8_t op = msg->data[7];
    valid = valid && (msg->data[3] != 0U) && ((coordinate & 0xC0U) == 0U) && (index < 26U) &&
      (mask != 0U) && ((value & (uint8_t)~mask) == 0U) && ((op == 1U) || (op == 2U));
    if (c2) { valid = valid && (index != 8U) && ((index != 9U) || ((mask & 0x0FU) == 0U)); }
    uint8_t preserve = 0U;
    if (!c2) {
      if (index == 5U) { preserve = 0xC0U; }
      if (index == 6U) { preserve = 0x60U; }
      if (index == 13U) { preserve = 0x03U; }
      if (index == 18U) { preserve = 0x17U; }
    } else {
      if (index == 9U) { preserve = 0xC0U; }
      if (index == 10U) { preserve = 0x01U; }
    }
    if (op == 2U) { valid = valid && ((mask & preserve & (uint8_t)~value) == 0U); }
  } else { valid = false; }
  return valid;
}

static bool landrover_byte_tx(const CANPacket_t *msg) {
  bool allowed = false;
  if (!landrover_byte_identity() || !landrover_byte_format(msg)) {
    landrover_byte_withdraw();
  } else {
    const uint32_t now = safety_ts;
    const uint8_t counter = msg->data[1];
    const uint8_t delta = (uint8_t)(counter - safety.landrover.byte_counter);
    const bool first = !safety.landrover.byte_counter_seen;
    const bool fresh = first || ((delta > 0U) && (delta < 128U));
    if (safety.landrover.byte_counter_seen &&
        (safety_get_ts_elapsed(now, safety.landrover.byte_received_ts) >= 200000U)) { landrover_byte_withdraw(); }
    if (safety.landrover.byte_active &&
        (safety_get_ts_elapsed(now, safety.landrover.byte_active_ts) >= 2000000U)) { landrover_byte_withdraw(); }
    if (fresh) {
      safety.landrover.byte_counter_seen = true;
      safety.landrover.byte_counter = counter;
      safety.landrover.byte_received_ts = now;
      if (msg->data[2] == 0U) {
        safety.landrover.byte_active = false;
        allowed = true; // Canonical cancellation remains possible outside P.
        if (landrover_byte_context()) {
          if (!safety.landrover.byte_neutral) { safety.landrover.byte_neutral_ts = now; }
          safety.landrover.byte_neutral = true;
        } else { safety.landrover.byte_neutral = false; }
      } else {
        const uint8_t token = msg->data[3];
        const uint8_t token_delta = (uint8_t)(token - safety.landrover.byte_token);
        const bool new_token = !safety.landrover.byte_token_seen || ((token_delta > 0U) && (token_delta < 128U));
        const uint32_t settings = GET_BYTES_LE(msg, 4, 4);
        if (safety.landrover.byte_active) {
          allowed = !first && landrover_byte_context() && (token == safety.landrover.byte_token) &&
            (settings == safety.landrover.byte_settings);
        } else {
          allowed = !first && landrover_byte_context() && new_token && safety.landrover.byte_neutral &&
            (safety_get_ts_elapsed(now, safety.landrover.byte_neutral_ts) >= 200000U);
          if (allowed) { safety.landrover.byte_active_ts = now; }
        }
        if (new_token) {
          safety.landrover.byte_token_seen = true;
          safety.landrover.byte_token = token; // Consume even a busy/rejected request.
        }
        if (allowed) {
          safety.landrover.byte_active = true;
          safety.landrover.byte_settings = settings;
          safety.landrover.byte_neutral = false;
        } else { landrover_byte_withdraw(); }
      }
    }
  }
  return allowed;
}
