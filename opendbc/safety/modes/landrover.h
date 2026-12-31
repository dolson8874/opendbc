#pragma once

#include "opendbc/safety/declarations.h"

// Host LKAS_OP_TO_FLEXRAY.ReqAngleTorque calibration: 0.085 degrees per count (17/200).
#define FLEXRAY_ANGLE_SCALE_NUM 17
#define FLEXRAY_ANGLE_SCALE_DEN 200
#define FLEXRAY_DEG_TO_CAN ((float)FLEXRAY_ANGLE_SCALE_DEN / (float)FLEXRAY_ANGLE_SCALE_NUM)
#define FLEXRAY_ANGLE_NEUTRAL 9000
#define FLEXRAY_MAX_ANGLE (90 * FLEXRAY_ANGLE_SCALE_DEN / FLEXRAY_ANGLE_SCALE_NUM)
//#define FLEXRAY_USE_PSCM_OUT 1

enum { LANDROVER_HUD_UNKNOWN, LANDROVER_HUD_OFF, LANDROVER_HUD_ON, LANDROVER_HUD_LATERAL_HOLD };
static const uint32_t LANDROVER_HUD_TIMEOUT_US = 200000U;
// The host normally sends a heartbeat every 100 ms.
static const uint32_t LANDROVER_RR_HEARTBEAT_TIMEOUT_US = 500000U;
// Match the RR2017 host button parser. Hold the first CANCEL in the ACC domain.
static const uint32_t LANDROVER_RR_ACC_FRESH_US = 100000U;
static const uint32_t LANDROVER_RR_CAMERA_TIMEOUT_US = 200000U;

static const RxCheck landrover_rr_rx_checks[] = {
  {.msg = {{0x172, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x1CB, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x158, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x156, 0, 8, 25U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  {.msg = {{0x28F, 2, 8, 25U, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  // The driver CANCEL input is required only in the RR MADS profile.
  {.msg = {{0x2D0, 0, 8, 14U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
};

static void landrover_rr_disarm_mads(void) {
  if (safety.landrover.landrover_rr_mads) {
    mads_exit_controls(MADS_DISENGAGE_REASON_STEERING_DISENGAGE);
    safety.m_mads_state.controls_requested_lateral = false;
  }
}

static void landrover_rr_expire_heartbeat(uint32_t now) {
  if (safety.landrover.landrover_rr_heartbeat_seen &&
      (safety_get_ts_elapsed(now, safety.landrover.landrover_rr_heartbeat_ts) >= LANDROVER_RR_HEARTBEAT_TIMEOUT_US)) {
    safety.landrover.landrover_rr_heartbeat_seen = false;
    safety.landrover.landrover_rr_host_engaged = false;
    safety.heartbeat_engaged_mads = false;
    exit_controls();
    landrover_rr_disarm_mads();
  }
}

static inline void landrover_rr_receive_heartbeat(bool engaged) {
  const uint32_t now = safety_ts;
  landrover_rr_expire_heartbeat(now);
  if (safety.landrover.landrover_rr_host_engaged && !engaged) {
    exit_controls();
    landrover_rr_disarm_mads();
  }
  // Repeated OFF messages leave a new stock ACC engagement pending for the host's ON.
  safety.landrover.landrover_rr_host_engaged = engaged;
  if (safety.landrover.landrover_rr_mads) {
    safety.heartbeat_engaged_mads = engaged;
  }
  safety.landrover.landrover_rr_heartbeat_seen = true;
  safety.landrover.landrover_rr_heartbeat_ts = now;
}

// Permission reported to card is also the heartbeat gate used for nonzero TX.
static inline bool landrover_rr_steering_ready(void) {
  const bool host_ready = safety.landrover.landrover_rr_host_engaged && safety.landrover.landrover_rr_heartbeat_seen &&
                          (safety_get_ts_elapsed(safety_ts, safety.landrover.landrover_rr_heartbeat_ts) < LANDROVER_RR_HEARTBEAT_TIMEOUT_US);
  bool ready;
  if (safety.landrover.landrover_rr_mads) {
    ready = host_ready && safety.m_mads_state.system_enabled && safety.controls_allowed_lateral;
  } else {
    ready = safety.controls_allowed && (!safety.landrover.landrover_rr_stock_heartbeat || host_ready);
  }
  return ready;
}

static bool landrover_rr_stock_gas_blocked(void) {
  return !safety.landrover.landrover_rr_mads && !safety.landrover.landrover_rr_stock_heartbeat && safety.gas_pressed;
}

static void landrover_rr_camera_rx(const CANPacket_t *msg) {
  const uint32_t now = safety_ts;
  const uint8_t counter = (msg->data[3] >> 3) & 0xFU;
  const uint32_t low = GET_BYTES_LE(msg, 0, 4);
  const uint32_t high = GET_BYTES_LE(msg, 4, 4);
  const bool expired = safety_get_ts_elapsed(now, safety.landrover.landrover_rr_camera_progress_ts) > LANDROVER_RR_CAMERA_TIMEOUT_US;

  // The stock camera repeats each word. Repeats never refresh counter liveness.
  if (safety.landrover.landrover_rr_camera_seen && (counter == safety.landrover.landrover_rr_camera_counter)) {
    if (expired || (low != safety.landrover.landrover_rr_camera_words[0]) || (high != safety.landrover.landrover_rr_camera_words[1])) {
      safety.landrover.landrover_rr_camera_progress = false;
      exit_controls();
      landrover_rr_disarm_mads();
    }
  } else {
    const uint8_t expected = (safety.landrover.landrover_rr_camera_counter + 1U) & 0xFU;
    if (safety.landrover.landrover_rr_camera_seen && (expired || (counter != expected))) {
      exit_controls();
      landrover_rr_disarm_mads();
    }
    safety.landrover.landrover_rr_camera_progress = safety.landrover.landrover_rr_camera_seen && (counter == expected);
    safety.landrover.landrover_rr_camera_seen = true;
    safety.landrover.landrover_rr_camera_counter = counter;
    safety.landrover.landrover_rr_camera_words[0] = low;
    safety.landrover.landrover_rr_camera_words[1] = high;
    safety.landrover.landrover_rr_camera_progress_ts = now;
  }
}

static void landrover_rr_update_cancel(const CANPacket_t *msg, uint32_t now) {
  const uint32_t LANDROVER_RR_ACC_OFF_CONFIRM_US = 100000U;
  const uint32_t LANDROVER_RR_CANCEL_TIMEOUT_US = 400000U;
  if (safety_get_ts_elapsed(now, safety.landrover.landrover_rr_cancel_ts) >= LANDROVER_RR_CANCEL_TIMEOUT_US) {
    safety.landrover.landrover_rr_cancel_armed = false;
  }
  safety.landrover.landrover_rr_cancel_ts = now;
  if (GET_BIT(msg, 17U) == 0U) {
    safety.landrover.landrover_rr_cancel_armed = true;
  } else if (safety.landrover.landrover_rr_cancel_armed) {
    safety.landrover.landrover_rr_cancel_armed = false;
    if (safety.controls_allowed_lateral && safety.landrover.landrover_rr_acc_fresh_seen && safety.landrover.landrover_rr_acc_off &&
        (safety_get_ts_elapsed(now, safety.landrover.landrover_rr_acc_ts) <= LANDROVER_RR_ACC_FRESH_US) &&
        (safety_get_ts_elapsed(now, safety.landrover.landrover_rr_acc_off_since_ts) >= LANDROVER_RR_ACC_OFF_CONFIRM_US)) {
      exit_controls();
      landrover_rr_disarm_mads();
    }
  } else {
    // A held CANCEL without a new release has no effect.
  }
}

static void landrover_rr_rx_hook(const CANPacket_t *msg) {
  const uint32_t LANDROVER_RR_ACC_TIMEOUT_US = 200000U;  // Existing 25 Hz RX watchdog: five periods.
  const uint32_t now = safety_ts;
  landrover_rr_expire_heartbeat(now);
  if (safety.landrover.landrover_rr_mads &&
      ((safety.landrover.landrover_rr_acc_fresh_seen && safety_get_ts_elapsed(now, safety.landrover.landrover_rr_acc_ts) > LANDROVER_RR_ACC_TIMEOUT_US) ||
       (safety.landrover.landrover_rr_camera_seen && safety_get_ts_elapsed(now, safety.landrover.landrover_rr_camera_progress_ts) > LANDROVER_RR_CAMERA_TIMEOUT_US))) {
    safety.landrover.landrover_rr_acc_off_seen = false;
    landrover_rr_disarm_mads();
  }
  if (msg->bus == 0U) {
    if (msg->addr == 0x172U) {
      int raw_torque = ((msg->data[2] & 0x3U) << 8) | msg->data[3];
      update_sample(&safety.torque_driver, (raw_torque * 4) - 2032);
    }
    if (msg->addr == 0x1CBU) {
      int raw_speed = ((msg->data[1] & 0x7FU) << 8) | msg->data[2];
      safety.vehicle_moving = raw_speed != 0;
      UPDATE_VEHICLE_SPEED(raw_speed * 0.0101 * KPH_TO_MS);
    }
    if (msg->addr == 0x158U) {
      safety.gas_pressed = msg->data[0] != 0U;
      if (safety.landrover.landrover_rr_disengage_on_gas && safety.gas_pressed && !safety.gas_pressed_prev) {
        exit_controls();
      }
    }
    if (safety.landrover.landrover_rr_mads && (msg->addr == 0x2D0U)) {
      landrover_rr_update_cancel(msg, now);
    }
    if (msg->addr == 0x156U) {
      safety.brake_pressed = GET_BIT(msg, 36U) != 0U;
      const bool acc_on = GET_BIT(msg, 38U) != 0U;
      if (!acc_on) {
        safety.landrover.landrover_rr_acc_off_seen = true;
      }
      if (safety.landrover.landrover_rr_mads) {
        if (!safety.landrover.landrover_rr_acc_fresh_seen || !safety.landrover.landrover_rr_acc_off ||
            (safety_get_ts_elapsed(now, safety.landrover.landrover_rr_acc_ts) > LANDROVER_RR_ACC_FRESH_US)) {
          safety.landrover.landrover_rr_acc_off_since_ts = now;
        }
        safety.landrover.landrover_rr_acc_fresh_seen = true;
        safety.landrover.landrover_rr_acc_off = !acc_on;
        safety.landrover.landrover_rr_acc_ts = now;
      }
      pcm_cruise_check(acc_on);
      if ((safety.landrover.landrover_rr_mads || safety.landrover.landrover_rr_stock_heartbeat) && (!safety.landrover.landrover_rr_acc_off_seen || !safety.landrover.landrover_rr_camera_progress)) {
        exit_controls();
      }
    }
    // In the stock ACC MADS profile, a gas override is independent of lateral engagement.
    if (safety.brake_pressed || landrover_rr_stock_gas_blocked()) {
      exit_controls();
    }
  } else if ((msg->bus == 2U) && (msg->addr == 0x28FU)) {
    landrover_rr_camera_rx(msg);
  } else {
    // Other buses do not provide RR2017 safety inputs.
  }
}

static uint8_t landrover_rr_lkas_checksum(uint16_t word) {
  static const uint16_t parity_masks[] = {0x0D23, 0x1447, 0x2FAD, 0x5878, 0x3FD2, 0x75A4, 0x6748, 0x4091};
  uint8_t result = 0U;
  for (uint8_t i = 0U; i < 8U; i++) {
    uint32_t parity = word & parity_masks[i];
    parity ^= parity >> 8;
    parity ^= parity >> 4;
    parity ^= parity >> 2;
    parity ^= parity >> 1;
    result |= (uint8_t)((parity & 1U) << i);
  }
  return result;
}

static uint32_t landrover_get_checksum(const CANPacket_t *msg) {
  return msg->data[0];
}

static uint32_t landrover_compute_checksum(const CANPacket_t *msg) {
  uint16_t word = ((uint16_t)msg->data[3] << 8) | msg->data[4];
  return landrover_rr_lkas_checksum(word);
}

static bool landrover_rr_tx_hook(const CANPacket_t *msg) {
  bool tx = false;
  if (msg->addr == 0x1D8U) {
    tx = (GET_BYTES_LE(msg, 0, 4) == 0x05059546U) && (GET_BYTES_LE(msg, 4, 4) == 0xBC080000U);
  } else if (msg->addr == 0x3D4U) {
    tx = (GET_BYTES_LE(msg, 0, 4) == 0x41010D80U) && ((GET_BYTES_LE(msg, 4, 4) & 0xFFFFC3FFU) == 0x00ED02E7U);
  } else {
    const TorqueSteeringLimits limits = {
      .max_torque = 250,
      // NEOKII limits torque at 100 Hz and transmits every fourth tick.
      .max_rate_up = 12,
      .max_rate_down = 24,
      .max_rt_delta = 84,
      .type = TorqueDriverLimited,
      .driver_torque_allowance = 300,
      .driver_torque_multiplier = 1,
    };
    uint16_t word = ((uint16_t)msg->data[3] << 8) | msg->data[4];
    bool valid = ((msg->data[3] & 0x80U) != 0U) && (msg->data[1] == 0xFFU) && (msg->data[2] == 0xFFU) &&
                 (GET_BYTES_LE(msg, 5, 3) == 0x70U) && (msg->data[0] == landrover_rr_lkas_checksum(word));
    if (valid) {
      const uint16_t raw_torque = word & 0x7FFU;
      int torque = 1024 - (int)raw_torque;
      uint32_t now = safety_ts;
      landrover_rr_expire_heartbeat(now);
      bool fresh = safety.landrover.landrover_rr_camera_progress &&
                   (safety_get_ts_elapsed(now, safety.landrover.landrover_rr_camera_progress_ts) <= LANDROVER_RR_CAMERA_TIMEOUT_US);
      const uint8_t check_count = (uint8_t)(sizeof(landrover_rr_rx_checks) / sizeof(landrover_rr_rx_checks[0])) -
                                  (safety.landrover.landrover_rr_mads ? 0U : 1U);
      for (uint8_t i = 0U; i < check_count; i++) {
        const RxCheck *check = &landrover_rr_rx_checks[i];
        const RxStatus *status = &safety.rx_status[i];
        uint32_t deadline = 5000000U / check->msg[0].frequency;
        fresh &= status->msg_seen && status->valid_checksum && status->valid_quality_flag &&
                 (status->wrong_counters < MAX_WRONG_COUNTERS) && (safety_get_ts_elapsed(now, status->last_timestamp) <= deadline);
      }
      if (!fresh) {
        exit_controls();
        landrover_rr_disarm_mads();
      }
      if (safety.brake_pressed || landrover_rr_stock_gas_blocked()) {
        exit_controls();
      }
      const bool lateral_allowed = fresh && landrover_rr_steering_ready() &&
                                   ((!safety.landrover.landrover_rr_mads && !safety.landrover.landrover_rr_stock_heartbeat) || safety.vehicle_moving);
      if (torque == 0) {
        // Neutral torque must be able to take effect immediately on disengagement.
        safety.desired_torque_last = 0;
        if (!lateral_allowed) {
          safety.rt_torque_last = 0;
          safety.ts_torque_check_last = now;
        }
        tx = true;
      } else {
        tx = lateral_allowed && !steer_torque_cmd_checks(torque, 1, limits);
      }
    }
  }
  return tx;
}


static void landrover_reset_lkas_button(void) {
  safety.landrover.landrover_defender_link_session = false;
  safety.landrover.landrover_lkas_button_armed = false;
  safety.landrover.landrover_lkas_button_on = false;
  safety.mads_button_press = MADS_BUTTON_UNAVAILABLE;
  safety.m_mads_state.controls_requested_lateral = false;
}

static void landrover_hud_input_fault(void) {
  safety.landrover.landrover_hud_transport_valid = false;
  safety.landrover.landrover_hud_state = LANDROVER_HUD_UNKNOWN;
  pcm_cruise_check(false);
  landrover_reset_lkas_button();
  mads_exit_controls(MADS_DISENGAGE_REASON_LAG);
}

static void landrover_check_input_timeouts(uint32_t now) {
  const uint32_t LANDROVER_LKAS_BUTTON_TIMEOUT_US = 300000U;  // 0x24 is expected at 15 Hz.
  if (safety.landrover.landrover_hud_counter_valid && (safety_get_ts_elapsed(now, safety.landrover.landrover_hud_received) >= LANDROVER_HUD_TIMEOUT_US)) {
    safety.landrover.landrover_hud_counter_valid = false;
    landrover_hud_input_fault();
  }
  if (safety.landrover.landrover_lkas_button_armed &&
      (safety_get_ts_elapsed(now, safety.landrover.landrover_lkas_button_received) >= LANDROVER_LKAS_BUTTON_TIMEOUT_US)) {
    landrover_reset_lkas_button();
    mads_exit_controls(MADS_DISENGAGE_REASON_LAG);
  }
}

static bool landrover_defender_link_config_valid(void) {
  return safety.m_mads_state.system_enabled &&
         !(safety.m_mads_state.disengage_lateral_on_brake && safety.m_mads_state.pause_lateral_on_brake);
}

static bool landrover_defender_link_inputs_valid(void) {
  return landrover_defender_link_config_valid() && safety.landrover.landrover_hud_transport_valid &&
         (safety.landrover.landrover_hud_state != LANDROVER_HUD_UNKNOWN) && safety.landrover.landrover_lkas_button_armed && !safety.steering_disengage;
}

static bool landrover_defender_link_request_valid(bool button_request) {
  const bool brake_blocks = !button_request || safety.m_mads_state.disengage_lateral_on_brake || safety.m_mads_state.pause_lateral_on_brake;
  return landrover_defender_link_inputs_valid() && (safety.landrover.landrover_hud_state != LANDROVER_HUD_LATERAL_HOLD) &&
         (!brake_blocks || (!safety.brake_pressed && !safety.regen_braking));
}

static void landrover_defender_link_gate(void) {
  if (safety.landrover.landrover_defender_acc_linked) {
    const bool brake_disengage = safety.m_mads_state.disengage_lateral_on_brake && (safety.brake_pressed || safety.regen_braking);
    if (!landrover_defender_link_inputs_valid() || brake_disengage || !safety.landrover.landrover_defender_link_session) {
      safety.landrover.landrover_defender_link_session = false;
      DisengageReason reason = MADS_DISENGAGE_REASON_ACC_MAIN_OFF;
      if (safety.brake_pressed || safety.regen_braking) {
        reason = MADS_DISENGAGE_REASON_BRAKE;
      } else if (!safety.landrover.landrover_hud_transport_valid || (safety.landrover.landrover_hud_state == LANDROVER_HUD_UNKNOWN)) {
        reason = MADS_DISENGAGE_REASON_LAG;
      } else if (!safety.landrover.landrover_lkas_button_on) {
        reason = MADS_DISENGAGE_REASON_BUTTON;
      } else if (safety.steering_disengage) {
        reason = MADS_DISENGAGE_REASON_STEERING_DISENGAGE;
      } else {
        // Keep ACC_MAIN_OFF for an inactive or unconfigured linked session.
      }
      mads_exit_controls(reason);
      safety.m_mads_state.controls_requested_lateral = false;
      // Only the validated ACC/button request below can start another session.
      safety.mads_button_press = MADS_BUTTON_UNAVAILABLE;
      safety.m_mads_state.mads_button.last = MADS_BUTTON_PRESSED;
      safety.m_mads_state.mads_button.transition = MADS_EDGE_NO_CHANGE;
    } else {
      safety.mads_button_press = MADS_BUTTON_PRESSED;
    }
  }
}

static bool landrover_defender_steering_ready(void) {
  landrover_check_input_timeouts(safety_ts);
  landrover_defender_link_gate();
  const bool brake_blocks = (safety.m_mads_state.disengage_lateral_on_brake || safety.m_mads_state.pause_lateral_on_brake) &&
                            (safety.brake_pressed || safety.regen_braking);
  return safety.landrover.landrover_defender_link_session && landrover_defender_link_inputs_valid() &&
         !brake_blocks && safety.controls_allowed_lateral;
}

static void landrover_cruise_hud_rx(const CANPacket_t *msg) {
  const uint32_t now = safety_ts;
  landrover_check_input_timeouts(now);
  if ((msg->bus == 1U) && (msg->addr == 0x1FBU)) {
    uint8_t crc = 0U;
    for (uint8_t i = 1U; i <= 4U; i++) {
      crc ^= msg->data[i];
      for (uint8_t bit = 0U; bit < 8U; bit++) {
        crc = (uint8_t)((crc << 1U) ^ (((crc & 0x80U) != 0U) ? 0x1DU : 0U));
      }
    }
    // Reserved extension bits are not control inputs. Future additions must not
    // invalidate the fixed core; its CRC, counter, timing and semantics remain.
    const bool valid = (GET_LEN(msg) == 8U) && !msg->extended && ((crc ^ 0xCCU) == msg->data[0]);
    const uint8_t counter = msg->data[1] & 0xFU;
    const uint8_t delta = (uint8_t)((counter + 16U - safety.landrover.landrover_hud_counter) & 0xFU);
    if (!valid) {
      landrover_hud_input_fault();
    } else if (!safety.landrover.landrover_hud_counter_valid || ((delta != 0U) && (delta <= 7U))) {
      safety.landrover.landrover_hud_counter_valid = true;
      safety.landrover.landrover_hud_transport_valid = true;
      safety.landrover.landrover_hud_counter = counter;
      safety.landrover.landrover_hud_received = now;
      const uint8_t flags = msg->data[1] & 0xF0U;
      const uint8_t mode = msg->data[2] & 7U;
      // Normal green and the observed green driver override are one active
      // ACC session. Switching between them must not create another request.
      if (((flags == 0x30U) && (mode == 3U)) || ((flags == 0xB0U) && (mode == 6U))) {
        if ((safety.landrover.landrover_hud_state == LANDROVER_HUD_UNKNOWN) || (safety.landrover.landrover_hud_state == LANDROVER_HUD_LATERAL_HOLD)) {
          // Recovery already in ON is not evidence of a new enable edge.
          safety.cruise_engaged_prev = true;
        }
        const bool acc_rising = safety.landrover.landrover_hud_state == LANDROVER_HUD_OFF;
        safety.landrover.landrover_hud_state = LANDROVER_HUD_ON;
        pcm_cruise_check(true);
        if (safety.landrover.landrover_defender_acc_linked && safety.landrover.landrover_defender_uem && acc_rising && landrover_defender_link_request_valid(false)) {
          safety.landrover.landrover_defender_link_session = true;
          safety.m_mads_state.controls_requested_lateral = true;
        }
      } else if (((flags == 0x80U) && (mode == 0U)) || ((flags == 0xC0U) && ((mode == 0U) || (mode == 6U)))) {
        // Off+Gray mode 0 is the inactive baseline before the first SET.
        // Known inactive cruise leaves the independent LKAS button state intact.
        safety.landrover.landrover_hud_state = LANDROVER_HUD_OFF;
        pcm_cruise_check(false);
      } else if (safety.landrover.landrover_defender_acc_linked &&
                 (((flags == 0x00U) && ((mode == 0U) || (mode == 6U))) ||
                  (((flags == 0x50U) || (flags == 0xD0U)) && (mode == 6U)))) {
        // Observed 00/mode0 or mode6 (ASL-related) and gray mode6 transitions
        // retain only an existing lateral session; ACC meaning is unconfirmed.
        // They do not establish ACC activation or a new driver request.
        // CRC/counter/freshness, brake mode and explicit button OFF still gate it.
        safety.landrover.landrover_hud_state = LANDROVER_HUD_LATERAL_HOLD;
        pcm_cruise_check(false);
      } else {
        // Other unrecognized combinations still revoke lateral authorization.
        // Recovery already in ON cannot create a new ACC enable edge.
        safety.landrover.landrover_hud_state = LANDROVER_HUD_UNKNOWN;
        pcm_cruise_check(false);
      }
    } else {
      // A duplicate or out-of-order counter cannot refresh the state.
    }
  }
}

static bool landrover_adas_context_valid(void) {
  bool fresh = safety.landrover.adas_input_mask == 0x7FU;
  for (uint8_t i = 0U; i < 7U; i++) {
    const uint32_t limit = (i == 6U) ? 3000000U : LANDROVER_HUD_TIMEOUT_US;
    fresh = fresh && (safety_get_ts_elapsed(safety_ts, safety.landrover.adas_input_ts[i]) < limit);
  }
  return fresh && safety.landrover.adas_build13 && safety.landrover.adas_drive &&
         safety.landrover.adas_wheels_stopped[0] && safety.landrover.adas_wheels_stopped[1] &&
         safety.landrover.landrover_hud_transport_valid &&
         (safety.landrover.landrover_hud_state == LANDROVER_HUD_ON) &&
         !safety.vehicle_moving && !safety.gas_pressed && !safety.brake_pressed &&
         !safety.safety_rx_checks_invalid;
}

static void landrover_adas_withdraw(void) {
  safety.landrover.adas_active = false;
  safety.landrover.adas_pressed = false;
  safety.landrover.adas_released = false;
  safety.landrover.adas_neutral = false;
}

#include "opendbc/safety/modes/landrover_byte_trial.h"

static void landrover_adas_observe(const CANPacket_t *msg) {
  if (safety.landrover.landrover_cruise_hud_bench) {
    int index = -1;
    if (msg->bus == 0U) {
      if (msg->addr == 0x108U) { index = 0; }
      if (msg->addr == 0xEDU) { index = 1; }
      if (msg->addr == 0xF0U) { index = 2; }
      if (msg->addr == 0x189U) { index = 3; }
      if (msg->addr == 0x84U) { index = 4; }
      if (msg->addr == 0x203U) { index = 5; }
    } else if ((msg->bus == 1U) && (msg->addr == 0x1FAU) && (msg->data[0] == 0x2FU)) {
      index = 6;
    } else {
      // Other messages do not refresh optional ADAS inputs.
    }
    if (index >= 0) {
      const uint8_t mask = (uint8_t)(1U << (unsigned int)index);
      bool valid = !msg->extended && (GET_LEN(msg) == 8U);
      if ((index == 5) && valid) {
        uint8_t crc = msg->data[1];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
          crc = (uint8_t)((crc << 1U) ^ (((crc & 0x80U) != 0U) ? 0x1DU : 0U));
        }
        valid = (crc ^ 0x37U) == msg->data[0];
      }
      if (valid) {
        safety.landrover.adas_input_ts[index] = safety_ts;
        safety.landrover.adas_input_mask |= mask;
        if (index == 0) {
          safety.landrover.adas_drive = (msg->data[5] & 3U) == 3U;
          safety.landrover.byte_park = (msg->data[5] & 3U) == 0U;
        }
        if (index == 3) { safety.landrover.byte_gas = GET_BIT(msg, 58U); }
        if (index == 4) { safety.landrover.byte_brake = GET_BIT(msg, 22U); }
        if ((index == 1) || (index == 2)) {
          safety.landrover.adas_wheels_stopped[index - 1] =
            ((msg->data[2] & 0x7FU) == 0U) && (msg->data[3] == 0U) &&
            ((msg->data[4] & 0x7FU) == 0U) && (msg->data[5] == 0U);
        }
        if (index == 6) {
          safety.landrover.adas_build13 = (msg->data[1] == 2U) && (msg->data[2] == 0U) &&
            (msg->data[3] == 0U) && ((msg->data[4] == 13U) || (msg->data[4] == 14U) || (msg->data[4] == 15U)) && (msg->data[5] == 0U) &&
            (msg->data[6] == 0U) && (msg->data[7] == 0U);
          safety.landrover.warning_build15 = safety.landrover.adas_build13 && (msg->data[4] == 15U);
          const bool byte_build14 = safety.landrover.adas_build13 && ((msg->data[4] == 14U) || (msg->data[4] == 15U));
          if (byte_build14 != safety.landrover.byte_build14) { landrover_byte_withdraw(); }
          safety.landrover.byte_build14 = byte_build14;
        }
        if ((index == 5) && safety.landrover.adas_neutral && !safety.landrover.adas_active) {
          if (!GET_BIT(msg, 13U)) {
            safety.landrover.adas_released = true;
          } else if (safety.landrover.adas_released) {
            safety.landrover.adas_released = false;
            safety.landrover.adas_pressed = true;
            safety.landrover.adas_press_ts = safety_ts;
          } else {
            // A held button is not another driver request.
          }
        }
      } else {
        safety.landrover.adas_input_mask &= (uint8_t)~mask;
        if (index == 6) { safety.landrover.warning_build15 = false; }
        landrover_adas_withdraw();
      }
    }
    if (safety.landrover.adas_active && !landrover_adas_context_valid()) { landrover_adas_withdraw(); }
    if ((safety.landrover.byte_active || safety.landrover.byte_neutral) && !landrover_byte_context()) {
      landrover_byte_withdraw();
    }
  }
}

static bool landrover_warning_runtime_tx(const CANPacket_t *msg) {
  const uint8_t kind = msg->data[2];
  if ((kind == 0x21U) || (kind == 0x22U) || (kind == 0x30U) || (kind == 0x31U) || (kind == 0x40U)) { landrover_byte_withdraw(); }
  uint8_t crc = 0U;
  for (uint8_t i = 1U; i <= 4U; i++) {
    crc ^= msg->data[i];
    for (uint8_t bit = 0U; bit < 8U; bit++) {
      crc = (uint8_t)((crc << 1U) ^ (((crc & 0x80U) != 0U) ? 0x1DU : 0U));
    }
  }
  const bool valid = (GET_LEN(msg) == 8U) && !msg->extended && ((crc ^ 0xCCU) == msg->data[0]);
  if ((kind == 0U) || (kind == 0x10U) || (kind == 0x20U) || (kind == 0x30U) || (kind == 0x31U) || (kind == 0x21U) || (kind == 0x22U)) {
    if (safety.landrover.adas_active) { landrover_adas_withdraw(); }
    if (valid && ((kind == 0U) || (kind == 0x10U) || (kind == 0x20U))) {
      safety.landrover.adas_neutral = true;
      safety.landrover.adas_counter_seen = true;
      safety.landrover.adas_counter = msg->data[1];
    }
  }
  // Existing zero/cancel and historical old-image requests retain their behavior.
  // The production host no longer generates the historical manual starts.
  bool allowed = kind < 0x20U;
  if (kind >= 0x20U) {
    const uint8_t flags = msg->data[3] & 0x7FU;
    const bool live = safety.landrover.landrover_cruise_hud_bench && safety.landrover.landrover_hud_transport_valid &&
                      (safety_get_ts_elapsed(safety_ts, safety.landrover.landrover_hud_received) < LANDROVER_HUD_TIMEOUT_US) &&
                      !safety.safety_rx_checks_invalid;
    allowed = valid && (kind == 0x20U) && (flags == 0U);  // Cancellation remains available.
    if (valid && live) {
      if (kind == 0x30U) {
        allowed = ((flags & 0x68U) == 0x08U);  // ARM set; reserved bits5/6 clear.
      } else if (kind == 0x31U) {
        const bool build15_fresh = safety.landrover.warning_build15 && ((safety.landrover.adas_input_mask & 0x40U) != 0U) &&
                                  (safety_get_ts_elapsed(safety_ts, safety.landrover.adas_input_ts[6]) < 3000000U);
        allowed = build15_fresh && ((flags & 0x68U) == 0x08U);
      } else if ((kind == 0x21U) || (kind == 0x22U)) {
        allowed = (flags == 0x08U) && !safety.vehicle_moving && !safety.gas_pressed && !safety.brake_pressed &&
                  !safety.controls_allowed && !safety.controls_allowed_lateral;
      } else if (kind == 0x40U) {
        const uint8_t token_step = (uint8_t)(msg->data[4] - safety.landrover.runtime_token);
        const uint8_t counter_step = (uint8_t)(msg->data[1] - safety.landrover.adas_counter);
        const bool new_token = !safety.landrover.runtime_token_seen || ((token_step > 0U) && (token_step < 128U));
        const bool forward = !safety.landrover.adas_counter_seen || ((counter_step > 0U) && (counter_step < 128U));
        const bool requested = safety.landrover.adas_active ? ((msg->data[4] == safety.landrover.adas_token) &&
          (safety_get_ts_elapsed(safety_ts, safety.landrover.adas_tx_ts) < LANDROVER_HUD_TIMEOUT_US)) :
          (safety.landrover.adas_neutral && new_token && safety.landrover.adas_pressed &&
           (safety_get_ts_elapsed(safety_ts, safety.landrover.adas_press_ts) < LANDROVER_HUD_TIMEOUT_US));
        // Preserve the existing HUD steering bit only when lateral controls
        // are already authorized; an ADAS request cannot grant LKAS permission.
        const bool lateral_bit_valid = !GET_BIT(msg, 31U) || safety.controls_allowed_lateral;
        allowed = (flags == 9U) && lateral_bit_valid && forward && requested && landrover_adas_context_valid();
        if (allowed) {
          safety.landrover.adas_active = true;
          safety.landrover.adas_token = msg->data[4];
          safety.landrover.adas_counter_seen = true;
          safety.landrover.adas_counter = msg->data[1];
          safety.landrover.adas_tx_ts = safety_ts;
        } else {
          landrover_adas_withdraw();
        }
      } else {
        // Unknown types remain disabled.
      }
    }
  }
  if ((kind == 0x40U) && !allowed) { landrover_adas_withdraw(); }
  if (allowed && valid && ((kind == 0x21U) || (kind == 0x22U) || (kind == 0x30U) || (kind == 0x31U) || (kind == 0x40U))) {
    const uint8_t step = (uint8_t)(msg->data[4] - safety.landrover.runtime_token);
    if (!safety.landrover.runtime_token_seen || ((step > 0U) && (step < 128U))) {
      safety.landrover.runtime_token_seen = true;
      safety.landrover.runtime_token = msg->data[4];
    }
  }
  return allowed;
}

static void landrover_rx_hook(const CANPacket_t *msg) {
  if (safety.landrover.landrover_rr2017) {
    landrover_rr_rx_hook(msg);
  } else {
    if (safety.landrover.landrover_cruise_hud_bench) {
      landrover_cruise_hud_rx(msg);
    }
    if (safety.landrover.landrover_flexray_harness) {
      if (msg->bus == 0U)  {
        #ifndef FLEXRAY_USE_PSCM_OUT
        // Steering angle: (0.1 * val) - 780 in deg.
        if (msg->addr == 0x56U) {
          int angle_raw = (((msg->data[3] & 0x3FU) << 8) | msg->data[4]);

          // Convert SWM's 0.1 degree counts to request counts.
          int angle_meas_new = ((angle_raw - 7800) * FLEXRAY_ANGLE_SCALE_DEN) / (10 * FLEXRAY_ANGLE_SCALE_NUM);
          update_sample(&safety.angle_meas, angle_meas_new);
        }
        #else

        // The optional PSCM_Out path retains its legacy 0.09 degree interpretation.
        if (msg->addr == 0x32U) {
          unsigned int raw_val = (((msg->data[2] & 0x3FU) << 8) | msg->data[3]);
          int angle_meas_new = (((int)raw_val - 9000) * 9 * FLEXRAY_ANGLE_SCALE_DEN) / (100 * FLEXRAY_ANGLE_SCALE_NUM);
          update_sample(&safety.angle_meas, angle_meas_new);
        }
        #endif

        // Vehicle speed (info02)
        if (msg->addr == 0x11U) {
          int speed = ((msg->data[4] & 0x7FU) << 8) | msg->data[5];

          safety.vehicle_moving = speed > 0.0;
          UPDATE_VEHICLE_SPEED(speed * 0.01 * KPH_TO_MS);
        }

        // Gas pressed
        if (msg->addr == 0x189U) {
          safety.gas_pressed = (GET_BIT(msg, 58U) == 1);
        }

        // Brake pressed
        if (msg->addr == 0x84U) {
          safety.brake_pressed = (GET_BIT(msg, 22U) == 1);
        }

        // Cruise state
        if ((msg->addr == 258U) && !safety.landrover.landrover_cruise_hud_bench) {
          pcm_cruise_check((GET_BIT(msg, 34U) == 1));
        }

        // lkas btn
        if (msg->addr == 0x24U) {
          const bool on = GET_BIT(msg, 61U);
          const bool previous_on = safety.landrover.landrover_lkas_button_on;
          if (!safety.landrover.landrover_cruise_hud_bench) {
            safety.mads_button_press = on ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
          } else if (!msg->extended && safety.landrover.landrover_hud_transport_valid && safety.landrover.landrover_defender_acc_linked) {
            const bool previous_seen = safety.landrover.landrover_lkas_button_armed;
            safety.landrover.landrover_lkas_button_received = safety_ts;
            safety.landrover.landrover_lkas_button_on = on;
            safety.landrover.landrover_lkas_button_armed = true;
            // This is a latched OEM bit: either transition means a new button action.
            // The first observation after startup/input loss only seeds the state.
            if (previous_seen && (on != previous_on)) {
              if (safety.landrover.landrover_defender_link_session) {
                safety.landrover.landrover_defender_link_session = false;
                mads_exit_controls(MADS_DISENGAGE_REASON_BUTTON);
                safety.m_mads_state.controls_requested_lateral = false;
              } else if (landrover_defender_link_request_valid(true)) {
                safety.landrover.landrover_defender_link_session = true;
                safety.m_mads_state.controls_requested_lateral = true;
              } else {
                // A button transition cannot authorize invalid linked inputs.
              }
            }
          } else if (!msg->extended && safety.landrover.landrover_hud_transport_valid) {
            safety.landrover.landrover_lkas_button_received = safety_ts;
            safety.landrover.landrover_lkas_button_on = on && safety.landrover.landrover_lkas_button_armed;
            if (!on) {
              safety.landrover.landrover_defender_link_session = false;
              if (safety.mads_button_press == MADS_BUTTON_PRESSED) {
                mads_exit_controls(MADS_DISENGAGE_REASON_BUTTON);
              }
              safety.m_mads_state.controls_requested_lateral = false;
              safety.landrover.landrover_lkas_button_armed = true;
              safety.mads_button_press = MADS_BUTTON_NOT_PRESSED;
            } else if (safety.landrover.landrover_lkas_button_armed) {
              safety.mads_button_press = MADS_BUTTON_PRESSED;
            } else {
              // Require a fresh OFF-to-ON request after startup or input loss.
            }
          } else {
            // Invalid or unavailable input cannot refresh the button.
          }
        }

      }

    } else {

    }
    if (safety.landrover.adas_active && !landrover_adas_context_valid()) { landrover_adas_withdraw(); }
    landrover_defender_link_gate();
    if ((safety.landrover.byte_active || safety.landrover.byte_neutral) && !landrover_byte_context()) {
      landrover_byte_withdraw();
    }
  }
}


static bool landrover_tx_hook(const CANPacket_t *msg) {
  bool tx = true;
  if (safety.landrover.landrover_rr2017) {
    tx = landrover_rr_tx_hook(msg);
  } else {

    const AngleSteeringLimits LANDROVER_STEERING_LIMITS = {
      .max_angle = FLEXRAY_MAX_ANGLE,  // angle * deg_to_can
      .angle_deg_to_can = FLEXRAY_DEG_TO_CAN,
      .frequency = 50U,
      #if 0
      .angle_rate_up_lookup = {
        {0., 5., 25.},
        {2.5, 1.5, 0.2}
      },
      .angle_rate_down_lookup = {
        {0., 5., 25.},
        {5., 2.0, 0.3}
      },
      #endif
    };

    const AngleSteeringParams LANDROVER_STEERING_PARAMS = {
      .slip_factor = -0.000580374383851451,  // calc_slip_factor(VM)
      .steer_ratio = 19.,
      .wheelbase = 3.022,
    };



    // TODO find long params
    const LongitudinalLimits LANDROVER_LONG_LIMITS = {
      .max_accel = 425,       // 2 m/s^2
      .min_accel = 288,       // -3.48 m/s^2
      .inactive_accel = 375,  // 0. m/s^2
    };

    SAFETY_UNUSED(LANDROVER_LONG_LIMITS);

    if ((msg->bus == 1U) && (msg->addr == 0x1F0U)) {
      if (safety.landrover.landrover_cruise_hud_bench) {
        landrover_check_input_timeouts(safety_ts);
        landrover_defender_link_gate();
      }
      if (!safety.landrover.landrover_flexray_harness) {
        tx = false;
      } else {
        unsigned int raw_angle_can = ((msg->data[3] & 0x3FU) << 8) | msg->data[4];
        int desired_angle = (int)raw_angle_can - FLEXRAY_ANGLE_NEUTRAL;
        bool steer_control_enabled = GET_BIT(msg, 31U) == 1;
        if (steer_control_enabled) {
          bool steering_input_valid = true;
          if (safety.landrover.landrover_cruise_hud_bench) {
            steering_input_valid = safety.landrover.landrover_hud_state != LANDROVER_HUD_UNKNOWN;
            if (safety.landrover.landrover_defender_acc_linked) {
              steering_input_valid = landrover_defender_steering_ready();
            } else if (safety.m_mads_state.system_enabled) {
              steering_input_valid = safety.landrover.landrover_hud_transport_valid && (safety.mads_button_press == MADS_BUTTON_PRESSED) && safety.controls_allowed_lateral;
            } else {
              // Without MADS, retain the HUD validity gate.
            }
          }
          tx = false;
          if (steering_input_valid) {
            tx = !steer_angle_cmd_checks_vm(desired_angle, true, LANDROVER_STEERING_LIMITS, LANDROVER_STEERING_PARAMS);
          }
        } else {
          // The FlexRay gateway receives a neutral request while LKAS is inactive.
          // Prime the next active jerk check with the measured angle.
          safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -FLEXRAY_MAX_ANGLE, FLEXRAY_MAX_ANGLE);
          tx = desired_angle == 0;
        }
      }
    }
  }

  if (!safety.landrover.landrover_rr2017 && (msg->addr == 0x1F9U)) {
    tx = tx && landrover_warning_runtime_tx(msg);
  }
  if (!safety.landrover.landrover_rr2017 && (msg->addr == 0x1FCU)) {
    tx = tx && landrover_byte_tx(msg);
  }
  return tx;
}


static safety_config landrover_init(uint16_t param) {
  safety_config ret = {0};
  safety.landrover = (LandroverSafetyState){0};
  const uint16_t LANDROVER_PARAM_FLEXRAY_HARNESS = 1;
  const uint16_t LANDROVER_PARAM_CRUISE_HUD_BENCH = 2;
  const uint16_t rr_param = (uint16_t)1U << 15;
  const uint16_t rr_mads_param = rr_param | ((uint16_t)1U << 14);

  // CAN messages for RANGE ROVER 2017 camera
  static const CanMsg LANDROVER_TX_MSGS[] = {
     {0x28F, 0, 8, .check_relay = true},
     {0x3D4, 0, 8, .check_relay = true},
     {0x1D8, 0, 8, .check_relay = true},
  };


  // CAN messages for OP to Flexray board
  // 0x1F0 = LkasCmd, 0x1F1 = ACC
  static const CanMsg LANDROVER_FLEXRAY_TX_MSGS[] = {
     {0x1F0, 1, 8, .check_relay = false},
     {0x1F9, 1, 8, .check_relay = false},
     {0x1FC, 1, 8, .check_relay = false},
     {0x1BE, 0, 8, .check_relay = true, .disable_static_blocking = true}, // check for relay
  };


  static const RxCheck landrover_flexray_rx_checks[] = {
    {.msg = {{0x24, 0, 8, 15U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // LKAS_btn 
#ifndef FLEXRAY_USE_PSCM_OUT
    {.msg = {{0x56, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
#else
    {.msg = {{0x32, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // PSCM_Out (angleTorque)
#endif
    {.msg = {{0x11, 0, 8, 25U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},    // Speed Info02 
    {.msg = {{0x189, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // GasPedal (gas pedal)
    {.msg = {{0x84, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},    // StopAndGo (brakes)
    {.msg = {{258, 0, 8, 25U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},     // CruiseInfo (cruise state)
    {.msg = {{0x1FB, 1, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // Bench HUD; checked in RX hook
  };


  const uint16_t defender_linked_param = 1U | 2U | 4U;
  safety.landrover.landrover_defender_acc_linked = GET_FLAG(param, 4U);
  safety.landrover.landrover_defender_uem = !GET_FLAG(param, 8U);
  const bool invalid_uem = GET_FLAG(param, 8U) && !safety.landrover.landrover_defender_acc_linked;
  const bool invalid_linked = safety.landrover.landrover_defender_acc_linked &&
                              (param != defender_linked_param) && (param != (defender_linked_param | 8U));
  if (!invalid_uem && !invalid_linked) {
    safety.landrover.landrover_flexray_harness = GET_FLAG(param, LANDROVER_PARAM_FLEXRAY_HARNESS);
    safety.landrover.landrover_cruise_hud_bench = safety.landrover.landrover_flexray_harness && GET_FLAG(param, LANDROVER_PARAM_CRUISE_HUD_BENCH);
    safety.landrover.landrover_hud_state = LANDROVER_HUD_UNKNOWN;
    safety.landrover.landrover_hud_received = 0U;
    safety.landrover.landrover_hud_counter = 0U;
    safety.landrover.landrover_hud_counter_valid = false;
    safety.landrover.landrover_hud_transport_valid = false;
    safety.landrover.landrover_lkas_button_received = 0U;
    safety.landrover.adas_input_mask = 0U;
    safety.landrover.adas_counter_seen = false;
    safety.landrover.byte_build14 = false;
    safety.landrover.warning_build15 = false;
    safety.landrover.byte_park = false;
    safety.landrover.byte_gas = true;
    safety.landrover.byte_brake = true;
    safety.landrover.byte_counter_seen = false;
    safety.landrover.byte_counter = 0U;
    safety.landrover.byte_received_ts = 0U;
    safety.landrover.byte_token_seen = false;
    safety.landrover.byte_token = 0U;
    safety.landrover.byte_active_ts = 0U;
    safety.landrover.byte_neutral_ts = 0U;
    safety.landrover.byte_settings = 0U;
    landrover_byte_withdraw();
    landrover_adas_withdraw();
    landrover_reset_lkas_button();

    safety.landrover.landrover_rr_mads = (param == rr_mads_param) || (param == (rr_mads_param | ((uint16_t)1U << 11)));
    safety.landrover.landrover_rr_disengage_on_gas = param == (rr_param | ((uint16_t)1U << 12));
    safety.landrover.landrover_rr_stock_heartbeat = safety.landrover.landrover_rr_disengage_on_gas || (param == (rr_param | ((uint16_t)1U << 13)));
    safety.landrover.landrover_rr2017 = (param == rr_param) || safety.landrover.landrover_rr_mads || safety.landrover.landrover_rr_stock_heartbeat;
    safety.landrover.landrover_rr_host_engaged = false;
    safety.landrover.landrover_rr_acc_off_seen = false;
    safety.landrover.landrover_rr_heartbeat_seen = false;
    safety.landrover.landrover_rr_acc_fresh_seen = false;
    safety.landrover.landrover_rr_acc_off = false;
    safety.landrover.landrover_rr_cancel_armed = false;
    safety.landrover.landrover_rr_camera_seen = false;
    safety.landrover.landrover_rr_camera_progress = false;

    if (safety.landrover.landrover_rr2017) {
      ret = BUILD_SAFETY_CFG(landrover_rr_rx_checks, LANDROVER_TX_MSGS);
      ret.mads_button_only = safety.landrover.landrover_rr_mads && GET_FLAG(param, ((uint16_t)1U << 11));
      if (!safety.landrover.landrover_rr_mads) {
        ret.rx_checks_len -= 1;  // The final CANCEL check belongs to the RR MADS profile.
      }
      mads_set_alternative_experience(&safety_setup.alternative_experience);
      if (safety.landrover.landrover_rr_mads) {
        // Require a new host heartbeat after entering this safety profile.
        safety.heartbeat_engaged_mads = false;
        safety.heartbeat_engaged_mads_mismatches = 0U;
      }
    } else if (safety.landrover.landrover_flexray_harness) {
      ret = BUILD_SAFETY_CFG(landrover_flexray_rx_checks, LANDROVER_FLEXRAY_TX_MSGS);
      ret.mads_button_only = safety.landrover.landrover_cruise_hud_bench;
      if (!safety.landrover.landrover_cruise_hud_bench) {
        ret.rx_checks_len--;  // The final HUD check belongs only to the bench mode.
      }
    } else {
      // No configured harness or RR profile: leave all message permissions empty.
    }
  }
  return ret;
}

static const safety_hooks landrover_hooks = {
  .init = landrover_init,
  .rx = landrover_rx_hook,
  .rx_observer = landrover_adas_observe,
  .tx = landrover_tx_hook,
  .get_checksum = landrover_get_checksum,
  .compute_checksum = landrover_compute_checksum,
};

// Health and heartbeat are outside RX/TX hooks, so run them on both copies too.
static inline bool landrover_get_lateral_ready(void) {
  safety_ts = microsecond_timer_get();
  bool ready[2];
  SafetyCopy *copies[2] = {&safety_b, &safety_a};
  for (unsigned int i = 0U; i < 2U; i++) {
    current_copy = copies[i];
    ready[i] = safety.controls_allowed || safety.controls_allowed_lateral;
    if ((safety_setup.current_safety_mode == SAFETY_LANDROVER) && safety.landrover.landrover_rr2017) {
      ready[i] = landrover_rr_steering_ready();
    }
    if ((safety_setup.current_safety_mode == SAFETY_LANDROVER) && safety.landrover.landrover_defender_acc_linked) {
      ready[i] = landrover_defender_steering_ready();
    }
  }
  return safety_redundancy_check((ready[0] == ready[1]) && safety_states_equal()) && ready[1];
}

static inline void landrover_safety_heartbeat(bool engaged, bool engaged_mads) {
  safety_ts = microsecond_timer_get();
  safety_heartbeat(engaged);
  SafetyCopy *copies[2] = {&safety_b, &safety_a};
  for (unsigned int i = 0U; i < 2U; i++) {
    current_copy = copies[i];
    if ((safety_setup.current_safety_mode == SAFETY_LANDROVER) && safety.landrover.landrover_rr_mads) {
      landrover_rr_receive_heartbeat(engaged_mads);
    } else if ((safety_setup.current_safety_mode == SAFETY_LANDROVER) && safety.landrover.landrover_rr_stock_heartbeat) {
      landrover_rr_receive_heartbeat(engaged);
    } else {
      safety.heartbeat_engaged_mads = engaged_mads;
    }
  }
  (void)safety_redundancy_check(safety_states_equal());
}
