#ifndef SAFETY_MODES_LANDROVER_DECLARATIONS_H
#define SAFETY_MODES_LANDROVER_DECLARATIONS_H

// Brand state participates in the upstream redundant safety copies.
typedef struct {
  bool landrover_flexray_harness;
  bool landrover_cruise_hud_bench;
  bool landrover_defender_acc_linked;
  bool landrover_defender_uem;
  bool landrover_defender_link_session;
  bool landrover_lkas_button_on;
  bool landrover_rr2017;
  bool landrover_rr_mads;
  bool landrover_rr_stock_heartbeat;
  bool landrover_rr_disengage_on_gas;
  bool landrover_rr_host_engaged;
  bool landrover_rr_acc_off_seen;
  bool landrover_rr_heartbeat_seen;
  uint32_t landrover_rr_heartbeat_ts;
  bool landrover_rr_acc_fresh_seen;
  bool landrover_rr_acc_off;
  uint32_t landrover_rr_acc_off_since_ts;
  uint32_t landrover_rr_acc_ts;
  bool landrover_rr_cancel_armed;
  uint32_t landrover_rr_cancel_ts;
  bool landrover_rr_camera_seen;
  bool landrover_rr_camera_progress;
  uint8_t landrover_rr_camera_counter;
  uint32_t landrover_rr_camera_words[2];
  uint32_t landrover_rr_camera_progress_ts;
  uint8_t landrover_hud_state;
  uint8_t landrover_hud_counter;
  bool landrover_hud_counter_valid;
  bool landrover_hud_transport_valid;
  uint32_t landrover_hud_received;
  bool landrover_lkas_button_armed;
  uint32_t landrover_lkas_button_received;
  uint32_t adas_input_ts[7];
  uint32_t adas_press_ts;
  uint32_t adas_tx_ts;
  uint8_t adas_input_mask;
  bool adas_drive;
  bool adas_wheels_stopped[2];
  bool adas_build13;
  bool adas_neutral;
  bool adas_released;
  bool adas_pressed;
  bool adas_active;
  uint8_t adas_token;
  bool runtime_token_seen;
  uint8_t runtime_token;
  bool adas_counter_seen;
  uint8_t adas_counter;
} LandroverSafetyState;

#endif
