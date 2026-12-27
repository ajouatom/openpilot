#pragma once

#include "safety_declarations.h"
#include "safety_tesla_turn_signals.h"
#include "safety_tesla_speed_sync.h"

static bool tesla_longitudinal = false;
static bool tesla_stock_aeb = false;
static bool tesla_auto_speed_limit = false;
static bool tesla_speed_button_rx_template_valid = false;
static uint8_t tesla_speed_button_rx_template[8] = {0U};
static uint32_t tesla_speed_button_rx_timestamp = 0U;
static bool tesla_speed_button_last_tx_valid = false;
static uint32_t tesla_speed_button_last_tx_timestamp = 0U;

// FSD 14 support: flips ANGLE_CONTROL and LANE_KEEP_ASSIST control types
static bool tesla_fsd_14 = false;

// Stock steering control (LDA/ELDA/Autopark) conflict detection
static bool tesla_stock_steering_control = false;
static bool tesla_stock_steering_control_prev = false;

// Summon/Autopark state: block openpilot messages when active
static bool tesla_summon = false;
static bool tesla_summon_prev = false;

static int tesla_get_steer_ctrl_type(const int ctrl_type) {
  // Returns the flipped control type for FSD 14 vehicles
  int steer_ctrl_type = ctrl_type;
  if (tesla_fsd_14) {
    if (ctrl_type == 1) {
      steer_ctrl_type = 2;
    } else if (ctrl_type == 2) {
      steer_ctrl_type = 1;
    }
  }
  return steer_ctrl_type;
}

static void tesla_rx_hook(const CANPacket_t *to_push) {
  tesla_turn_rx(to_push);
  tesla_sync_rx(to_push);
  int bus = GET_BUS(to_push);
  int addr = GET_ADDR(to_push);

  if (bus == 0) {
    // Steering angle: (0.1 * val) - 819.2 in deg.
    if (addr == 0x370) {
      // Store it 1/10 deg to match steering request
      int angle_meas_new = (((GET_BYTE(to_push, 4) & 0x3FU) << 8) | GET_BYTE(to_push, 5)) - 8192U;
      update_sample(&angle_meas, angle_meas_new);
    }

    // Vehicle speed
    if (addr == 0x257) {
      // Vehicle speed: ((val * 0.08) - 40) / MS_TO_KPH
      float speed = ((((GET_BYTE(to_push, 2) << 4) | (GET_BYTE(to_push, 1) >> 4)) * 0.08) - 40) / 3.6;
      UPDATE_VEHICLE_SPEED(speed);
    }

    // Gas pressed
    if (addr == 0x118) {
      gas_pressed = (GET_BYTE(to_push, 4) != 0U);
    }

    // Brake pressed
    if (addr == 0x145) {
      brake_pressed = ((GET_BYTE(to_push, 3) >> 5) & 0x03U) == 2U;
    }

    // Cruise state
    if (addr == 0x286) {
      // Autopark/Summon state
      int autopark_state = (GET_BYTE(to_push, 3) >> 1) & 0x0FU;  // DI_autoparkState
      bool tesla_summon_now = (autopark_state == 3) ||  // ACTIVE
                              (autopark_state == 4) ||  // COMPLETE
                              (autopark_state == 9);    // SELFPARK_STARTED

      // Only consider rising edges while controls are not allowed
      if (tesla_summon_now && !tesla_summon_prev && !cruise_engaged_prev) {
        tesla_summon = true;
      }
      if (!tesla_summon_now) {
        tesla_summon = false;
      }
      tesla_summon_prev = tesla_summon_now;

      int cruise_state = (GET_BYTE(to_push, 1) >> 4) & 0x07U;
      bool cruise_engaged = (cruise_state == 2) ||  // ENABLED
                            (cruise_state == 3) ||  // STANDSTILL
                            (cruise_state == 4) ||  // OVERRIDE
                            (cruise_state == 6) ||  // PRE_FAULT
                            (cruise_state == 7);    // PRE_CANCEL

      cruise_engaged = cruise_engaged && !tesla_summon;
      vehicle_moving = cruise_state != 3; // STANDSTILL
      pcm_cruise_check(cruise_engaged);
    }
  }

  if (bus == 2) {
    if (tesla_longitudinal && (addr == 0x2b9)) {
      // "AEB_ACTIVE"
      tesla_stock_aeb = (GET_BYTE(to_push, 2) & 0x03U) == 1U;
    }

    // DAS_steeringControl: detect stock steering control (LDA, ELDA, Autopark)
    if (addr == 0x488) {
      int steering_control_type = GET_BYTE(to_push, 2) >> 6;
      bool tesla_stock_steering_control_now = steering_control_type != 0;  // any non-NONE

      // Always respect the DAS's steering commands, including emergency evasive steering.
      // Without this, openpilot would block the emergency steering from reaching the EPAS.
      if (tesla_stock_steering_control_now && !tesla_stock_steering_control_prev) {
        tesla_stock_steering_control = true;
      }
      if (!tesla_stock_steering_control_now) {
        tesla_stock_steering_control = false;
      }
      tesla_stock_steering_control_prev = tesla_stock_steering_control_now;
    }
  }

  if (bus == 1) {
    // Only a current, genuine idle right-wheel frame may be used as a TX
    // template. This prevents synthesizing vehicle-bus controls.
    if ((addr == 0x3C2U) && (GET_LEN(to_push) == 8U) &&
        ((GET_BYTE(to_push, 0) & 0x03U) == 1U) && ((GET_BYTE(to_push, 3) & 0x3FU) == 0U)) {
      for (int i = 0; i < 8; i++) {
        tesla_speed_button_rx_template[i] = GET_BYTE(to_push, i);
      }
      tesla_speed_button_rx_template_valid = true;
      tesla_speed_button_rx_timestamp = microsecond_timer_get();
    }
  }

  generic_rx_checks((addr == 0x488) && (bus == 0));  // DAS_steeringControl
  generic_rx_checks((addr == 0x27d) && (bus == 0));  // APS_eacMonitor

  if (tesla_longitudinal) {
    generic_rx_checks((addr == 0x2b9) && (bus == 0));
  }
}


static bool tesla_tx_hook(const CANPacket_t *to_send) {
  const AngleSteeringLimits TESLA_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10,
    .angle_rate_up_lookup = {
      {0., 5., 25.},
      {2.5, 1.5, 0.2}
    },
    .angle_rate_down_lookup = {
      {0., 5., 25.},
      {5., 2.0, 0.3}
    },
  };

  const LongitudinalLimits TESLA_LONG_LIMITS = {
    .max_accel = 425,       // 2 m/s^2
    .min_accel = 288,       // -3.48 m/s^2
    .inactive_accel = 375,  // 0. m/s^2
  };

  bool tx = true;
  int addr = GET_ADDR(to_send);
  bool violation = false;

  // Don't send any messages when Summon is active
  if (tesla_summon) {
    violation = true;
  }

  if (addr == 0x3E9) {
    if (violation || !tesla_turn_tx(to_send)) {
      violation = true;
    }
  }

  // Steering control: (0.1 * val) - 1638.35 in deg.
  if (addr == 0x488) {
    // We use 1/10 deg as a unit here
    int raw_angle_can = ((GET_BYTE(to_send, 0) & 0x7FU) << 8) | GET_BYTE(to_send, 1);
    int desired_angle = raw_angle_can - 16384;
    int steer_control_type = GET_BYTE(to_send, 2) >> 6;
    const int angle_ctrl_type = tesla_get_steer_ctrl_type(1);
    const int lkas_ctrl_type = tesla_get_steer_ctrl_type(2);
    bool steer_control_enabled = (steer_control_type == angle_ctrl_type) ||  // ANGLE_CONTROL
                                 (steer_control_type == lkas_ctrl_type);     // LANE_KEEP_ASSIST

    if (steer_angle_cmd_checks(desired_angle, steer_control_enabled, TESLA_STEERING_LIMITS)) {
      violation = true;
    }

    bool valid_steer_control_type = (steer_control_type == 0) ||                // NONE
                                    (steer_control_type == angle_ctrl_type) ||  // ANGLE_CONTROL
                                    (steer_control_type == lkas_ctrl_type);     // LANE_KEEP_ASSIST
    if (!valid_steer_control_type) {
      violation = true;
    }

    if (tesla_stock_steering_control) {
      // Don't allow any steering commands when stock steering control is active (LDA, ELDA, Autopark)
      violation = true;
    }
  }

  // DAS_control: longitudinal control message
  if (addr == 0x2b9) {
    // No AEB events may be sent by openpilot
    int aeb_event = GET_BYTE(to_send, 2) & 0x03U;
    if (aeb_event != 0) {
      violation = true;
    }

    // Don't send long/cancel messages when the stock AEB system is active
    if (tesla_stock_aeb) {
      violation = true;
    }

    int raw_accel_max = ((GET_BYTE(to_send, 6) & 0x1FU) << 4) | (GET_BYTE(to_send, 5) >> 4);
    int raw_accel_min = ((GET_BYTE(to_send, 5) & 0x0FU) << 5) | (GET_BYTE(to_send, 4) >> 3);
    int acc_state = GET_BYTE(to_send, 1) >> 4;

    if (tesla_longitudinal) {
      // Prevent both acceleration from being negative, as this could cause the car to reverse after coming to standstill
      if ((raw_accel_max < TESLA_LONG_LIMITS.inactive_accel) && (raw_accel_min < TESLA_LONG_LIMITS.inactive_accel)) {
        violation = true;
      }

      // Don't allow any acceleration limits above the safety limits
      violation |= (raw_accel_max > TESLA_LONG_LIMITS.max_accel) || (raw_accel_max < TESLA_LONG_LIMITS.min_accel);
      violation |= (raw_accel_min > TESLA_LONG_LIMITS.max_accel) || (raw_accel_min < TESLA_LONG_LIMITS.min_accel);
      // Tesla's zero acceleration is encoded as 375, not 0. TX must never grant controls.
      violation |= !get_longitudinal_allowed() && ((raw_accel_max != TESLA_LONG_LIMITS.inactive_accel) ||
                                                  (raw_accel_min != TESLA_LONG_LIMITS.inactive_accel));
    } else {
      // does allowing cancel here disrupt stock AEB? TODO: find out and add safety or remove comment
      // Can only send cancel longitudinal messages when not controlling longitudinal
      if (acc_state != 13) {  // ACC_CANCEL_GENERIC_SILENT
        violation = true;
      }

      // No actuation is allowed when not controlling longitudinal
      if ((raw_accel_max != TESLA_LONG_LIMITS.inactive_accel) || (raw_accel_min != TESLA_LONG_LIMITS.inactive_accel)) {
        violation = true;
      }
    }
  }

  if (addr == 0x213U) {
    if (violation || !tesla_sync_cmd_tx(to_send, tesla_stock_aeb, tesla_summon, tesla_stock_steering_control)) {
      violation = true;
    }
  }

  if (addr == 0x3C2U) {
    if (tesla_sync_enabled) {
      if (violation || !tesla_sync_tx(to_send, tesla_stock_aeb, tesla_summon, tesla_stock_steering_control)) {
        violation = true;
      }
    } else {
      const uint8_t tick = GET_BYTE(to_send, 3) & 0x3FU;
      const bool tick_allowed = (tick == 1U) || (tick == 0x3FU);
      bool template_matches = tesla_speed_button_rx_template_valid;
      for (int i = 0; i < 8; i++) {
        if (i == 3) {
          template_matches &= (GET_BYTE(to_send, i) & 0xC0U) == (tesla_speed_button_rx_template[i] & 0xC0U);
        } else {
          template_matches &= GET_BYTE(to_send, i) == tesla_speed_button_rx_template[i];
        }
      }
      const uint32_t now = microsecond_timer_get();
      const bool template_fresh = get_ts_elapsed(now, tesla_speed_button_rx_timestamp) <= 1500000U;
      const bool rate_allowed = !tesla_speed_button_last_tx_valid ||
                                (get_ts_elapsed(now, tesla_speed_button_last_tx_timestamp) >= 250000U);
      if (!(tesla_auto_speed_limit && controls_allowed && tick_allowed && template_matches && template_fresh && rate_allowed)) {
        violation = true;
      } else {
        tesla_speed_button_last_tx_valid = true;
        tesla_speed_button_last_tx_timestamp = now;
      }
    }
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static int tesla_fwd_hook(CANPacket_t* to_send) {
  const int bus_num = GET_BUS(to_send);
  const int addr = GET_ADDR(to_send);

  int bus_fwd = -1;

  if (bus_num == 0) {
    // Party to autopilot
    bus_fwd = 2;
  }

  if (bus_num == 2) {
    bool block_msg = false;

    if (!tesla_summon) {
      // APS_eacMonitor
      if (addr == 0x27d) {
        block_msg = true;
      }

      // DAS_steeringControl: block when no stock steering conflict
      if ((addr == 0x488) && !tesla_stock_steering_control) {
        block_msg = true;
      }

      // DAS_control
      if (tesla_longitudinal && (addr == 0x2b9) && !tesla_stock_aeb) {
        block_msg = true;
      }
    }

    if (!block_msg) {
      bus_fwd = 0;
    }
  }

  return bus_fwd;
}

static safety_config tesla_init(uint16_t param) {

  static const CanMsg TESLA_M3_Y_TX_MSGS[] = {
    {0x488, 0, 4},  // DAS_steeringControl
    {0x2b9, 0, 8},  // DAS_control
    {0x27D, 0, 3},  // APS_eacMonitor
    {0x3E9, 1, 8},  // DAS_bodyControls, separately gated by AUTO_TURN_SIGNALS
  };
  static const CanMsg TESLA_M3_Y_AUTO_SPEED_TX_MSGS[] = {
    {0x488, 0, 4},  // DAS_steeringControl
    {0x2b9, 0, 8},  // DAS_control
    {0x27D, 0, 3},  // APS_eacMonitor
    {0x3C2, 1, 8},  // VCLEFT_switchStatus
    {0x3E9, 1, 8},  // DAS_bodyControls, separately gated by AUTO_TURN_SIGNALS
  };
  static const CanMsg TESLA_M3_Y_SPEED_SYNC_TX_MSGS[] = {
    {0x488, 0, 4},  // DAS_steeringControl
    {0x2b9, 0, 8},  // DAS_control
    {0x27D, 0, 3},  // APS_eacMonitor
    {0x213, 1, 3},  // UI_cruiseControl, gated by TESLA_FLAG_SPEED_SYNC
    {0x3C2, 1, 8},  // VCLEFT_switchStatus, gated by TESLA_FLAG_SPEED_SYNC
    {0x3E9, 1, 8},  // DAS_bodyControls, separately gated by AUTO_TURN_SIGNALS
  };

  const uint16_t TESLA_FLAG_FSD_14 = 2;
  const uint16_t TESLA_FLAG_AUTO_SPEED_LIMIT = 4;
  const uint16_t TESLA_FLAG_HW4_GEN2 = 16;
  const bool tesla_hw4_gen2 = GET_FLAG(param, TESLA_FLAG_HW4_GEN2);
  tesla_fsd_14 = GET_FLAG(param, TESLA_FLAG_FSD_14);
  tesla_auto_speed_limit = GET_FLAG(param, TESLA_FLAG_AUTO_SPEED_LIMIT);
  tesla_auto_turn_signals = GET_FLAG(param, 8U);
  tesla_turn_template_valid = false;
  tesla_turn_direction = 0U;
  tesla_turn_count = 0U;
  tesla_turn_template_ts = 0U;
  tesla_turn_started = 0U;
  tesla_turn_cancel_count = 0U;
  tesla_turn_cancel_started = 0U;

  tesla_longitudinal = false;
#ifdef ALLOW_DEBUG
  const int TESLA_FLAG_LONGITUDINAL_CONTROL = 1;
  tesla_longitudinal = GET_FLAG(param, TESLA_FLAG_LONGITUDINAL_CONTROL);
#endif
  tesla_sync_configure(param, tesla_longitudinal, tesla_hw4_gen2);

  tesla_stock_aeb = false;
  tesla_stock_steering_control = false;
  tesla_stock_steering_control_prev = false;
  tesla_speed_button_rx_template_valid = false;
  tesla_speed_button_rx_timestamp = 0U;
  tesla_speed_button_last_tx_valid = false;
  tesla_speed_button_last_tx_timestamp = 0U;
  // we used to assume Summon on startup; instead we tolerate a short
  // window without TX (DI_state comes at 10 Hz). Panda safety will
  // reject TX until the first DI_state message clears tesla_summon.
  tesla_summon = false;
  tesla_summon_prev = false;

  static RxCheck tesla_model3_y_rx_checks[] = {
    {.msg = {{0x2b9, 2, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 25U}, { 0 }, { 0 }}},   // DAS_control
    {.msg = {{0x257, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 50U}, { 0 }, { 0 }}},   // DI_speed (speed in kph)
    {.msg = {{0x370, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 100U}, { 0 }, { 0 }}},  // EPAS3S_internalSAS (steering angle)
    {.msg = {{0x118, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 100U}, { 0 }, { 0 }}},  // DI_systemStatus (gas pedal)
    {.msg = {{0x145, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 50U}, { 0 }, { 0 }}},   // ESP_status (brakes)
    {.msg = {{0x286, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 10U}, { 0 }, { 0 }}},   // DI_state (acc state)
    {.msg = {{0x311, 0, 7, .ignore_checksum = true, .ignore_counter = true,.frequency = 10U}, { 0 }, { 0 }}},   // UI_warning (blinkers, buckle switch & doors)
  };

  static RxCheck tesla_model3_y_rx_checks_gen2[] = {
    {.msg = {{0x1e5, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 100U}, { 0 }, { 0 }}},  // VehicleStatus replaces UI_warning
    {.msg = {{0x2b9, 2, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 25U}, { 0 }, { 0 }}},   // DAS_control
    {.msg = {{0x257, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 50U}, { 0 }, { 0 }}},   // DI_speed
    {.msg = {{0x370, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 100U}, { 0 }, { 0 }}},  // EPAS3S_internalSAS
    {.msg = {{0x118, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 100U}, { 0 }, { 0 }}},  // DI_systemStatus
    {.msg = {{0x145, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 50U}, { 0 }, { 0 }}},   // ESP_status
    {.msg = {{0x286, 0, 8, .ignore_checksum = true, .ignore_counter = true,.frequency = 10U}, { 0 }, { 0 }}},   // DI_state
  };

  if (tesla_hw4_gen2) {
    if (tesla_sync_enabled) {
      return BUILD_SAFETY_CFG(tesla_model3_y_rx_checks_gen2, TESLA_M3_Y_SPEED_SYNC_TX_MSGS);
    }
    if (tesla_longitudinal && tesla_auto_speed_limit) {
      return BUILD_SAFETY_CFG(tesla_model3_y_rx_checks_gen2, TESLA_M3_Y_AUTO_SPEED_TX_MSGS);
    }
    return BUILD_SAFETY_CFG(tesla_model3_y_rx_checks_gen2, TESLA_M3_Y_TX_MSGS);
  }
  if (tesla_sync_enabled) {
    return BUILD_SAFETY_CFG(tesla_model3_y_rx_checks, TESLA_M3_Y_SPEED_SYNC_TX_MSGS);
  }
  if (tesla_longitudinal && tesla_auto_speed_limit) {
    return BUILD_SAFETY_CFG(tesla_model3_y_rx_checks, TESLA_M3_Y_AUTO_SPEED_TX_MSGS);
  }
  return BUILD_SAFETY_CFG(tesla_model3_y_rx_checks, TESLA_M3_Y_TX_MSGS);
}

const safety_hooks tesla_hooks = {
  .init = tesla_init,
  .rx = tesla_rx_hook,
  .tx = tesla_tx_hook,
  .fwd = tesla_fwd_hook,
};
