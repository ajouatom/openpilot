#pragma once

// Tesla SpeedSync safety gate:
// Allows set-speed steps on vehicle bus 1 via UI_cruiseControl (0x213, 3B) or
// VCLEFT_switchStatus (0x3C2, 8B) only when longitudinal control and
// TESLA_FLAG_SPEED_SYNC (32) are both enabled.
// Never grants press, tilt, stalk, gear, or steering authority.

#define TESLA_FLAG_SPEED_SYNC 32U
#define TESLA_SYNC_PENDING_TIMEOUT_US 800000U
#define TESLA_SYNC_TOKENS_MAX 30U
#define TESLA_SYNC_TOKEN_REFILL_US 1000000U
#define TESLA_SYNC_UI_FRESH_US 1200000U
#define TESLA_SYNC_SCROLL_QUIET_US 300000U
#define TESLA_SYNC_CMD_SPACING_US 15000U

static bool tesla_sync_enabled = false;
static bool tesla_sync_hw4_gen2 = false;
static bool tesla_sync_seen = false;
static bool tesla_sync_di_seen = false;
static bool tesla_sync_di_valid = false;
static uint8_t tesla_sync_di_counter = 0U;
static bool tesla_sync_neutral = false;
static bool tesla_sync_blocked = false;
static bool tesla_sync_pending = false;
static bool tesla_sync_drive = false;
static bool tesla_sync_occupant = false;
static bool tesla_sync_native_active = false;
static uint8_t tesla_sync_template[8] = {0U};
static uint32_t tesla_sync_wheel_ts = 0U;
static uint32_t tesla_sync_di_ts = 0U;
static uint32_t tesla_sync_last_template = 0U;
static uint32_t tesla_sync_sent_ts = 0U;
static unsigned int tesla_sync_steps = 0U;
static unsigned int tesla_sync_tokens = TESLA_SYNC_TOKENS_MAX;
static uint32_t tesla_sync_refill_ts = 0U;
static int tesla_sync_speed = 0;
static unsigned int tesla_sync_units = 0U;
static unsigned int tesla_sync_sent_units = 0U;

static bool tesla_sync_ui_seen = false;
static uint8_t tesla_sync_ui[3] = {0U};
static uint32_t tesla_sync_ui_ts = 0U;
static uint32_t tesla_sync_scroll_ts = 0U;
static bool tesla_sync_scroll_seen = false;
static bool tesla_sync_cmd_asserted = false;
static bool tesla_sync_cmd_sent = false;
static uint32_t tesla_sync_cmd_ts = 0U;
static uint32_t tesla_sync_drive_ts = 0U;
static uint32_t tesla_sync_occupant_ts = 0U;

static bool tesla_sync_msg_valid(const CANPacket_t *msg, int addr, int bus) {
  return (GET_ADDR(msg) == addr) && (GET_BUS(msg) == bus) &&
         !msg->extended && !msg->returned && !msg->rejected;
}

static bool tesla_sync_wheel_neutral(const CANPacket_t *msg) {
  const uint8_t d0 = GET_BYTE(msg, 0);
  const uint8_t d1 = GET_BYTE(msg, 1);
  const uint8_t d2 = GET_BYTE(msg, 2);
  const uint8_t d3 = GET_BYTE(msg, 3);
  const uint8_t d4 = GET_BYTE(msg, 4);
  return ((d0 & 3U) == 1U) &&
         (((d0 >> 3U) & 3U) == 1U) && (((d0 >> 5U) & 3U) == 1U) &&
         ((d1 & 3U) == 1U) && (((d1 >> 2U) & 3U) == 1U) &&
         (((d1 >> 4U) & 3U) == 1U) && (((d1 >> 6U) & 3U) == 1U) &&
         ((d2 & 63U) == 0U) && ((d3 & 63U) == 0U) && ((d4 & 15U) == 0U);
}

static void tesla_sync_configure(uint16_t param, bool longitudinal, bool hw4_gen2) {
  tesla_sync_enabled = longitudinal && GET_FLAG(param, TESLA_FLAG_SPEED_SYNC);
  tesla_sync_hw4_gen2 = hw4_gen2;
  tesla_sync_seen = false;
  tesla_sync_di_seen = false;
  tesla_sync_di_valid = false;
  tesla_sync_di_counter = 0U;
  tesla_sync_neutral = false;
  tesla_sync_blocked = false;
  tesla_sync_pending = false;
  tesla_sync_drive = false;
  tesla_sync_occupant = false;
  tesla_sync_native_active = false;
  tesla_sync_wheel_ts = 0U;
  tesla_sync_di_ts = 0U;
  tesla_sync_last_template = 0U;
  tesla_sync_sent_ts = 0U;
  tesla_sync_steps = 0U;
  tesla_sync_tokens = TESLA_SYNC_TOKENS_MAX;
  tesla_sync_refill_ts = microsecond_timer_get();
  tesla_sync_speed = 0;
  tesla_sync_units = 0U;
  tesla_sync_sent_units = 0U;
  tesla_sync_ui_seen = false;
  tesla_sync_ui_ts = 0U;
  tesla_sync_scroll_seen = false;
  tesla_sync_scroll_ts = 0U;
  tesla_sync_cmd_asserted = false;
  tesla_sync_cmd_sent = false;
  tesla_sync_cmd_ts = 0U;
  tesla_sync_drive_ts = 0U;
  tesla_sync_occupant_ts = 0U;
}

static void tesla_sync_refill(uint32_t now) {
  uint32_t elapsed = get_ts_elapsed(now, tesla_sync_refill_ts);
  while ((tesla_sync_tokens < TESLA_SYNC_TOKENS_MAX) && (elapsed >= TESLA_SYNC_TOKEN_REFILL_US)) {
    tesla_sync_tokens++;
    elapsed -= TESLA_SYNC_TOKEN_REFILL_US;
    tesla_sync_refill_ts += TESLA_SYNC_TOKEN_REFILL_US;
  }
  if (tesla_sync_tokens >= TESLA_SYNC_TOKENS_MAX) {
    tesla_sync_refill_ts = now;
  }
}

static void tesla_sync_rx(const CANPacket_t *msg) {
  if (!tesla_sync_enabled) {
    return;
  }

  if (tesla_sync_msg_valid(msg, 0x3C2, 1)) {
    if (GET_LEN(msg) != 8U) {
      tesla_sync_seen = false;
    } else {
      const unsigned int mux = GET_BYTE(msg, 0) & 3U;
      if ((mux == 2U) || (mux == 3U)) {
        tesla_sync_seen = false;
        tesla_sync_neutral = false;
      } else if (mux == 1U) {
        tesla_sync_seen = true;
        tesla_sync_wheel_ts = microsecond_timer_get();
        tesla_sync_neutral = tesla_sync_wheel_neutral(msg);
        if ((GET_BYTE(msg, 3) & 63U) != 0U) {
          tesla_sync_scroll_seen = true;
          tesla_sync_scroll_ts = tesla_sync_wheel_ts;
        }
        if (tesla_sync_neutral) {
          for (int i = 0; i < 8; i++) {
            tesla_sync_template[i] = GET_BYTE(msg, i);
          }
        }
      } else {
        // mux 0 carries no right-wheel scroll state
      }
    }
  }

  if (tesla_sync_msg_valid(msg, 0x213, 1)) {
    if (GET_LEN(msg) != 3U) {
      tesla_sync_ui_seen = false;
      tesla_sync_cmd_asserted = false;
      return;
    }
    const uint8_t b0 = GET_BYTE(msg, 0);
    const uint8_t b1 = GET_BYTE(msg, 1);
    const uint8_t checksum = (uint8_t)(b0 + b1 + 0x15U);
    tesla_sync_ui_seen = GET_BYTE(msg, 2) == checksum;
    if (tesla_sync_ui_seen) {
      tesla_sync_ui[0] = b0;
      tesla_sync_ui[1] = b1;
      tesla_sync_ui[2] = GET_BYTE(msg, 2);
      tesla_sync_ui_ts = microsecond_timer_get();
      if ((b0 & 7U) != 0U) {
        tesla_sync_cmd_asserted = false;
      }
    }
  }

  if (tesla_sync_msg_valid(msg, 0x118, 0)) {
    tesla_sync_drive = (GET_LEN(msg) == 8U) && (((GET_BYTE(msg, 2) >> 5U) & 7U) == 4U);
    tesla_sync_drive_ts = microsecond_timer_get();
  }

  if (!tesla_sync_hw4_gen2 && tesla_sync_msg_valid(msg, 0x311, 0)) {
    tesla_sync_occupant = (GET_LEN(msg) == 7U) && GET_BIT(msg, 13U) && !GET_BIT(msg, 28U);
    tesla_sync_occupant_ts = microsecond_timer_get();
  }

  if (tesla_sync_hw4_gen2 && tesla_sync_msg_valid(msg, 0x1E5, 0)) {
    tesla_sync_occupant = (GET_LEN(msg) == 8U) && GET_BIT(msg, 18U);
    tesla_sync_occupant_ts = microsecond_timer_get();
  }

  if (tesla_sync_msg_valid(msg, 0x286, 0)) {
    if (GET_LEN(msg) != 8U) {
      tesla_sync_di_valid = false;
      return;
    }
    unsigned int checksum = 0x88U;
    for (int i = 1; i < 8; i++) {
      checksum += GET_BYTE(msg, i);
    }
    if (GET_BYTE(msg, 0) != (uint8_t)checksum) {
      tesla_sync_di_valid = false;
      return;
    }
    const uint8_t b1 = GET_BYTE(msg, 1);
    const uint8_t b2 = GET_BYTE(msg, 2);
    const uint8_t b3 = GET_BYTE(msg, 3);
    const uint8_t counter = b1 & 15U;
    const bool advancing = !tesla_sync_di_seen || (((counter - tesla_sync_di_counter) & 15U) == 1U);
    tesla_sync_di_counter = counter;
    tesla_sync_di_seen = true;
    tesla_sync_di_valid = advancing;
    if (advancing) {
      const unsigned int state = (b1 >> 4U) & 7U;
      const int speed = (((int)b2) << 1) | ((int)(b1 >> 7U));
      const unsigned int units = b3 & 1U;
      tesla_sync_di_ts = microsecond_timer_get();
      const unsigned int park = (b3 >> 1U) & 15U;
      tesla_sync_native_active = ((state == 2U) || (state == 4U)) && (park != 3U) && (park != 4U) && (park != 9U);
      if ((state == 0U) || (state == 1U)) {
        tesla_sync_pending = false;
        tesla_sync_blocked = false;
        tesla_sync_steps = 0U;
      }
      if (tesla_sync_pending && (units != tesla_sync_sent_units)) {
        tesla_sync_blocked = true;
      }
      if (tesla_sync_pending && (speed != tesla_sync_speed)) {
        tesla_sync_pending = false;
      }
      tesla_sync_speed = speed;
      tesla_sync_units = units;
    }
  }
}

static bool tesla_sync_step_allowed(uint32_t now, bool stock_aeb, bool autopark, bool stock_lkas) {
  if (tesla_sync_pending && (get_ts_elapsed(now, tesla_sync_sent_ts) > TESLA_SYNC_PENDING_TIMEOUT_US)) {
    tesla_sync_pending = false;
  }
  if (tesla_sync_cmd_asserted && (get_ts_elapsed(now, tesla_sync_cmd_ts) > TESLA_SYNC_PENDING_TIMEOUT_US)) {
    tesla_sync_cmd_asserted = false;
  }
  tesla_sync_refill(now);
  return tesla_sync_enabled &&
         controls_allowed && !relay_malfunction &&
         vehicle_moving && !gas_pressed && !brake_pressed && !stock_aeb && !autopark && !stock_lkas &&
         (!tesla_sync_ui_seen || ((tesla_sync_ui[0] & 7U) == 0U)) &&
         (!tesla_sync_scroll_seen || (get_ts_elapsed(now, tesla_sync_scroll_ts) > TESLA_SYNC_SCROLL_QUIET_US)) &&
         tesla_sync_drive && tesla_sync_occupant && tesla_sync_native_active && tesla_sync_di_valid &&
         tesla_sync_seen && tesla_sync_neutral && !tesla_sync_blocked && !tesla_sync_pending && !tesla_sync_cmd_asserted &&
         (tesla_sync_tokens > 0U) && (tesla_sync_speed > 2) && (tesla_sync_speed < 508) &&
         (get_ts_elapsed(now, tesla_sync_drive_ts) <= 250000U) &&
         (get_ts_elapsed(now, tesla_sync_occupant_ts) <= 500000U) &&
         (get_ts_elapsed(now, tesla_sync_wheel_ts) <= 250000U) &&
         (get_ts_elapsed(now, tesla_sync_di_ts) <= 250000U);
}

static bool tesla_sync_cmd_tx(const CANPacket_t *msg, bool stock_aeb, bool autopark, bool stock_lkas) {
  const uint32_t now = microsecond_timer_get();
  const uint8_t b0 = GET_BYTE(msg, 0);
  const uint8_t b1 = GET_BYTE(msg, 1);
  const unsigned int tick = b0 & 7U;
  const uint8_t checksum = (uint8_t)(b0 + b1 + 0x15U);
  bool valid = tesla_sync_enabled && !msg->extended && (GET_ADDR(msg) == 0x213) &&
               (GET_BUS(msg) == 1) && (GET_LEN(msg) == 3U) &&
               tesla_sync_ui_seen && (GET_BYTE(msg, 2) == checksum) &&
               ((b0 & 0xF8U) == (tesla_sync_ui[0] & 0xF8U)) &&
               ((b1 & 0xF0U) == (tesla_sync_ui[1] & 0xF0U));
  if (tick == 0U) {
    valid = valid && tesla_sync_cmd_asserted && (get_ts_elapsed(now, tesla_sync_cmd_ts) <= 100000U);
    if (valid) {
      tesla_sync_cmd_asserted = false;
    }
  } else {
    const bool allowed = tesla_sync_step_allowed(now, stock_aeb, autopark, stock_lkas);
    const bool spacing_ok = !tesla_sync_cmd_sent ||
                            (get_ts_elapsed(now, tesla_sync_cmd_ts) >= TESLA_SYNC_CMD_SPACING_US);
    valid = valid && allowed && (tick <= 4U) && ((b0 & 8U) != 0U) &&
            (get_ts_elapsed(now, tesla_sync_ui_ts) <= TESLA_SYNC_UI_FRESH_US) &&
            spacing_ok;
    if (valid) {
      tesla_sync_cmd_asserted = true;
      tesla_sync_cmd_sent = true;
      tesla_sync_cmd_ts = now;
      // Releasing the UI button does not confirm a change. Both senders
      // wait for DI feedback or timeout before a new request is allowed.
      tesla_sync_pending = true;
      tesla_sync_sent_units = tesla_sync_units;
      tesla_sync_sent_ts = now;
      tesla_sync_tokens--;
    }
  }
  return valid;
}

static bool tesla_sync_tx(const CANPacket_t *msg, bool stock_aeb, bool autopark, bool stock_lkas) {
  const uint32_t now = microsecond_timer_get();
  const bool allowed = tesla_sync_step_allowed(now, stock_aeb, autopark, stock_lkas);
  bool valid = allowed && !msg->extended && (GET_ADDR(msg) == 0x3C2) &&
               (GET_BUS(msg) == 1) && (GET_LEN(msg) == 8U) &&
               ((tesla_sync_steps == 0U) || (tesla_sync_wheel_ts != tesla_sync_last_template));
  const unsigned int ticks = GET_BYTE(msg, 3) & 63U;
  valid = valid && ((ticks == 1U) || (ticks == 63U) || (ticks == 5U) || (ticks == 59U));
  for (int i = 0; i < 8; i++) {
    const uint8_t mask = (i == 3) ? 0xC0U : 0xFFU;
    valid = valid && ((GET_BYTE(msg, i) & mask) == (tesla_sync_template[i] & mask));
  }
  if (valid) {
    tesla_sync_pending = true;
    tesla_sync_sent_units = tesla_sync_units;
    tesla_sync_last_template = tesla_sync_wheel_ts;
    tesla_sync_sent_ts = now;
    tesla_sync_tokens--;
    if (tesla_sync_steps < 0xFFFFU) {
      tesla_sync_steps++;
    }
  }
  return valid;
}
