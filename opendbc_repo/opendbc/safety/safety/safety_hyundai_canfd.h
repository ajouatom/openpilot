#pragma once

#include "safety_declarations.h"
#include "safety_hyundai_common.h"

const TorqueSteeringLimits HYUNDAI_CANFD_STEERING_LIMITS = {
  .max_steer = 512, //270,
  .max_rt_delta = 112,
  .max_rt_interval = 250000,
  .max_rate_up = 2,
  .max_rate_down = 3,
  .driver_torque_allowance = 250,
  .driver_torque_multiplier = 2,
  .type = TorqueDriverLimited,

  // the EPS faults when the steering angle is above a certain threshold for too long. to prevent this,
  // we allow setting torque actuation bit to 0 while maintaining the requested torque value for two consecutive frames
  .min_valid_request_frames = 89,
  .max_invalid_request_frames = 2,
  .min_valid_request_rt_interval = 810000,  // 810ms; a ~10% buffer on cutting every 90 frames
  .has_steer_req_tolerance = true,
};

const CanMsg HYUNDAI_CANFD_HDA2_TX_MSGS[] = {
  {0x50, 0, 16},  // LKAS
  {0x1CF, 1, 8},  // CRUISE_BUTTON
  {0x2A4, 0, 24}, // CAM_0x2A4
};

const CanMsg HYUNDAI_CANFD_HDA2_ALT_STEERING_TX_MSGS[] = {
  {0x110, 0, 32}, // LKAS_ALT
  {0x1CF, 1, 8},  // CRUISE_BUTTON
  {0x362, 0, 32}, // CAM_0x362
  {0x1AA, 1, 16}, // CRUISE_ALT_BUTTONS , carrot
};

const CanMsg HYUNDAI_CANFD_HDA2_LONG_TX_MSGS[] = {
  {0x10B, 2, 16}, // ALT2 button intent; consumed, never sent directly
  {0x50, 0, 16},  // LKAS
  {0x1CF, 0, 8},  // CRUISE_BUTTON
  {0x1CF, 1, 8},  // CRUISE_BUTTON
  {0x1CF, 2, 8},  // CRUISE_BUTTON
  {0x1AA, 0, 16}, // CRUISE_ALT_BUTTONS , carrot
  {0x1AA, 1, 16}, // CRUISE_ALT_BUTTONS , carrot
  {0x1AA, 2, 16}, // CRUISE_ALT_BUTTONS , carrot
  {0x2A4, 0, 24}, // CAM_0x2A4
  {0x51, 0, 32},  // ADRV_0x51
  {0x730, 1, 8},  // tester present for ADAS ECU disable
  {0x7B1, 0, 8},  // parking ECU (APRK) session / disable / tester present, CanfdBlinkerKick
  {0x7B1, 1, 8},  // same on bus 1, where a second SPAS1 stream runs (SpasSteerTest)
  {0x165, 0, 24}, // SPAS1, sent while APRK is silenced
  {0x16A, 0, 32}, // SPAS2 BLINKER_CONTROL, sent while APRK is silenced
  {0x3C1, 0, 8},  // BLINKER_STALKS replay (BlinkerStalkTest)
  {0x400, 0, 8},  // SVM_STATUS_400 BVM_VIEW spoof (CanfdBvmView)
  {0x12A, 1, 16}, // LFA
  {0x160, 1, 16}, // ADRV_0x160
  {0x1E0, 1, 16}, // LFAHDA_CLUSTER
  {0x1A0, 1, 32}, // CRUISE_INFO
  {0x1EA, 1, 32}, // ADRV_0x1ea
  {0x200, 1, 8},  // ADRV_0x200
  {0x345, 1, 8},  // ADRV_0x345
  {0x1DA, 1, 32}, // ADRV_0x1da

  {0x12A, 0, 16}, // LFA
  {0x1E0, 0, 16}, // LFAHDA_CLUSTER
  {0x160, 0, 16}, // ADRV_0x160
  {0x1EA, 0, 32}, // ADRV_0x1ea
  {0x200, 0, 8},  // ADRV_0x200
  {0x1A0, 0, 32}, // CRUISE_INFO
  {0x345, 0, 8},  // ADRV_0x345
  {0x1DA, 0, 32}, // ADRV_0x1da

  {0x362, 0, 32}, // CAM_0x362
  {0x362, 1, 32}, // CAM_0x362
  {0x2a4, 1, 24}, // CAM_0x2a4

  {0x110, 0, 32}, // LKAS_ALT (272)
  {0x110, 1, 32}, // LKAS_ALT (272)

  {0x50, 1, 16}, // 
  {0x51, 1, 32}, // 

  {353, 0, 32}, // ADRV_353
  {354, 0, 32}, // CORNER_RADAR_HIGHWAY
  {512, 0, 8}, // ADRV_0x200
  {1187, 2, 8}, // 4A3
  {1204, 2, 8}, // 4B4

  {203, 0, 24}, // CB
  {373, 2, 24}, // TCS(0x175)
  {506, 2, 32}, // CLUSTER_SPEED_LIMIT
  {234, 2, 24}, // MDPS
  {687, 2, 8}, // STEER_TOUCH_2AF

  {0x4BE, 2, 8}, // NEW_MSG_4BE (may be corner radar enabler x)
  {0x4B9, 2, 8}, // NEW_MSG_4B9 (may be corner radar enabler)
};

const CanMsg HYUNDAI_CANFD_HDA1_TX_MSGS[] = {
  {0x10B, 2, 16}, // ALT2 button intent; CAMERA_SCC + longitudinal only
  {0x12A, 0, 16}, // LFA
  {0x1A0, 0, 32}, // CRUISE_INFO
  {0x1CF, 0, 8},  // CRUISE_BUTTON
  {0x1CF, 2, 8},  // CRUISE_BUTTON
  {0x1E0, 0, 16}, // LFAHDA_CLUSTER
  {0x160, 0, 16}, // ADRV_0x160
  {0x7D0, 0, 8},  // tester present for radar ECU disable
  {0x3C1, 0, 8},  // BLINKER_STALKS replay (BlinkerStalkTest)
  {0x400, 0, 8},  // SVM_STATUS_400 BVM_VIEW spoof (CanfdBvmView)
  // joongyu01 11-17 (user): the parking ECU / SPAS ids of the HDA2 list on HDA1 too. Before, HDA1 had only the
  // piggyback copy of SPAS frames (held before this allowlist); KickMode 0 (APRK pause) and 2/3 (direct) never left.
  // Same content checks as HDA2 (UDS whitelist, SPAS zero apart from BLINKER_CONTROL / stock fields).
  {0x7B1, 0, 8},  // parking ECU (APRK) session / disable / tester present
  {0x7B1, 1, 8},  // same on bus 1 (camera-SCC harness only, as on HDA2)
  {0x165, 0, 24}, // SPAS1
  {0x16A, 0, 32}, // SPAS2 BLINKER_CONTROL
  {0x1AA, 2, 16}, // CRUISE_ALT_BUTTONS , carrot
  {203, 0, 24}, // CB
  {373, 2, 24}, // TCS(0x175)

  {353, 0, 32}, // ADRV_353
  {354, 0, 32}, // CORNER_RADAR_HIGHWAY
  {512, 0, 8}, // ADRV_0x200
  {1187, 2, 8}, // 4A3
  {1204, 2, 8}, // 4B4
  {373, 2, 24}, // TCS(0x175)
  {234, 2, 24}, // MDPS
  {687, 2, 8}, // STEER_TOUCH_2AF

};


// *** Addresses checked in rx hook ***
// EV, ICE, HYBRID: ACCELERATOR (0x35), ACCELERATOR_BRAKE_ALT (0x100), ACCELERATOR_ALT (0x105)
#define HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                              \
  {.msg = {{0x35, (pt_bus), 32, .max_counter = 0xffU, .frequency = 100U},                   \
           {0x100, (pt_bus), 32, .max_counter = 0xffU, .frequency = 100U},                  \
           {0x105, (pt_bus), 32, .max_counter = 0xffU, .frequency = 100U}}},                \
  {.msg = {{0x175, (pt_bus), 24, .max_counter = 0xffU, .frequency = 50U}, { 0 }, { 0 }}},  \
  {.msg = {{0xa0, (pt_bus), 24, .max_counter = 0xffU, .frequency = 100U}, { 0 }, { 0 }}},   \
  {.msg = {{0xea, (pt_bus), 24, .max_counter = 0xffU, .frequency = 100U}, { 0 }, { 0 }}},   \

#define HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(pt_bus)                                                                            \
  {.msg = {{0x1cf, (pt_bus), 8, .ignore_checksum = true, .max_counter = 0xfU, .frequency = 50U}, { 0 }, { 0 }}}, \

#define HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(pt_bus)                                                                            \
  {.msg = {{0x1aa, (pt_bus), 16, .ignore_checksum = true, .max_counter = 0xffU, .frequency = 50U}, { 0 }, { 0 }}},   \

// SCC_CONTROL (from ADAS unit or camera)
#define HYUNDAI_CANFD_SCC_ADDR_CHECK(scc_bus)                                                                                 \
  {.msg = {{0x1a0, (scc_bus), 32, .max_counter = 0xffU, .frequency = 50U}, { 0 }, { 0 }}}, \

//static bool hyundai_canfd_alt_buttons = false;
//static bool hyundai_canfd_hda2_alt_steering = false;

// *** Non-HDA2 checks ***
// Camera sends SCC messages on HDA1.
// Both button messages exist on some platforms, so we ensure we track the correct one using flag
RxCheck hyundai_canfd_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(0)
  HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
};
RxCheck hyundai_canfd_alt_buttons_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(0)
  HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
};

// Longitudinal checks for HDA1
RxCheck hyundai_canfd_long_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(0)
};
RxCheck hyundai_canfd_long_alt_buttons_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(0)
};

// Radar sends SCC messages on these cars instead of camera
RxCheck hyundai_canfd_radar_scc_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(0)
  HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
};
RxCheck hyundai_canfd_radar_scc_alt_buttons_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(0)
  HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
};


// *** HDA2 checks ***
// E-CAN is on bus 1, ADAS unit sends SCC messages on HDA2.
// Does not use the alt buttons message
RxCheck hyundai_canfd_hda2_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(1)
  HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(1)  // TODO: carrot: canival no 0x1cf
  HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
};
RxCheck hyundai_canfd_hda2_rx_checks_scc2[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(0)  // TODO: carrot: canival no 0x1cf
  HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
};
RxCheck hyundai_canfd_hda2_alt_buttons_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(1)
  HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(1)
  HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
};
RxCheck hyundai_canfd_hda2_alt_buttons_rx_checks_scc2[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(0)
  HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
};
RxCheck hyundai_canfd_hda2_long_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(1)
  HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(1)  // TODO: carrot: canival no 0x1cf
};
RxCheck hyundai_canfd_hda2_long_rx_checks_scc2[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(0)  
};
RxCheck hyundai_canfd_hda2_long_alt_buttons_rx_checks[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(1)
  HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(1)
};
RxCheck hyundai_canfd_hda2_long_alt_buttons_rx_checks_scc2[] = {
  HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
  HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(0)
};


const int HYUNDAI_PARAM_CANFD_ALT_BUTTONS = 32;
const int HYUNDAI_PARAM_CANFD_HDA2_ALT_STEERING = 128;
bool hyundai_canfd_alt_buttons = false;
bool hyundai_canfd_hda2_alt_steering = false;
bool hyundai_canfd_buffered_fwd = false;
const int HYUNDAI_PARAM_CANFD_CLUSTER_DIRECT_TX = 2048;
bool hyundai_canfd_cluster_rx_forwarding = false;

int hyundai_canfd_hda2_get_lkas_addr(void) {
  return hyundai_canfd_hda2_alt_steering ? 0x110 : 0x50;
}

static uint8_t hyundai_canfd_get_counter(const CANPacket_t* to_push) {
  uint8_t ret = 0;
  if (GET_LEN(to_push) == 8U) {
    ret = GET_BYTE(to_push, 1) >> 4;
  }
  else {
    ret = GET_BYTE(to_push, 2);
  }
  return ret;
}

static uint32_t hyundai_canfd_get_checksum(const CANPacket_t* to_push) {
  uint32_t chksum = GET_BYTE(to_push, 0) | (GET_BYTE(to_push, 1) << 8);
  return chksum;
}


typedef struct {
  int addr;
  int bus;              // forwarding block 대상 tx bus: 0 or 2
  int hz;
  uint32_t timeout_us;
  uint32_t last_tx_us;
  uint32_t last_tx_tick;
  bool tx_active;
} CanfdTxState;

// forwarding block용: bus 0,2만 사용
CanfdTxState canfd_tx_states[] = {
  {0x50,  0, 100, 0U, 0U, 0U, false}, // 80:  LKAS
  {0x51,  0, 100, 0U, 0U, 0U, false}, // 81:  ADRV_0x51
  {0x110, 0, 100, 0U, 0U, 0U, false}, // 272: LKAS_ALT
  {0x12A, 0, 100, 0U, 0U, 0U, false}, // 298: LFA
  {0x160, 0, 50,  0U, 0U, 0U, false}, // 352: ADRV_0x160
  {0x161, 0, 20,  0U, 0U, 0U, false}, // 353: ADRV_0x161
  {0x162, 0, 20,  0U, 0U, 0U, false}, // 354: CCNC_0x162
  {0x1A0, 0, 50,  0U, 0U, 0U, false}, // 416: SCC_CONTROL
  {0x1DA, 0, 1,   0U, 0U, 0U, false}, // 474: ADRV_0x1da
  {0x1E0, 0, 20,  0U, 0U, 0U, false}, // 480: LFAHDA_CLUSTER
  {0x1EA, 0, 20,  0U, 0U, 0U, false}, // 490: ADRV_0x1ea
  {0x200, 0, 20,  0U, 0U, 0U, false}, // 512: ADRV_0x200
  {0x2A4, 0, 20,  0U, 0U, 0U, false}, // 676: CAM_0x2a4
  {0x345, 0, 5,   0U, 0U, 0U, false}, // 837: ADRV_0x345
  {0x362, 0, 10,  0U, 0U, 0U, false}, // 866: CAM_0x362
  {0x0CB, 0, 100, 0U, 0U, 0U, false}, // 203: LFA_ALT

  {0x175, 2, 50,  0U, 0U, 0U, false}, // 373: TCS
  {0x1AA, 2, 50,  0U, 0U, 0U, false}, // 426: CRUISE_ALT_BUTTONS
  {0x1CF, 2, 50,  0U, 0U, 0U, false}, // 463: CRUISE_BUTTON
  {0x1FA, 2, 10,  0U, 0U, 0U, false}, // 506: CLUSTER_SPEED_LIMIT
  {0x0EA, 2, 100, 0U, 0U, 0U, false}, // 234: MDPS
  {0x2AF, 2, 10,  0U, 0U, 0U, false}, // 687: STEER_TOUCH_2AF
  {0x4A3, 2, 5,   0U, 0U, 0U, false}, // 1187: HDA_INFO_4A3
  {0x4B4, 2, 10,  0U, 0U, 0U, false}, // 1204: NEW_MSG_4B4
  {0x4BE, 2, 10,  0U, 0U, 0U, false}, // 1214: NEW_MSG_4BE
  {0x4B9, 2, 10,  0U, 0U, 0U, false}, // 1209: NEW_MSG_4B9

  {0, 0, 0, 0U, 0U, 0U, false},
};

static CanfdTxState* find_canfd_tx_state(int bus, int addr) {
  for (int i = 0; canfd_tx_states[i].addr > 0; i++) {
    if ((canfd_tx_states[i].addr == addr) && (canfd_tx_states[i].bus == bus)) {
      return &canfd_tx_states[i];
    }
  }
  return NULL;
}


static void hyundai_canfd_set_counter(CANPacket_t* to_push, uint8_t counter) {
  if (GET_LEN(to_push) == 8U) {
    to_push->data[1] = (to_push->data[1] & 0x0FU) | ((counter & 0x0FU) << 4);
  }
  else {
    to_push->data[2] = counter;
  }
}

static void hyundai_canfd_set_checksum(CANPacket_t* to_push, uint16_t checksum) {
  to_push->data[0] = (uint8_t)(checksum & 0xFFU);
  to_push->data[1] = (uint8_t)((checksum >> 8U) & 0xFFU);
}

static void hyundai_canfd_update_checksum(CANPacket_t* to_push) {
  to_push->data[0] = 0U;
  to_push->data[1] = 0U;
  uint32_t checksum = hyundai_common_canfd_compute_checksum(to_push);
  hyundai_canfd_set_checksum(to_push, (uint16_t)checksum);
}
#include "safety_hyundai_canfd_alt_buttons.h"
#include "safety_hyundai_canfd_cluster.h"

static void canfd_apply_counter_and_update_checksum(CANPacket_t* dst, uint8_t counter) {
  hyundai_canfd_set_counter(dst, counter);
  hyundai_canfd_update_checksum(dst);
}
static void canfd_record_tx_time(int bus, int addr, bool tx) {
  CanfdTxState* st = find_canfd_tx_state(bus, addr);
  if (st != NULL) {
    st->tx_active = tx;
    st->last_tx_us = tx ? microsecond_timer_get() : 0U;
    st->last_tx_tick = safety_mode_cnt;
  }
}

static bool canfd_should_block_fwd(int tx_bus, int addr, uint32_t now) {
  CanfdTxState* st = find_canfd_tx_state(tx_bus, addr);
  if (st == NULL) {
    return false;
  }
  // The microsecond timer wraps every ~71 minutes. A zero timestamp is not
  // evidence of TX, and an old nonzero timestamp must not become fresh again
  // after an entire wrap with no traffic on this ID. The independent 1 Hz
  // safety-mode clock bounds that case without shortening the longest (1.02 s)
  // timeout, which can cross two tick boundaries. Init resets both clocks' state.
  if (st->tx_active && (((safety_mode_cnt - st->last_tx_tick) > 2U) ||
                        ((now - st->last_tx_us) >= st->timeout_us))) {
    st->tx_active = false;
  }
  return st->tx_active;
}

#define CANFD_BFWD_MAX_QUEUE 6
#define CANFD_BFWD_START_COUNT 2
#define CANFD_BFWD_MOTION_MAX_US 100000U
#define CANFD_BFWD_REUSE_MAX 2
// Drain a persistent LFA backlog caused by producer/stock clock drift, one command
// at a time. Require 100 consecutive deep, request-ON pops so fault-avoidance OFF
// pulses and their minimum ON run are not shortened by trimming. Only skip when
// the step from the last output is no larger than the ordinary next output's step,
// and at most 10. Keep the six-entry burst reserve, prefill and other IDs unchanged.
#define CANFD_BFWD_TARGET_COUNT 2U
#define CANFD_BFWD_TRIM_POPS 100U  // > 89 valid request frames; <= 255 (uint8_t deep_pops)
#define CANFD_BFWD_TRIM_MAX_STEP 10
#define CANFD_BFWD_DIAG_INTERVAL_US 5000000U

typedef struct {
  int addr;
  int dst_bus;
  bool enabled;
  bool trim;

  bool started;
  uint8_t head;
  uint8_t tail;
  uint8_t count;

  uint8_t reuse_left;
  bool has_last_pkt;
  CANPacket_t last_pkt;

  uint32_t last_push_us;
  uint32_t last_push_dt_us;
  uint32_t overflow_count;
  uint8_t deep_pops;
  uint32_t trim_count;
  uint32_t reuse_diag_last_us;
  uint32_t reuse_diag_count;
  uint32_t reuse_diag_exhausted;
  uint32_t reuse_diag_max_age_us;
  uint32_t reuse_diag_max_dt_us;

  uint32_t queued_us[CANFD_BFWD_MAX_QUEUE];
  uint32_t last_pkt_us;
  uint32_t last_stock_us;
  bool stock_seen;
  uint32_t expired;
  uint32_t max_age_us;
  CANPacket_t q[CANFD_BFWD_MAX_QUEUE];
} CanfdBufferedFwd;

CanfdBufferedFwd canfd_bfwd[] = {
  {.addr = 0x1A0, .dst_bus = 0, .enabled = true },  // SCC_CONTROL
  {.addr = 0x12A, .dst_bus = 0, .enabled = true, .trim = true },  // LFA
  {.addr = 0x0CB, .dst_bus = 0, .enabled = true },  // LFA_ALT
  {.addr = 0x0EA, .dst_bus = 2, .enabled = true },  // MDPS
  {.addr = 0x1AA, .dst_bus = 2, .enabled = true },  // CRUISE_ALT_BUTTONS
  // {.addr = 0x1CF, .dst_bus = 2, .enabled = true },  // CRUISE_BUTTON
  {.addr = 0x175, .dst_bus = 2, .enabled = true },  // TCS
  { 0 },
};

// CanfdBlinkerKick: the parking ECU never answers 0x7B1 on this car (0 of ~180, 10-24..11-05) and keeps its own
// SPAS1/SPAS2 at 50 Hz on bus 0. A host frame with the same id queued at a random moment can start together with the
// stock one -> error frames in 78/111 kicks, bus-off in 33 (02_logs/measurements.md s49). So while the stock stream
// is on the bus the newest host frame is held here and sent right behind the next stock frame (rx_tx hook); the ECU
// has nothing pending for the next 20 ms. Without a stock stream (ECU silenced, GV80) frames go out directly.
typedef struct {
  CANPacket_t pkt;
  bool pending;
  uint32_t push_us;
  uint32_t stock_us;
} HyundaiSpasPiggyback;
static HyundaiSpasPiggyback hyundai_spas_pb[2];  // 0x165, 0x16A
static bool hyundai_spas_direct = false;  // CanfdBlinkerKickMode 2/3: host frames go straight out (collision-prone)
#define HYUNDAI_SPAS_PB_STOCK_US 100000U  // stock stream counts as present this long after its last frame
#define HYUNDAI_SPAS_PB_HOLD_US 50000U    // a held frame older than this is dropped, not sent
// CanfdHazardTest (02_logs s79): piggybacked BLINKER_CONTROL 1/2 trail the stock counter (stock - 1). The session keeps
// that through its value-0 frames (fast hazard: 1 for 0.2 s, 0 for 0.1 s) so our counter never jumps inside it; any
// 3-7 frame, or 200 ms without a 1/2, is back to stock + 1 (Kick/menu sessions unchanged).
static bool hyundai_spas2_trail = false;
static uint32_t hyundai_spas2_trail_us = 0U;
#define HYUNDAI_SPAS2_TRAIL_US 200000U

static void canfd_copy_packet(CANPacket_t* dst, const CANPacket_t* src) {
  dst->fd = src->fd;
  dst->returned = 0U;
  dst->rejected = 0U;
  dst->extended = src->extended;
  dst->addr = src->addr;
  dst->bus = src->bus;
  dst->data_len_code = src->data_len_code;
  for (uint8_t i = 0U; i < GET_LEN(src); i++) {
    dst->data[i] = src->data[i];
  }
}
static CanfdBufferedFwd* canfd_bfwd_find(int addr, int dst_bus) {
  for (int i = 0; canfd_bfwd[i].addr > 0; i++) {
    if (canfd_bfwd[i].enabled &&
      (canfd_bfwd[i].addr == addr) &&
      (canfd_bfwd[i].dst_bus == dst_bus)) {
      return &canfd_bfwd[i];
    }
  }
  return NULL;
}

static void canfd_bfwd_reset(CanfdBufferedFwd* st) {
  st->started = false;
  st->head = 0U;
  st->tail = 0U;
  st->count = 0U;
  st->reuse_left = 0U;
  st->has_last_pkt = false;
  st->last_pkt = (CANPacket_t){0};
  st->last_push_us = 0U;
  st->last_push_dt_us = 0U;
  st->overflow_count = 0U;
  st->deep_pops = 0U;
  st->trim_count = 0U;
  st->reuse_diag_last_us = 0U;
  st->reuse_diag_count = 0U;
  st->reuse_diag_exhausted = 0U;
  st->reuse_diag_max_age_us = 0U;
  st->reuse_diag_max_dt_us = 0U;
  st->last_pkt_us = 0U;
  st->last_stock_us = 0U;
  st->stock_seen = false;
  st->expired = 0U;
  st->max_age_us = 0U;
}

// The camera-paced FIFO precedes the hardware TX ring. Expire by original
// host time, including a lone prefill entry and the last-packet reuse cache.
// Do not age MDPS, buttons or TCS, and never synthesize an output on expiry.
static void canfd_bfwd_expire(CanfdBufferedFwd *st, uint32_t now) {
  if ((st->dst_bus == 0) && ((st->addr == 0x12A) || (st->addr == 0xCB) || (st->addr == 0x1A0))) {
    while ((st->count > 0U) && ((now - st->queued_us[st->head]) >= CANFD_BFWD_MOTION_MAX_US)) {
      st->head = (st->head + 1U) % CANFD_BFWD_MAX_QUEUE;
      st->count--;
      st->expired++;
      st->deep_pops = 0U;
      if (st->count == 0U) {
        st->started = false;
      }
    }
    if (st->has_last_pkt && ((now - st->last_pkt_us) >= CANFD_BFWD_MOTION_MAX_US)) {
      if (st->reuse_left > 0U) {
        st->expired++;
      }
      st->has_last_pkt = false;
      st->reuse_left = 0U;
    }
  }
}

static void canfd_bfwd_push(CanfdBufferedFwd* st, const CANPacket_t* pkt) {
  if ((st == NULL) || !st->enabled) return;
  if (GET_BUS(pkt) != st->dst_bus) return;

  uint32_t now = microsecond_timer_get();
  // A fresh host arrival must not hide a preceding host outage.
  if ((now - st->last_push_us) >= CANFD_BFWD_MOTION_MAX_US) {
    canfd_bfwd_expire(st, now);
  }
  if (st->last_push_us != 0U) {
    st->last_push_dt_us = now - st->last_push_us;
  }
  st->last_push_us = now;

  // Keep the newest host commands when a burst fills the queue.
  if (st->count >= CANFD_BFWD_MAX_QUEUE) {
    st->head = (st->head + 1U) % CANFD_BFWD_MAX_QUEUE;
    st->count--;
    st->overflow_count++;
    st->deep_pops = 0U;
  }

  st->queued_us[st->tail] = now;
  canfd_copy_packet(&st->q[st->tail], pkt);
  st->tail = (st->tail + 1U) % CANFD_BFWD_MAX_QUEUE;
  st->count++;

  // Start with one command in reserve. Waiting for both queue entries before
  // the first pop absorbs roughly one control cycle of host/IPC/SPI jitter.
  if (st->count >= CANFD_BFWD_START_COUNT) {
    st->started = true;
  }
}

// LFA layout as in hyundai_canfd_tx_hook: torque in bytes 5-6, steer request bit 52.
static int canfd_bfwd_lfa_torque(const CANPacket_t* pkt) {
  return (int)(((GET_BYTE(pkt, 6) & 0xFU) << 7U) | (GET_BYTE(pkt, 5) >> 1U)) - 1024;
}

static bool canfd_bfwd_trim_active(const CanfdBufferedFwd* st) {
  const CANPacket_t* drop = &st->q[st->head];
  const CANPacket_t* next = &st->q[(st->head + 1U) % CANFD_BFWD_MAX_QUEUE];
  return GET_BIT(drop, 52U) && GET_BIT(next, 52U) &&
         (!st->has_last_pkt || GET_BIT(&st->last_pkt, 52U));
}

static bool canfd_bfwd_trim_ok(const CanfdBufferedFwd* st) {
  const CANPacket_t* drop = &st->q[st->head];
  const CANPacket_t* next = &st->q[(st->head + 1U) % CANFD_BFWD_MAX_QUEUE];
  int last = canfd_bfwd_lfa_torque(&st->last_pkt);
  int step = canfd_bfwd_lfa_torque(next) - last;
  int normal_step = canfd_bfwd_lfa_torque(drop) - last;
  // Merely bounding the skipped step by 10 would turn 0 -> 5 -> 10 into 0 -> 10.
  return st->has_last_pkt && (ABS(step) <= CANFD_BFWD_TRIM_MAX_STEP) && (ABS(step) <= ABS(normal_step));
}

static bool canfd_bfwd_pop(CanfdBufferedFwd* st, CANPacket_t* pkt) {
  if ((st == NULL) || !st->enabled) {
    return false;
  }

  if (!st->started || (st->count == 0U)) {
    return false;
  }

  // Backlog trim, see CANFD_BFWD_TRIM_POPS.
  if (st->trim && (st->count > CANFD_BFWD_TARGET_COUNT) && canfd_bfwd_trim_active(st)) {
    if (st->deep_pops < CANFD_BFWD_TRIM_POPS) {
      st->deep_pops++;
    }
    if ((st->deep_pops >= CANFD_BFWD_TRIM_POPS) && canfd_bfwd_trim_ok(st)) {
      st->head = (st->head + 1U) % CANFD_BFWD_MAX_QUEUE;
      st->count--;
      st->trim_count++;
      st->deep_pops = 0U;
    }
  } else {
    st->deep_pops = 0U;
  }

  st->last_pkt_us = st->queued_us[st->head];
  canfd_copy_packet(pkt, &st->q[st->head]);
  st->head = (st->head + 1U) % CANFD_BFWD_MAX_QUEUE;
  st->count--;

  // 마지막 정상 packet 저장
  canfd_copy_packet(&st->last_pkt, pkt);
  st->has_last_pkt = true;
  st->reuse_left = CANFD_BFWD_REUSE_MAX;

  if (st->count == 0U) {
    st->started = false;
  }

  return true;
}
static bool canfd_bfwd_reuse_last(CanfdBufferedFwd* st, CANPacket_t* pkt) {
  if ((st == NULL) || !st->enabled) {
    return false;
  }

  if (!st->has_last_pkt || (st->reuse_left == 0U)) {
    return false;
  }

  canfd_copy_packet(pkt, &st->last_pkt);
  st->reuse_left--;

  return true;
}




static void hyundai_canfd_rx_hook(const CANPacket_t *to_push) {
  int bus = GET_BUS(to_push);
  int addr = GET_ADDR(to_push);

  int pt_bus = hyundai_canfd_hda2 ? 1 : 0;
  const int scc_bus = hyundai_camera_scc ? 2 : pt_bus;

  if (hyundai_camera_scc) pt_bus = 0;

  if (bus == pt_bus) {
    // driver torque
    if (addr == 0xea) {
      int torque_driver_new = ((GET_BYTE(to_push, 11) & 0x1fU) << 8U) | GET_BYTE(to_push, 10);
      torque_driver_new -= 4095;
      update_sample(&torque_driver, torque_driver_new);
    }

    // cruise buttons
    const int button_addr = hyundai_canfd_alt_buttons ? 0x1aa : 0x1cf;
    if (addr == button_addr) {
      bool main_button = false;
      int cruise_button = 0;
      if (addr == 0x1cf) {
        cruise_button = GET_BYTE(to_push, 2) & 0x7U;
        main_button = GET_BIT(to_push, 19U);
      } else {
        cruise_button = (GET_BYTE(to_push, 4) >> 4) & 0x7U;
        main_button = GET_BIT(to_push, 34U);
      }
      hyundai_common_cruise_buttons_check(cruise_button, main_button);
    }

    // gas press, different for EV, hybrid, and ICE models
    if ((addr == 0x35) && hyundai_ev_gas_signal) {
      gas_pressed = GET_BYTE(to_push, 5) != 0U;
    } else if ((addr == 0x105) && hyundai_hybrid_gas_signal) {
      gas_pressed = GET_BIT(to_push, 103U) || (GET_BYTE(to_push, 13) != 0U) || GET_BIT(to_push, 112U);
    } else if ((addr == 0x100) && !hyundai_ev_gas_signal && !hyundai_hybrid_gas_signal) {
      gas_pressed = GET_BIT(to_push, 176U);
    } else {
    }

    // brake press
    if (addr == 0x175) {
      brake_pressed = GET_BIT(to_push, 81U);
    }

    // vehicle moving
    if (addr == 0xa0) {
      uint32_t fl = (GET_BYTES(to_push, 8, 2)) & 0x3FFFU;
      uint32_t fr = (GET_BYTES(to_push, 10, 2)) & 0x3FFFU;
      uint32_t rl = (GET_BYTES(to_push, 12, 2)) & 0x3FFFU;
      uint32_t rr = (GET_BYTES(to_push, 14, 2)) & 0x3FFFU;
      vehicle_moving = (fl > HYUNDAI_STANDSTILL_THRSLD) || (fr > HYUNDAI_STANDSTILL_THRSLD) ||
                       (rl > HYUNDAI_STANDSTILL_THRSLD) || (rr > HYUNDAI_STANDSTILL_THRSLD);

      // average of all 4 wheel speeds. Conversion: raw * 0.03125 / 3.6 = m/s
      UPDATE_VEHICLE_SPEED((fr + rr + rl + fl) / 4.0 * 0.03125 / 3.6);
    }
  }

  if (bus == scc_bus) {
    // cruise state
    if ((addr == 0x1a0) && !hyundai_longitudinal) {
      // 1=enabled, 2=driver override
      int cruise_status = ((GET_BYTE(to_push, 8) >> 4) & 0x7U);
      bool cruise_engaged = (cruise_status == 1) || (cruise_status == 2);
      hyundai_common_cruise_state_check(cruise_engaged);
    }
  }

  const int steer_addr = hyundai_canfd_hda2 ? hyundai_canfd_hda2_get_lkas_addr() : 0x12a;
  bool stock_ecu_detected = (addr == steer_addr) && (bus == 0);
  if (hyundai_longitudinal) {
    // on HDA2, ensure ADRV ECU is still knocked out
    // on others, ensure accel msg is blocked from camera
    const int stock_scc_bus = hyundai_canfd_hda2 ? 1 : 0;
    stock_ecu_detected = stock_ecu_detected || ((addr == 0x1a0) && (bus == stock_scc_bus));
  }
  generic_rx_checks(stock_ecu_detected);

}

static bool hyundai_canfd_tx_hook(const CANPacket_t *to_send_const) {
  CANPacket_t* to_send = (CANPacket_t*)to_send_const;

  const TorqueSteeringLimits HYUNDAI_CANFD_STEERING_LIMITS = {
    .max_steer = 512,
    .max_rt_delta = 112,
    .max_rt_interval = 250000,
    .max_rate_up = 10,
    .max_rate_down = 10,
    .driver_torque_allowance = 250,
    .driver_torque_multiplier = 2,
    .type = TorqueDriverLimited,

    // the EPS faults when the steering angle is above a certain threshold for too long. to prevent this,
    // we allow setting torque actuation bit to 0 while maintaining the requested torque value for two consecutive frames
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms; a ~10% buffer on cutting every 90 frames
    .has_steer_req_tolerance = true,
  };

  bool tx = true;
  int addr = GET_ADDR(to_send);
  bool violation = false;

  if (addr == 0x10B) {
    bool accepted = hyundai_alt2_set_request(to_send, microsecond_timer_get());
    if (accepted) {
      extern bool safety_tx_buffered_for_fwd;
      safety_tx_buffered_for_fwd = true;
    }
    return accepted;
  }

  if (hyundai_canfd_cluster_rx_forwarding && (GET_BUS(to_send) == 0)) {
    HyundaiCanfdCluster *cluster = hyundai_canfd_cluster_find(addr);
    if (cluster != NULL) {
      // Reject before caching: the outer hook's whitelist alone cannot undo
      // a cached packet later used by forwarding.
      bool accepted = !relay_malfunction &&
                      tx_msg_safety_check(to_send, current_safety_config.tx_msgs, current_safety_config.tx_msgs_len) &&
                      hyundai_canfd_cluster_store(cluster, to_send, microsecond_timer_get());
      if (accepted) {
        extern bool safety_tx_buffered_for_fwd;
        safety_tx_buffered_for_fwd = true;
      }
      return accepted;
    }
  }

  // steering
  const int steer_addr = (hyundai_canfd_hda2 && !hyundai_longitudinal) ? hyundai_canfd_hda2_get_lkas_addr() : 0x12a;
  if (addr == steer_addr) {
    int desired_torque = (((GET_BYTE(to_send, 6) & 0xFU) << 7U) | (GET_BYTE(to_send, 5) >> 1U)) - 1024U;
    bool steer_req = GET_BIT(to_send, 52U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, HYUNDAI_CANFD_STEERING_LIMITS)) {
      //tx = false;
    }
  }

#if 0
  // cruise buttons check
  if (addr == 0x1cf) {
    int button = GET_BYTE(to_send, 2) & 0x7U;
    bool is_cancel = (button == HYUNDAI_BTN_CANCEL);
    bool is_resume = (button == HYUNDAI_BTN_RESUME);
    bool is_set = (button == HYUNDAI_BTN_SET);

    bool allowed = (is_cancel && cruise_engaged_prev) || (is_resume && controls_allowed) || (is_set && controls_allowed);
    if (!allowed) {
      tx = false;
    }
  }
#endif

  // UDS: only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if ((addr == 0x730) && hyundai_canfd_hda2) {
    if ((GET_BYTES(to_send, 0, 4) != 0x00803E02U) || (GET_BYTES(to_send, 4, 4) != 0x0U)) {
      tx = false;
    }
  }

  // CanfdBlinkerKick UDS on the parking ECU: extended session, disable rx/tx, default session, tester present only
  if (addr == 0x7B1) {
    uint32_t uds = GET_BYTES(to_send, 0, 4);
    bool uds_ok = (uds == 0x00031002U) || (uds == 0x01832803U) || (uds == 0x00011002U) || (uds == 0x00803E02U);
    // bus 1 (SpasSteerTest) only on the camera-SCC harness, where bus 1 carries the second SPAS1 stream
    bool bus_ok = (GET_BUS(to_send) == 0U) || hyundai_camera_scc;
    if (!uds_ok || !bus_ok || (GET_BYTES(to_send, 4, 4) != 0x0U)) {
      tx = false;
    }
  }

  // SPAS1/SPAS2: zero apart from checksum/counter and BLINKER_CONTROL (byte 16 bits 5..7, any of the 8 values: 0 off,
  // 1 hazards, 2 "hazards button backlight" (DBC), 3 left, 4 right, 5-7 unnamed; 1 = the remote hazard on cars whose camera
  // has no 0x1ea to carry it, Tucson HDA1 11-17; 2 and 5-7 opened 11-19 for CanfdHazardTest 10-17 on the Tucson, whose
  // BCM flickers on 1 - a lamp request field, nothing else in the byte may be set)
  // Exception (GV80 echo): the car's own frame carries constant fields the BCM may validate, so those exact
  // values are allowed through. Nothing else may be non-zero. 11-20 (GV80 auto-parking logs): byte 3 is 0x26 while its
  // parking system is armed, and the parking ECU's own lamp frames carry byte 18 = 0x40 with BLINKER_CONTROL 3/4.
  if ((addr == 0x165) || (addr == 0x16A)) {
    for (uint8_t i = 3U; i < GET_LEN(to_send); i++) {
      uint8_t b = GET_BYTE(to_send, i);
      bool blinker = (addr == 0x16A) && (i == 16U) && ((b & 0x1FU) == 0U);
      bool stock_field = false;
      if (addr == 0x16A) {
        if ((i == 3U) || (i == 4U)) {
          stock_field = (b == 0x01U) || ((i == 3U) && (b == 0x26U));   // both cars: 01 01; GV80 b3 26 when armed
        } else if ((i >= 10U) && (i <= 13U)) {
          stock_field = (b == 0x80U);   // GV80: 80 80 80 80
        } else if ((i == 14U) || (i == 15U)) {
          stock_field = (b == 0x03U);   // Ioniq 5 b14, both cars b15
        } else if (i == 18U) {
          stock_field = (b == 0x40U);   // GV80: with BLINKER_CONTROL 3/4 in the parking ECU's lamp frames
        } else if (i == 20U) {
          stock_field = (b == 0x10U);   // GV80 b20
        }
      }
      // SpasSteerTest: the parking ECU's own steering request - byte 3 constant, byte 11 mode 3/4/5, bytes 12-13
      // angle - only while stopped, so the EPS drops out of parking mode as soon as the car moves
      bool spas_steer = (addr == 0x165) && !vehicle_moving && !gas_pressed &&
                        ((i == 12U) || (i == 13U) || ((i == 3U) && (b == 0x4BU)) ||
                         ((i == 11U) && ((b == 0x0CU) || (b == 0x10U) || (b == 0x14U))));
      if ((b != 0U) && !blinker && !stock_field && !spas_steer) {
        tx = false;
      }
    }
  }

  // SVM_STATUS_400(0x400) spoof: a cluster display status. Byte 4 is the view id and is free (0..255) so the
  // remaining ids can be probed; every other byte must stay 0, exactly as the car sends it.
  if (addr == 0x400) {
    bool shape_ok = (GET_BYTE(to_send, 0) == 0U) && (GET_BYTE(to_send, 1) == 0U) &&
                    (GET_BYTE(to_send, 2) == 0U) && (GET_BYTE(to_send, 3) == 0U) &&
                    (GET_BYTE(to_send, 5) == 0U) && (GET_BYTE(to_send, 6) == 0U) && (GET_BYTE(to_send, 7) == 0U);
    if (!shape_ok) {
      tx = false;
    }
  }

  // BLINKER_STALKS(0x3C1) replay: only left/right/off shapes (byte3 within 0x44: 0x40 left, 0x04 HIGHBEAM_BACKWARD
  // pull for HighBeamTest 2; tail 0); byte2 carries the driver's light knob / high beam bits (mask 0x34; logs: 0x00
  // 0x10 0x20 0x24 0x30 0x34), copied from the real lever.
  // byte4 is limited to the four forms stock frames use: 0x00 off, 0x01 right held, 0x10 left tap (LEFT_BLINKER_TAP
  // bit 36), 0x41 right tap (RIGHT_BLINKER bit 32 + RIGHT_BLINKER_TAP bit 38). GV80 only latches on the tap forms.
  if (addr == 0x3C1) {
    uint8_t b4 = GET_BYTE(to_send, 4);
    bool b4_ok = (b4 == 0x00U) || (b4 == 0x01U) || (b4 == 0x10U) || (b4 == 0x41U);
    bool shape_ok = ((GET_BYTE(to_send, 2) & ~0x34U) == 0U) &&
                    ((GET_BYTE(to_send, 3) & ~0x44U) == 0U) &&
                    b4_ok &&
                    (GET_BYTE(to_send, 5) == 0U) && (GET_BYTE(to_send, 6) == 0U) && (GET_BYTE(to_send, 7) == 0U);
    if (!shape_ok) {
      tx = false;
    }
  }

  // ACCEL: safety check
  if (addr == 0x1a0) {
    int desired_accel_raw = (((GET_BYTE(to_send, 17) & 0x7U) << 8) | GET_BYTE(to_send, 16)) - 1023U;
    int desired_accel_val = ((GET_BYTE(to_send, 18) << 4) | (GET_BYTE(to_send, 17) >> 4)) - 1023U;


    if (hyundai_longitudinal) {
      int cruise_status = ((GET_BYTE(to_send, 8) >> 4) & 0x7U);
      bool cruise_engaged = (cruise_status == 1) || (cruise_status == 2) || (cruise_status == 4);
      if (cruise_engaged) {
        if (!controls_allowed) print("automatic controls_allowed enabled....\n");
        controls_allowed = true;
      }
      violation |= longitudinal_accel_checks(desired_accel_raw, HYUNDAI_LONG_LIMITS);
      violation |= longitudinal_accel_checks(desired_accel_val, HYUNDAI_LONG_LIMITS);
      if (violation) {
        print("long violation"); putui((uint32_t)desired_accel_raw); print(","); putui((uint32_t)desired_accel_val); print("\n");
      }

    }
    else {
      // only used to cancel on here
      if ((desired_accel_raw != 0) || (desired_accel_val != 0)) {
        violation = true;
        print("no long violation\n");
      }
    }
  }

  if (violation) {
    tx = false;
  }
  // The outer hook still calls us for a rejected DLC/relay state. Such a packet
  // must not enter a FIFO and be emitted later through stock forwarding.
  const bool accepted = tx && !relay_malfunction &&
                        tx_msg_safety_check(to_send, current_safety_config.tx_msgs, current_safety_config.tx_msgs_len);
  if (accepted && hyundai_canfd_buffered_fwd) {
    CanfdBufferedFwd* bfwd = canfd_bfwd_find(addr, GET_BUS(to_send));
    if (bfwd != NULL) {
      canfd_bfwd_push(bfwd, to_send);
      extern bool safety_tx_buffered_for_fwd;
      safety_tx_buffered_for_fwd = true;
      //tx = false;
      return true;
    }
  }

  // Only an accepted replacement may suppress stock forwarding. The outer
  // hook's allowlist/relay rejection happens after this hook returns.
  canfd_record_tx_time(GET_BUS(to_send), addr, accepted);

  // Held only once accepted: the rx_tx hook sends a held frame without passing the tx hook or the allowlist again.
  if (accepted && !hyundai_spas_direct && ((addr == 0x165) || (addr == 0x16A)) && (GET_BUS(to_send) == 0)) {
    HyundaiSpasPiggyback *pb = &hyundai_spas_pb[(addr == 0x165) ? 0 : 1];
    uint32_t now = microsecond_timer_get();
    if (get_ts_elapsed(now, pb->stock_us) < HYUNDAI_SPAS_PB_STOCK_US) {
      canfd_copy_packet(&pb->pkt, to_send);
      pb->pending = true;
      pb->push_us = now;
      extern bool safety_tx_buffered_for_fwd;
      safety_tx_buffered_for_fwd = true;
    }
  }

  return tx;
}

static bool hyundai_canfd_rx_tx_hook(const CANPacket_t *to_push, CANPacket_t *to_send) {
  int addr = GET_ADDR(to_push);
  bool send = false;
  if ((GET_BUS(to_push) == 0) && ((addr == 0x165) || (addr == 0x16A))) {
    // carrot-wip 00d9cae3: only a well-formed stock frame (length, checksum) carries our held frame
    if ((GET_LEN(to_push) != ((addr == 0x165) ? 24 : 32)) ||
        (hyundai_canfd_get_checksum(to_push) != hyundai_common_canfd_compute_checksum(to_push))) {
      return false;
    }
    HyundaiSpasPiggyback *pb = &hyundai_spas_pb[(addr == 0x165) ? 0 : 1];
    uint32_t now = microsecond_timer_get();
    pb->stock_us = now;
    if (pb->pending) {
      pb->pending = false;
      if (get_ts_elapsed(now, pb->push_us) < HYUNDAI_SPAS_PB_HOLD_US) {
        canfd_copy_packet(to_send, &pb->pkt);
        // SPAS2 carries BLINKER_CONTROL: continue the stock counter (stock + 1, CRC redone) so the receiver takes our
        // frame as the next one and the following stock frame as a repeat. With the host's own counter the two
        // sequences lined up only every 5.12 s (Tucson 11-12: one 0.4 s flash every ~5.1 s). SPAS1 (EPS) is left as is.
        // CanfdHazardTest (BLINKER_CONTROL 1 hazards / 2, only on cars without a camera 0x1ea; Tucson, 02_logs s79,
        // 11-24): with stock + 1 the lamps flickered at 10 Hz (on 66 ms / off 33 ms, hazard mode b1 5->0 each time) while
        // the parking ECU's own value-0 frames kept coming (it never answers 0x7B1). The stock hazard (2/1 blocks without
        // a 0) is clean, and a stock 0 ends it 52-115 ms later, so the receiver seems to take the repeated-counter stock 0
        // as a cancel. Test: stock - 1 for 1/2, so our frame trails the stock one and the next stock frame is 2 ahead of
        // ours. Receiver window +-1: the stock 0 is dropped (clean lamps); forward-only: ours is dropped (no lamp);
        // no counter check: same flicker. Kick/menu 3/4 (one-touch, clean with stock + 1) keep stock + 1.
        if (addr == 0x16A) {
          uint8_t blink = (GET_LEN(to_send) > 16U) ? (GET_BYTE(to_send, 16) >> 5U) : 0U;
          if ((blink == 1U) || (blink == 2U)) {
            hyundai_spas2_trail = true;
            hyundai_spas2_trail_us = now;
          } else if ((blink != 0U) || (get_ts_elapsed(now, hyundai_spas2_trail_us) >= HYUNDAI_SPAS2_TRAIL_US)) {
            hyundai_spas2_trail = false;
          } else {
            // value 0 inside a hazard session: keep trailing
          }
          uint8_t step = hyundai_spas2_trail ? 255U : 1U;  // 255 = -1 mod 256
          canfd_apply_counter_and_update_checksum(to_send, (uint8_t)(GET_BYTE(to_push, 2) + step));
        }
        send = true;
      }
    }
  }
  return send;
}

static int hyundai_canfd_fwd_hook(CANPacket_t* to_send) {
  const int bus_num = GET_BUS(to_send);
  const int addr = GET_ADDR(to_send);

  int bus_fwd = -1;
  uint32_t now = microsecond_timer_get();
  if (addr == 0x10B) {
    hyundai_alt2_overlay(to_send, now);
  }
  if (bus_num == 0) {
    bus_fwd = 2;
  }
  else if (bus_num == 2) {
    bus_fwd = 0;
  }
  else {
    return -1;
  }

  if (hyundai_canfd_cluster_rx_forwarding && (bus_num == 2)) {
    HyundaiCanfdCluster *cluster = hyundai_canfd_cluster_find(addr);
    if (cluster != NULL) {
      hyundai_canfd_cluster_forward(cluster, to_send, now);
      // One output per stock RX, including startup/stale fallback. Skip the
      // old direct-TX blocking timer, which could otherwise drop stock frames.
      return 0;
    }
  }

  if (hyundai_canfd_buffered_fwd) {
    CanfdBufferedFwd* bfwd = canfd_bfwd_find(addr, bus_fwd);
    if (bfwd != NULL) {
      CANPacket_t buffered_pkt;
      // A healthy 50 Hz SCC FIFO can be six frames deep. Only expire
      // entries after a break in the host or stock stream, never on depth.
      if (!bfwd->stock_seen || ((now - bfwd->last_stock_us) >= CANFD_BFWD_MOTION_MAX_US) ||
          ((now - bfwd->last_push_us) >= CANFD_BFWD_MOTION_MAX_US)) {
        canfd_bfwd_expire(bfwd, now);
      }
      bfwd->stock_seen = true;
      bfwd->last_stock_us = now;
      bool use_buffered = canfd_bfwd_pop(bfwd, &buffered_pkt);

      // queue가 비었으면 마지막 정상값을 1~2회 재사용
      if (!use_buffered) {
        use_buffered = canfd_bfwd_reuse_last(bfwd, &buffered_pkt);
        if (use_buffered) {
          uint32_t now_us = microsecond_timer_get();
          uint32_t push_age_us = now_us - bfwd->last_push_us;
          bfwd->reuse_diag_count++;
          bfwd->reuse_diag_exhausted += bfwd->reuse_left == 0U;
          if (push_age_us > bfwd->reuse_diag_max_age_us) {
            bfwd->reuse_diag_max_age_us = push_age_us;
          }
          if (bfwd->last_push_dt_us > bfwd->reuse_diag_max_dt_us) {
            bfwd->reuse_diag_max_dt_us = bfwd->last_push_dt_us;
          }

          // Panda serial output shares the SPI transport with CAN. Aggregate
          // reuse diagnostics so observing a queue underrun cannot amplify it.
          if ((bfwd->reuse_diag_last_us == 0U) ||
              ((now_us - bfwd->reuse_diag_last_us) >= CANFD_BFWD_DIAG_INTERVAL_US)) {
            print("reuse_diag:"); putui((uint32_t)addr);
            print(", count:"); putui(bfwd->reuse_diag_count);
            print(", exhausted:"); putui(bfwd->reuse_diag_exhausted);
            print(", q:"); putui((uint32_t)bfwd->count);
            print(", max_age_us:"); putui(bfwd->reuse_diag_max_age_us);
            print(", max_dt_us:"); putui(bfwd->reuse_diag_max_dt_us);
            print(", overflow:"); putui(bfwd->overflow_count);
            print(", trim:"); putui(bfwd->trim_count);
            print("\n");
            bfwd->reuse_diag_last_us = now_us;
            bfwd->reuse_diag_count = 0U;
            bfwd->reuse_diag_exhausted = 0U;
            bfwd->reuse_diag_max_age_us = 0U;
            bfwd->reuse_diag_max_dt_us = 0U;
          }
        }
      }

      if (use_buffered) {
        const uint32_t age_us = now - bfwd->last_pkt_us;
        if (age_us > bfwd->max_age_us) {
          bfwd->max_age_us = age_us;
        }
        uint8_t counter = hyundai_canfd_get_counter(to_send);

        canfd_copy_packet(to_send, &buffered_pkt);
        canfd_apply_counter_and_update_checksum(to_send, counter);

        return bus_fwd;
      }
    }
  }

  if (bus_num == 0) {
    if (canfd_should_block_fwd(2, addr, now)) {
      return -1;
    }
    if (addr == 0x4B9) {
      return -1;
    }
    return 2;
  }
  if (canfd_should_block_fwd(0, addr, now)) {
    return -1;
  }
  return 0;
}

static safety_config hyundai_canfd_init(uint16_t param) {
  hyundai_alt2_reset();
  hyundai_canfd_cluster_reset();

  for (int i = 0; canfd_tx_states[i].addr > 0; i++) {
    canfd_tx_states[i].timeout_us = (uint32_t)(1000000.0 / canfd_tx_states[i].hz) + 20000U;
    canfd_tx_states[i].last_tx_us = 0U;
    canfd_tx_states[i].last_tx_tick = 0U;
    canfd_tx_states[i].tx_active = false;
  }

  for (int i = 0; canfd_bfwd[i].addr > 0; i++) {
    canfd_bfwd_reset(&canfd_bfwd[i]);
  }
  for (int i = 0; i < 2; i++) {
    hyundai_spas_pb[i] = (HyundaiSpasPiggyback){0};
  }
  hyundai_spas2_trail = false;
  hyundai_spas2_trail_us = 0U;
  hyundai_spas_direct = GET_FLAG(param, 1024U);

  hyundai_common_init(param);

  gen_crc_lookup_table_16(0x1021, hyundai_canfd_crc_lut);
  hyundai_canfd_alt_buttons = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ALT_BUTTONS);
  hyundai_canfd_hda2_alt_steering = GET_FLAG(param, HYUNDAI_PARAM_CANFD_HDA2_ALT_STEERING);
  hyundai_canfd_buffered_fwd = hyundai_camera_scc;
  // Optional legacy host-TX path for cluster displays only; control FIFOs stay RX-paced.
  hyundai_canfd_cluster_rx_forwarding = hyundai_camera_scc && !GET_FLAG(param, HYUNDAI_PARAM_CANFD_CLUSTER_DIRECT_TX);

  // no long for radar-SCC HDA1 yet
  //if (!hyundai_canfd_hda2 && !hyundai_camera_scc) {
  //    hyundai_longitudinal = false;
  //}
  safety_config ret;
  if (hyundai_longitudinal) {
    if (hyundai_canfd_hda2) {
        print("hyundai safety canfd_hda2 long-");
        if(hyundai_camera_scc) print("camera_scc \n");
        else print("no camera_scc \n");
        if (hyundai_canfd_alt_buttons) {          // carrot : for CANIVAL 4TH HDA2
            print("hyundai safety canfd_hda2 long_alt_buttons\n");
            if (hyundai_camera_scc) ret = BUILD_SAFETY_CFG(hyundai_canfd_hda2_long_alt_buttons_rx_checks_scc2, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS);                
            else ret = BUILD_SAFETY_CFG(hyundai_canfd_hda2_long_alt_buttons_rx_checks, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS);
        }
        else {
            if (hyundai_camera_scc) ret = BUILD_SAFETY_CFG(hyundai_canfd_hda2_long_rx_checks_scc2, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS);
            else ret = BUILD_SAFETY_CFG(hyundai_canfd_hda2_long_rx_checks, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS);
        }
    } else {
      if(hyundai_canfd_alt_buttons) print("hyundai safety canfd_hda1 long alt_buttons\n");
      else print("hyundai safety canfd_hda1 long general_buttons\n");

      ret = hyundai_canfd_alt_buttons ? BUILD_SAFETY_CFG(hyundai_canfd_long_alt_buttons_rx_checks, HYUNDAI_CANFD_HDA1_TX_MSGS) : \
                                        BUILD_SAFETY_CFG(hyundai_canfd_long_rx_checks, HYUNDAI_CANFD_HDA1_TX_MSGS);
    }
  } else {
    print("hyundai safety canfd_hda2 stock");
    if (hyundai_camera_scc) print("camera_scc \n");
    else print("no camera_scc \n");
    if (hyundai_canfd_hda2 && hyundai_camera_scc) {
      if (hyundai_canfd_alt_buttons) { // carrot : for CANIVAL 4TH HDA2
        ret = hyundai_canfd_hda2_alt_steering ? BUILD_SAFETY_CFG(hyundai_canfd_hda2_alt_buttons_rx_checks_scc2, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS) : \
          BUILD_SAFETY_CFG(hyundai_canfd_hda2_alt_buttons_rx_checks_scc2, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS);
      }
      else {
        ret = hyundai_canfd_hda2_alt_steering ? BUILD_SAFETY_CFG(hyundai_canfd_hda2_rx_checks_scc2, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS) : \
          BUILD_SAFETY_CFG(hyundai_canfd_hda2_rx_checks_scc2, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS);
      }
    }else if (hyundai_canfd_hda2) {
        if (hyundai_canfd_alt_buttons) { // carrot : for CANIVAL 4TH HDA2
            ret = hyundai_canfd_hda2_alt_steering ? BUILD_SAFETY_CFG(hyundai_canfd_hda2_alt_buttons_rx_checks, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS) : \
                BUILD_SAFETY_CFG(hyundai_canfd_hda2_alt_buttons_rx_checks, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS);
        }
        else {
            ret = hyundai_canfd_hda2_alt_steering ? BUILD_SAFETY_CFG(hyundai_canfd_hda2_rx_checks, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS) : \
                BUILD_SAFETY_CFG(hyundai_canfd_hda2_rx_checks, HYUNDAI_CANFD_HDA2_LONG_TX_MSGS);
        }
    } else if (!hyundai_camera_scc) {
      static RxCheck hyundai_canfd_radar_scc_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
        HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      // Radar sends SCC messages on these cars instead of camera
      static RxCheck hyundai_canfd_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
        HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      ret = hyundai_canfd_alt_buttons ? BUILD_SAFETY_CFG(hyundai_canfd_radar_scc_alt_buttons_rx_checks, HYUNDAI_CANFD_HDA1_TX_MSGS) : \
                                        BUILD_SAFETY_CFG(hyundai_canfd_radar_scc_rx_checks, HYUNDAI_CANFD_HDA1_TX_MSGS);
    } else {
      // *** Non-HDA2 checks ***
      static RxCheck hyundai_canfd_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
        HYUNDAI_CANFD_ALT_BUTTONS_ADDR_CHECK(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      // Camera sends SCC messages on HDA1.
      // Both button messages exist on some platforms, so we ensure we track the correct one using flag
      static RxCheck hyundai_canfd_rx_checks[] = {
        HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
        HYUNDAI_CANFD_BUTTONS_ADDR_CHECK(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      ret = hyundai_canfd_alt_buttons ? BUILD_SAFETY_CFG(hyundai_canfd_alt_buttons_rx_checks, HYUNDAI_CANFD_HDA1_TX_MSGS) : \
                                        BUILD_SAFETY_CFG(hyundai_canfd_rx_checks, HYUNDAI_CANFD_HDA1_TX_MSGS);
    }
  }

  return ret;
}

const safety_hooks hyundai_canfd_hooks = {
  .init = hyundai_canfd_init,
  .rx = hyundai_canfd_rx_hook,
  .tx = hyundai_canfd_tx_hook,
  .fwd = hyundai_canfd_fwd_hook,
  .rx_tx = hyundai_canfd_rx_tx_hook,
  .get_counter = hyundai_canfd_get_counter,
  .get_checksum = hyundai_canfd_get_checksum,
  .compute_checksum = hyundai_common_canfd_compute_checksum,
};
