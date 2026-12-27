#pragma once

// Only the three software TX rings have metadata. Never change the wire packet,
// RX ring, CAN checksums, or the safety hook's acceptance decision.
#define CAN_TX_STALL_US 100000U
#define CAN_TX_REPORT_US 20000U

typedef struct {
  uint32_t peak;
  uint32_t wait_us;
  uint32_t wait_id;
  uint32_t busy_us;
  uint32_t busy_id;
  uint32_t discarded;
} CanTxStats;

typedef struct {
  uint32_t queued_us[CAN_TX_BUFFER_SIZE];
  uint32_t made_us[CAN_TX_BUFFER_SIZE];  // when the host's command reached the Panda
  bool motion[CAN_TX_BUFFER_SIZE];
  uint32_t discard_left;
  bool stalled;
  bool pending;
  uint32_t request_us;
  uint32_t request_id;
  CanTxStats stats;
} CanTxMonitor;

static CanTxMonitor can_tx_monitor[CAN_QUEUES_ARRAY_SIZE];

static bool can_tx_motion(uint8_t bus, const CANPacket_t *pkt, bool forwarded) {
  bool motion = false;
  const uint32_t id = pkt->addr;
  const uint8_t len = GET_LEN(pkt);
  if ((pkt->extended == 0U) && (pkt->bus == bus)) {
    if (((current_safety_mode == SAFETY_HYUNDAI) || (current_safety_mode == SAFETY_HYUNDAI_LEGACY)) &&
        !forwarded && (bus == 0U)) {
      motion = ((len == 8U) && ((id == 0x340U) || (id == 0x420U) || (id == 0x421U) || (id == 0x389U))) ||
               ((len == 6U) && (id == 0x200U));
    }
    #ifdef CANFD
    // Unmodified stock forwarding retains the source bus. canfd_copy_packet
    // replaces it with the host destination on buffered camera-SCC outputs.
    const bool replacement = hyundai_canfd_buffered_fwd && (bus == 0U) &&
                             ((id == 0x12AU) || (id == 0xCBU) || (id == 0x1A0U));
    if ((current_safety_mode == SAFETY_HYUNDAI_CANFD) && (bus <= 1U) && (!forwarded || replacement)) {
      motion = ((len == 16U) && ((id == 0x50U) || (id == 0x12AU))) ||
               ((len == 32U) && ((id == 0x110U) || (id == 0x1A0U))) ||
               ((len == 24U) && (id == 0xCBU));
    }
    #endif
  }
  return motion;
}

static bool can_tx_push(uint8_t bus, const CANPacket_t *pkt, bool forwarded) {
  can_ring *q = can_queues[bus];
  CanTxMonitor *m = &can_tx_monitor[bus];
  ENTER_CRITICAL();
  const uint32_t slot = q->w_ptr;
  const bool pushed = can_push(q, pkt);
  if (pushed) {
    m->queued_us[slot] = microsecond_timer_get();
    m->motion[slot] = can_tx_motion(bus, pkt, forwarded);
    m->made_us[slot] = m->queued_us[slot];
    #ifdef CANFD
    // A forwarded motion frame has just come out of the camera-paced FIFO, where it already waited.
    const CanfdBufferedFwd *st = (forwarded && m->motion[slot]) ? canfd_bfwd_find((int)pkt->addr, bus) : NULL;
    if (st != NULL) {
      m->made_us[slot] = st->last_pkt_us;
    }
    #endif
    const uint32_t depth = CAN_TX_BUFFER_SIZE - 1U - can_slots_empty(q);
    if (depth > m->stats.peak) {
      m->stats.peak = depth;
    }
  }
  EXIT_CRITICAL();
  return pushed;
}

// Both drivers hold the transmit critical section. On a stall invalidate
// the motion backlog through the current tail, including its younger suffix.
// A per-packet age filter alone would replay the last 100 ms in a burst.
// Pass all other traffic in order, and never chase newly enqueued packets.
static bool can_tx_pop(uint8_t bus, CANPacket_t *pkt) {
  can_ring *q = can_queues[bus];
  CanTxMonitor *m = &can_tx_monitor[bus];
  const uint32_t now = microsecond_timer_get();
  // A busy hardware slot can predate the first queued message. Freeze
  // the backlog at release even if the oldest follower is slightly younger.
  if (m->stalled) {
    m->discard_left = CAN_TX_BUFFER_SIZE - 1U - can_slots_empty(q);
    m->stalled = false;
  }
  bool popped = false;
  bool freed = false;
  while ((q->r_ptr != q->w_ptr) && !popped) {
    const uint32_t slot = q->r_ptr;
    const uint32_t age = now - m->queued_us[slot];
    if (age > m->stats.wait_us) {
      m->stats.wait_us = age;
      m->stats.wait_id = q->elems[slot].addr;
    }
    if ((m->discard_left == 0U) && (age >= CAN_TX_STALL_US)) {
      m->discard_left = CAN_TX_BUFFER_SIZE - 1U - can_slots_empty(q);
    }
    // A shorter stall costs only the commands that are too old themselves. Age alone must not decide: in normal
    // driving one 0x1A0 in eleven is over 0.1 s old before it gets here. 20 ms in this ring is the slowest
    // command's period, so a newer one is already waiting behind it.
    const bool late = (age >= CAN_TX_REPORT_US) && ((now - m->made_us[slot]) >= CAN_TX_STALL_US);
    const bool discard = ((m->discard_left > 0U) || late) && m->motion[slot];
    if (m->discard_left > 0U) {
      m->discard_left--;
    }
    if (discard) {
      q->r_ptr = ((slot + 1U) == CAN_TX_BUFFER_SIZE) ? 0U : (slot + 1U);
      m->stats.discarded++;
      freed = true;
    } else {
      popped = can_pop(q, pkt);
    }
  }
  if (freed && !popped) {
    // The driver's usual refresh runs only when it obtains a packet.
    refresh_can_tx_slots_available();
  }
  return popped;
}

// Request to first observed free hardware slot, NOT proof of ACK. Includes
// arbitration, retries, resets and IRQ latency. Never abort a mailbox here.
static void can_tx_requested(uint8_t bus, uint32_t id) {
  CanTxMonitor *m = &can_tx_monitor[bus];
  m->request_us = microsecond_timer_get();
  m->request_id = id;
  m->pending = true;
}

static void can_tx_busy_sample(CanTxMonitor *m, uint32_t now) {
  const uint32_t busy = now - m->request_us;
  if (m->pending && (busy >= CAN_TX_STALL_US)) {
    m->stalled = true;
  }
  if (m->pending && (busy > m->stats.busy_us)) {
    m->stats.busy_us = busy;
    m->stats.busy_id = m->request_id;
  }
}

static void can_tx_slot_free(uint8_t bus) {
  CanTxMonitor *m = &can_tx_monitor[bus];
  if (m->pending) {
    can_tx_busy_sample(m, microsecond_timer_get());
    m->pending = false;
  }
}

#ifdef CANFD
static void can_tx_report_buffered(void) {
  for (int i = 0; canfd_bfwd[i].addr > 0; i++) {
    CanfdBufferedFwd *st = &canfd_bfwd[i];
    ENTER_CRITICAL();
    const uint32_t expired = st->expired;
    const uint32_t age = st->max_age_us;
    const uint32_t depth = st->count;
    st->expired = 0U;
    st->max_age_us = 0U;
    EXIT_CRITICAL();
    if (expired > 0U) {
      print("txq bfwd_id="); putui((uint32_t)st->addr);
      print(" q="); putui(depth);
      print(" max_us="); putui(age);
      print(" expired="); putui(expired);
      print("\n");
    }
  }
}
#endif

// Snapshot even a completely wedged bus. No serial output in the TX path.
static void can_tx_report(void) {
  #ifdef CANFD
  can_tx_report_buffered();
  #endif
  for (uint8_t bus = 0U; bus < PANDA_BUS_CNT; bus++) {
    can_ring *q = can_queues[bus];
    CanTxMonitor *m = &can_tx_monitor[bus];
    ENTER_CRITICAL();
    const uint32_t now = microsecond_timer_get();
    can_tx_busy_sample(m, now);
    const uint32_t depth = CAN_TX_BUFFER_SIZE - 1U - can_slots_empty(q);
    CanTxStats s = m->stats;
    m->stats = (CanTxStats){.peak = depth};
    if ((depth > 0U) && ((now - m->queued_us[q->r_ptr]) > s.wait_us)) {
      s.wait_us = now - m->queued_us[q->r_ptr];
      s.wait_id = q->elems[q->r_ptr].addr;
    }
    if ((depth > 0U) && ((now - m->queued_us[q->r_ptr]) >= CAN_TX_STALL_US)) {
      m->stalled = true;
    }
    EXIT_CRITICAL();
    if ((s.wait_us >= CAN_TX_REPORT_US) || (s.busy_us >= CAN_TX_REPORT_US) || (s.discarded > 0U)) {
      print("txq bus="); putui(bus);
      print(" q="); putui(depth);
      print(" peak="); putui(s.peak);
      print(" us="); putui(s.wait_us);
      print(" id="); putui(s.wait_id);
      print(" hw_us="); putui(s.busy_us);
      print(" hw_id="); putui(s.busy_id);
      print(" drop="); putui(s.discarded);
      print("\n");
    }
  }
}
