// Run the firmware rings and hooks with a fake microsecond timer and no hardware.
#include <assert.h>
#include <string.h>
#include "fake_stm.h"
#include "config.h"
#ifdef TEST_CLASSIC
// fake_stm.h defaults to CAN-FD. Exercise the F4 packet layout as well.
#undef CANFD
#define STM32F4
#endif
#include "can.h"
#include "health.h"
#include "faults.h"
typedef struct harness_configuration harness_configuration;
#include "boards/board_declarations.h"
#include "safety.h"
#include "main_definitions.h"
#include "drivers/harness_declarations.h"
struct harness_t harness;
static uint32_t refreshes;
void refresh_can_tx_slots_available(void) { refreshes++; }
void process_can(uint8_t can_number) { (void)can_number; }
bool can_init(uint8_t can_number) { (void)can_number; return true; }
#include "drivers/can_common.h"

static CANPacket_t frame(uint32_t addr, uint8_t bus, uint8_t dlc, uint8_t seq) {
  CANPacket_t p = {.addr = addr, .bus = bus, .data_len_code = dlc, .fd = dlc > 8U};
  p.data[3] = seq;
  can_set_checksum(&p);
  return p;
}

static void expect(uint8_t bus, CANPacket_t p) {
  CANPacket_t out;
  assert(can_tx_pop(bus, &out));
  assert(can_check_checksum(&out));
  assert(memcmp(&p, &out, CANPACKET_HEAD_SIZE + GET_LEN(&p)) == 0);
}

static void test_recovery(void) {
  CANPacket_t steer = frame(0x340U, 0U, 8U, 1U);
  CANPacket_t stock = frame(0x421U, 2U, 8U, 2U);
  CANPacket_t acc = frame(0x421U, 0U, 8U, 3U);
  CANPacket_t fresh = frame(0x421U, 0U, 8U, 4U);
  CanTxMonitor *m = &can_tx_monitor[0];
  current_safety_mode = SAFETY_HYUNDAI_LEGACY;
  timer.CNT = UINT32_MAX - 40000U;
  assert(can_tx_push(0U, &steer, false));
  assert(can_tx_push(0U, &stock, true));
  timer.CNT += 99999U;
  assert(can_tx_push(0U, &acc, false));
  timer.CNT++;
  expect(0U, stock);
  assert(can_tx_push(0U, &fresh, false));
  expect(0U, fresh);
  assert(m->stats.peak == 3U && m->stats.discarded == 2U);
  assert(m->stats.wait_us == 100000U && m->stats.wait_id == 0x340U);
  can_tx_report();
  assert(m->stats.discarded == 0U);
  // A stall can start before the first follower is enqueued.
  can_tx_requested(0U, steer.addr);
  timer.CNT += 90000U;
  assert(can_tx_push(0U, &acc, false));
  timer.CNT += 10000U;
  can_tx_slot_free(0U);
  assert(!can_tx_pop(0U, &fresh));
  assert(m->stats.busy_us == 100000U && m->stats.discarded == 1U);
  // Clear during a partial drain must not invalidate a new queue.
  assert(can_tx_push(0U, &stock, true));
  assert(can_tx_push(0U, &acc, false));
  timer.CNT += 166000U;
  expect(0U, stock);
  can_clear(can_queues[0]);
  assert(can_tx_push(0U, &fresh, false));
  timer.CNT += 99999U;
  expect(0U, fresh);
}

static void test_capacity(void) {
  CANPacket_t p = frame(0x340U, 0U, 8U, 1U);
  current_safety_mode = SAFETY_HYUNDAI;
  CANPacket_t pedal = frame(0x200U, 0U, 6U, 0U);
  assert(can_tx_motion(0U, &pedal, false));
  assert(!can_tx_motion(0U, &pedal, true));
  for (unsigned int i = 0; i < 10000U; i++) {
    p = frame(0x340U, 0U, 8U, (uint8_t)i);
    assert(can_tx_push(0U, &p, false));
    timer.CNT += 100U;
    expect(0U, p);
  }
  for (unsigned int i = 0; i < 415U; i++) {
    assert(can_tx_push(0U, &p, false));
  }
  assert(!can_tx_push(0U, &p, true));
  timer.CNT += 166000U;
  const uint32_t before = refreshes;
  assert(!can_tx_pop(0U, &p));
  assert(refreshes == before + 1U && can_slots_empty(can_queues[0]) == 415U);
  assert(can_tx_monitor[0].stats.peak == 415U);
  // Same ID on another platform must not inherit the previous classification.
  current_safety_mode = SAFETY_TOYOTA;
  assert(can_tx_push(0U, &p, false));
  current_safety_mode = SAFETY_HYUNDAI;
  timer.CNT += 200000U;
  expect(0U, p);
  CANPacket_t other = frame(0x200U, 0U, 8U, 2U);
  assert(!can_tx_motion(0U, &other, false));
  p.extended = 1U;
  assert(!can_tx_motion(0U, &p, false));
}

#ifdef CANFD
static void test_camera(void) {
  assert(set_safety_hooks(SAFETY_HYUNDAI_CANFD, 29U) == 0);
  relay_malfunction = false;
  CANPacket_t host = frame(0x12AU, 0U, 10U, 17U);
  CANPacket_t stock = frame(0x12AU, 2U, 10U, 99U);
  CANPacket_t p = stock;
  assert(safety_fwd_hook(&p) == 0);
  assert(!can_tx_motion(0U, &p, true));
  can_send(&host, 0U, false);
  timer.CNT += 10000U;
  can_send(&host, 0U, false);
  p = stock;
  assert(safety_fwd_hook(&p) == 0 && p.data[3] == 17U);
  assert(can_tx_motion(0U, &p, true));
  CANPacket_t other = frame(0x200U, 0U, 8U, 2U);
  assert(!can_tx_motion(0U, &other, false));
  can_send(&p, 0U, true);
  CANPacket_t direct = frame(0x110U, 1U, 13U, 20U);
  assert(can_tx_push(1U, &direct, false));
  timer.CNT += 166000U;
  assert(!can_tx_pop(0U, &p));
  assert(!can_tx_pop(1U, &p));
  // Both a queued host command and the reuse cache expired.
  p = stock;
  assert(safety_fwd_hook(&p) == 0 && p.data[3] == 99U);
  assert(canfd_bfwd_find(0x12A, 0)->expired == 2U);
  can_tx_report();
  // A fresh push after a gap must not re-arm a stale prefill entry.
  can_send(&host, 0U, false);
  timer.CNT += 100000U;
  host.data[3] = 42U;
  can_send(&host, 0U, false);
  p = stock;
  assert(safety_fwd_hook(&p) == 0 && p.data[3] == 99U);
  timer.CNT += 10000U;
  can_send(&host, 0U, false);
  p = stock;
  assert(safety_fwd_hook(&p) == 0 && p.data[3] == 42U);
}

static void test_continuous_scc(void) {
  // At 50 Hz the front of a healthy full buffer can be 100 ms old.
  // An uninterrupted stream must preserve the original order.
  assert(set_safety_hooks(SAFETY_HYUNDAI_CANFD, 29U) == 0);
  CanfdBufferedFwd *scc = canfd_bfwd_find(0x1A0, 0);
  CANPacket_t stock = frame(0x1A0U, 2U, 13U, 99U);
  assert(safety_fwd_hook(&stock) == 0);
  for (uint8_t i = 0U; i < 6U; i++) {
    CANPacket_t p = frame(0x1A0U, 0U, 13U, i);
    canfd_bfwd_push(scc, &p);
    timer.CNT += 20000U;
  }
  // Establish continuous stock cadence for the standing backlog.
  scc->last_stock_us = timer.CNT - 20000U;
  for (uint8_t i = 0U; i < 30U; i++) {
    CANPacket_t p = stock;
    assert(safety_fwd_hook(&p) == 0 && p.data[3] == i);
    CANPacket_t next = frame(0x1A0U, 0U, 13U, i + 6U);
    canfd_bfwd_push(scc, &next);
    timer.CNT += 20000U;
  }
  assert(scc->expired == 0U);
  timer.CNT += 150000U;
  assert(safety_fwd_hook(&stock) == 0 && stock.data[3] == 99U);
  assert(scc->count == 0U && !scc->has_last_pkt);
}
#endif

int main(void) {
  test_recovery();
  test_capacity();
  #ifdef CANFD
  test_camera();
  test_continuous_scc();
  #endif
  return 0;
}
