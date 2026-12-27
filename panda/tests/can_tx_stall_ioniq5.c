// The owner's Ioniq 5 PE (CAN-FD, camera SCC, 0xCB angle steering, blinker Kick, hidden paddles) through a stalled bus 0.
// The production hooks, rings and H7 process_can run against a fake clock and a one-frame transmitter: no Panda, and no
// proof of what the car's ECUs make of the gap. test_can_tx_stall_ioniq5.py cuts process_can out of fdcan.h.
// An argument prints the table without the checks, so that an older firmware source can be measured too.
#include <assert.h>
#include <string.h>
#include "fake_stm.h"
#include "config.h"
#include "can.h"
#include "health.h"
#include "faults.h"
typedef struct harness_configuration harness_configuration;
#include "boards/board_declarations.h"
#include "safety.h"
#include "main_definitions.h"
#include "drivers/harness_declarations.h"
struct harness_t harness;
void refresh_can_tx_slots_available(void) {}
bool can_init(uint8_t can_number) { (void)can_number; return true; }

typedef struct { uint32_t IR, TXFQS, TXBAR; } FDCAN_GlobalTypeDef;
typedef struct { uint32_t header[2]; uint32_t data_word[16]; } canfd_fifo;
static uint8_t fifo_memory[3U * 3384U] __attribute__((aligned(4)));
#define FDCAN_START_ADDRESS ((uintptr_t)fifo_memory)
#define FDCAN_OFFSET 3384UL
#define FDCAN_RX_FIFO_0_EL_CNT 46UL
#define FDCAN_RX_FIFO_0_EL_SIZE 72UL
#define FDCAN_TX_FIFO_EL_SIZE 72UL
#define FDCAN_IR_TFE 1U
#define FDCAN_TXFQS_TFQF (1U << 21)
#define FDCAN_TXFQS_TFQPI_Pos 16U
static FDCAN_GlobalTypeDef regs[3];
static FDCAN_GlobalTypeDef *cans[] = {&regs[0], &regs[1], &regs[2]};
#undef CANIF_FROM_CAN_NUM
#define CANIF_FROM_CAN_NUM(num) (cans[num])
#include "drivers/can_common.h"
#include "process_can.inc"

#define PARAM (1 | 4 | 8 | 16 | 1024 | 8192 | 32768)  // EV gas, long, camera SCC, HDA2, Kick mode 2/3, hidden paddles
#define STEP 250U     // one frame on the wire
#define WARM 1000000U
#define TAIL 1500000U
#define NEVER 0xFFFFFFFFU

typedef struct { uint32_t t; uint32_t taken; uint32_t addr; uint32_t host; uint8_t counter; uint8_t request; } Sent;
static Sent wire[8192];
static unsigned int wired;
static uint32_t origin, now;          // the firmware's timer is origin + now
static CANPacket_t slot;
static uint32_t slot_since;
static bool slot_full, strict = true;
static unsigned int reserve;          // extra 0x1A0 at the start: they stay in the camera-paced queue, so every later one is that much older
#define CHECK(expr) do { if (strict) { assert(expr); } } while (0)

static bool motion(uint32_t addr) { return (addr == 0xCBU) || (addr == 0x12AU) || (addr == 0x1A0U) || (addr == 0x110U); }
// free payload bytes that carry when the host made the command; 0 in the camera's own frames
static unsigned int stamp_at(uint32_t addr) { return (addr == 0x12AU) ? 10U : ((addr == 0xCBU) ? 12U : 24U); }

static void set_time(uint32_t t) { now = t; timer.CNT = origin + t; }

// What the FDCAN core does with TXBAR: take the frame, report a full FIFO until it is on the wire.
static void transmitter(void) {
  if (regs[0].TXBAR != 0U) {
    const canfd_fifo *f = (const canfd_fifo *)(FDCAN_START_ADDRESS + (FDCAN_RX_FIFO_0_EL_CNT * FDCAN_RX_FIFO_0_EL_SIZE));
    assert(!slot_full);
    slot = (CANPacket_t){.addr = f->header[0] >> 18, .data_len_code = (f->header[1] >> 16) & 0xFU};
    memcpy(slot.data, f->data_word, GET_LEN(&slot));
    regs[0].TXBAR = 0U;
    regs[0].TXFQS = FDCAN_TXFQS_TFQF;
    slot_since = now;
    slot_full = true;
  }
}

static void bus(bool stalled) {
  if (slot_full && !stalled && ((now - slot_since) >= STEP)) {
    Sent *s = &wire[wired++];
    assert(wired < (sizeof(wire) / sizeof(wire[0])));
    *s = (Sent){.t = now, .taken = slot_since, .addr = slot.addr, .counter = hyundai_canfd_get_counter(&slot), .request = slot.data[16]};
    if (motion(slot.addr)) {
      memcpy(&s->host, &slot.data[stamp_at(slot.addr)], 4);
    }
    slot_full = false;
    regs[0].TXFQS = 0U;
    process_can(0U);  // FDCAN1_IT1, TX FIFO empty
    transmitter();
  }
}

static void send(CANPacket_t *p, uint8_t bus_number, bool forwarded) {
  can_send(p, bus_number, forwarded);
  transmitter();
}

static CANPacket_t frame(uint32_t addr, uint8_t from, uint8_t dlc, uint8_t counter) {
  CANPacket_t p = {.addr = addr, .bus = from, .data_len_code = dlc, .fd = 1U};
  hyundai_canfd_set_counter(&p, counter);
  if (addr == 0x12AU) {
    p.data[6] = 8U;  // torque 0
  } else if (addr == 0x1A0U) {
    p.data[8] = 0x10U; p.data[16] = 0xFFU; p.data[17] = 0xF3U; p.data[18] = 0x3FU;  // engaged, 0 m/s2
  } else {
  }
  if (addr == 0x1CFU) {
    p.data[0] = hyundai_wheel_checksum(&p);
  } else {
    hyundai_canfd_update_checksum(&p);
  }
  return p;
}

static void host(uint32_t addr, uint8_t dlc) {
  CANPacket_t p = frame(addr, 0U, dlc, 0U);
  const uint32_t made = now + 1U;
  memcpy(&p.data[stamp_at(addr)], &made, 4);
  hyundai_canfd_update_checksum(&p);
  send(&p, 0U, false);
  assert(p.rejected == 0U);
}

// can_rx, from the forwarding to the frame sent right behind
static void received(CANPacket_t p) {
  CANPacket_t out = p;
  const int to = safety_fwd_hook(&out);
  if (to != -1) {
    send(&out, (uint8_t)to, true);
  }
  (void)safety_rx_hook(&p);
  if (safety_rx_tx_hook(&p, &out)) {
    send(&out, p.bus, true);
  }
}

// Bus 0 takes nothing from stall to release; camera and host are silent from pause to resume.
static void drive(uint32_t start, uint32_t stall, uint32_t release, uint32_t pause, uint32_t resume, uint32_t end) {
  origin = start;
  set_time(0U);
  assert(set_safety_hooks(SAFETY_HYUNDAI_CANFD, PARAM) == 0);
  relay_malfunction = false;
  for (uint8_t i = 0U; i < 3U; i++) {
    can_clear(can_queues[i]);
    regs[i] = (FDCAN_GlobalTypeDef){0};
  }
  slot_full = false;
  wired = 0U;
  uint32_t extra = reserve;
  for (uint32_t t = 0U; t < end; t += STEP) {
    set_time(t);
    bus((t >= stall) && (t < release));
    if ((t < pause) || (t >= resume)) {
      if ((t % 10000U) == 0U) {
        received(frame(0xCBU, 2U, 12U, (uint8_t)(t / 10000U)));
        received(frame(0x12AU, 2U, 10U, (uint8_t)(t / 10000U)));
      }
      if ((t % 20000U) == 5000U) {
        received(frame(0x1A0U, 2U, 13U, (uint8_t)(t / 20000U)));
        received(frame(0x160U, 2U, 10U, (uint8_t)(t / 20000U)));
      }
      if ((t % 10000U) == 3000U) {
        CANPacket_t hide = frame(0x1CFU, 0U, 8U, 0U);
        host(0xCBU, 12U);
        host(0x12AU, 10U);
        send(&hide, 0U, false);
        if ((t % 20000U) == 3000U) {
          host(0x1A0U, 13U);
          for (; (t > 100000U) && (extra > 0U); extra--) { host(0x1A0U, 13U); }
        }
      }
    }
    if ((t % 40000U) == 7000U) {  // the Kick's lamp, on and off in turn
      CANPacket_t lamp = frame(0x16AU, 0U, 13U, (uint8_t)(t / 40000U));
      lamp.data[16] = ((t % 80000U) == 7000U) ? 0x60U : 0U;
      hyundai_canfd_update_checksum(&lamp);
      send(&lamp, 0U, false);
      assert(lamp.rejected == 0U);
    }
    if ((t % 20000U) == 12000U) {  // the wheel with the left paddle held
      CANPacket_t wheel = frame(0x1CFU, 0U, 8U, (uint8_t)(t / 20000U));
      wheel.data[3] = 0x28U;
      wheel.data[0] = hyundai_wheel_checksum(&wheel);
      received(wheel);
    }
  }
}

static const uint32_t ORIGINS[] = {1000000U, 0U - (WARM + 60000U), 0U - WARM, 0U - (WARM + 1U)};  // the timer wraps in the stall

typedef struct { unsigned int old, burst, skipped[6]; uint32_t oldest, held, no_steer, no_speed, fresh; } Stall;

// A command's age counts from the moment the Panda got it from the host to the moment the transmitter takes it.
static Stall measure_stall(uint32_t start, uint32_t length) {
  static const uint32_t IDS[] = {0xCBU, 0x12AU, 0x1A0U, 0x160U, 0x16AU, 0x1CFU};
  static const uint32_t PERIOD[] = {10000U, 10000U, 20000U};
  const uint32_t release = WARM + length;
  Stall r = {0};
  drive(start, WARM, release, NEVER, NEVER, release + TAIL);
  uint32_t fresh = 0U, last = 0U, speed = 0U, last_speed = 0U;
  bool in_mailbox = true;  // the frame the hardware already had is not ours to take back
  for (unsigned int i = 0U; i < wired; i++) {
    const Sent *s = &wire[i];
    if (s->t < release) {
      last = (s->addr == 0xCBU) ? s->t : last;
      last_speed = (s->addr == 0x1A0U) ? s->t : last_speed;
      continue;
    }
    speed = ((speed == 0U) && (s->addr == 0x1A0U)) ? s->t : speed;
    const uint32_t age = motion(s->addr) ? (s->taken - (s->host - 1U)) : 0U;
    if (in_mailbox) {
      in_mailbox = false;
      r.held = motion(s->addr) ? (s->t - (s->host - 1U)) : 0U;
      if ((s->addr == 0xCBU) && (length < 10000U)) { fresh = s->t; }
      continue;
    }
    if (!motion(s->addr)) { continue; }
    if (age >= 100000U) {
      r.old++;
    } else if ((fresh == 0U) && (s->addr == 0xCBU)) {
      fresh = s->t;
    } else {
    }
    r.oldest = (age > r.oldest) ? age : r.oldest;
    r.burst += (s->t < (release + 20000U)) ? 1U : 0U;
  }
  r.fresh = fresh - release;
  r.no_steer = fresh - last;
  r.no_speed = speed - last_speed;
  for (unsigned int k = 0U; k < 6U; k++) {
    const Sent *before = NULL;
    for (unsigned int i = 0U; i < wired; i++) {
      const Sent *s = &wire[i];
      if ((s->addr != IDS[k]) || (s->t < (WARM / 2U))) { continue; }
      if (k < 3U) { CHECK(s->host != 0U); }  // never the camera's own command
      if (before != NULL) {
        const uint8_t mask = (k == 5U) ? 0xFU : 0xFFU;
        const uint8_t gap = (uint8_t)(s->counter - before->counter - 1U) & mask;
        CHECK((k >= 3U) || (s->host >= before->host));  // never back to an earlier request
        r.skipped[k] += gap;
        // a stall too short to call the backlog off costs only commands that were too old themselves
        if ((k < 3U) && (gap > 0U) && (length < 100000U)) { CHECK((s->taken - (s->host - 1U - PERIOD[k])) >= 100000U); }
        if (s->addr == 0x16AU) { CHECK(s->request == (((s->counter & 1U) == 0U) ? 0x60U : 0U)); }
      }
      before = s;
    }
    CHECK((before != NULL) && (before->t > (release + TAIL - 41000U)));
  }
  if (length <= 500000U) {  // later the ring is full and refuses what is new, as before
    CHECK((r.skipped[3] == 0U) && (r.skipped[4] == 0U) && (r.skipped[5] == 0U));
  }
  return r;
}

static void print_stall(uint32_t length, const Stall *r) {
  printf("stall %.2f ms: old commands %u (oldest %.2f ms, in the transmitter %.2f ms), commands in the first 20 ms %u, no 0xCB for %.2f ms, no 0x1A0 for %.2f ms, 0xCB %.2f ms after the release, skipped",
         length / 1000.0, r->old, r->oldest / 1000.0, r->held / 1000.0, r->burst, r->no_steer / 1000.0, r->no_speed / 1000.0, r->fresh / 1000.0);
  printf(" cb:%u 12a:%u 1a0:%u 160:%u 16a:%u 1cf:%u\n", r->skipped[0], r->skipped[1], r->skipped[2], r->skipped[3], r->skipped[4], r->skipped[5]);
}

static void test_stall(uint32_t length, bool print) {
  for (unsigned int o = 0U; o < (sizeof(ORIGINS) / sizeof(ORIGINS[0])); o++) {
    const Stall r = measure_stall(ORIGINS[o], length);
    if (print || !strict) { print_stall(length, &r); }
    CHECK(r.old == 0U);
    if (length <= 80000U) {
      CHECK((r.skipped[0] + r.skipped[1] + r.skipped[2]) == 0U);  // late, but all of it
    } else if (length >= 100000U) {
      CHECK(r.burst <= 6U);
      CHECK(r.fresh < 60000U);
    } else {
    }
  }
}

// The healthy 0x1A0 queue four deep, so that its commands are over 0.1 s old before they reach the ring.
static void test_reserve(uint32_t length) {
  reserve = 4U;
  for (unsigned int o = 0U; o < (sizeof(ORIGINS) / sizeof(ORIGINS[0])); o++) {
    const Stall r = measure_stall(ORIGINS[o], length);
    if (!strict) { printf("reserve "); print_stall(length, &r); }
    if (length < 20000U) {
      CHECK((r.old > 0U) && (r.skipped[2] == 0U));  // old as they are, they are the newest there is
    } else if (length < 100000U) {
      CHECK(r.oldest < 125000U);                 // the queue's own 102 ms and less than one period here
      CHECK(r.no_speed < (length + 30000U));     // the newest always goes
    } else {
    }
  }
  reserve = 0U;
}

// Camera and host both silent: a command left in the camera-paced queue must not greet the camera's return.
static void test_pause(uint32_t length) {
  const uint32_t resume = WARM + length;
  for (unsigned int o = 0U; o < (sizeof(ORIGINS) / sizeof(ORIGINS[0])); o++) {
    drive(ORIGINS[o], NEVER, NEVER, WARM, resume, resume + 100000U);
    unsigned int old = 0U, kept = 0U;
    uint32_t oldest = 0U;
    for (unsigned int i = 0U; i < wired; i++) {
      if (motion(wire[i].addr) && (wire[i].host != 0U) && (wire[i].t >= resume)) {
        const uint32_t age = wire[i].t - (wire[i].host - 1U);
        old += (age >= 101000U) ? 1U : 0U;  // up to 1 ms in the transmitter
        kept += (wire[i].host < WARM) ? 1U : 0U;
        oldest = (age > oldest) ? age : oldest;
      }
    }
    printf("pause %u ms: old commands %u (oldest command %u ms)\n", length / 1000U, old, oldest / 1000U);
    CHECK(old == 0U);
    CHECK((length > 100000U) || (kept > 0U));
  }
}

// The transmitter alone is stuck and the first command joins the ring late; and a long idle time is no stall.
static void test_slot(void) {
  for (unsigned int stuck = 0U; stuck < 2U; stuck++) {
    drive(ORIGINS[1], NEVER, NEVER, 0U, NEVER, 0U);
    CANPacket_t lkas = frame(0x110U, 0U, 13U, 1U);
    send(&lkas, 0U, false);
    assert(slot_full);
    if (stuck == 0U) { set_time(STEP); bus(false); }
    set_time(90000U);
    lkas = frame(0x110U, 0U, 13U, 2U);
    send(&lkas, 0U, false);
    set_time(100000U);
    bus(false);
    set_time(101000U);
    bus(false);
    CHECK(wired == ((stuck == 0U) ? 2U : 1U));
  }
}

int main(int argc, char **argv) {
  (void)argv;
  strict = argc == 1;
  test_stall(0U, true);
  test_stall(50000U, true);
  test_stall(99750U, true);
  test_stall(110000U, true);
  test_stall(500000U, true);
  test_stall(2000000U, true);
  for (uint32_t length = 0U; length <= 110000U; length += STEP) { test_stall(length, false); }
  for (uint32_t length = 0U; length <= 110000U; length += STEP) { test_reserve(length); }
  test_pause(50000U);
  test_pause(110000U);
  test_pause(500000U);
  test_slot();
  return 0;
}
