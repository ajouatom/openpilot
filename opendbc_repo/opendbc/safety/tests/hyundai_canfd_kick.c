// Host test of the production CAN-FD safety hooks: CanfdBlinkerKick admission behind the CANFD_BLINKER_KICK gate, the
// joongyu01/carrot-wip-dev additions inside it (SPAS2 stock-field echo, CANFD_SPAS_DIRECT) and the piggyback.
// Build from the repository root (no NDEBUG: every check is an assert):
//   gcc -O1 -UNDEBUG -Ipanda/board -Ipanda -Iopendbc_repo/opendbc/safety
//     opendbc_repo/opendbc/safety/tests/hyundai_canfd_kick.c -o /tmp/canfd-kick && /tmp/canfd-kick
#include <assert.h>
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include "fake_stm.h"
#include "can.h"
bool safety_tx_buffered_for_fwd = false;
#include "faults.h"
#include "safety.h"

static unsigned int checks = 0;
#define CHECK(expr) do { checks++; assert(expr); } while (0)

#define KICK 32768    // HyundaiSafetyFlags.CANFD_BLINKER_KICK
#define DIRECT 1024   // joongyu01/carrot-wip-dev CANFD_SPAS_DIRECT (CanfdBlinkerKickMode 2/3)
#define LEASE 4096    // CANFD_SPAS_BLINKERS
#define HDA2 (1 | 4 | 8 | 16)  // EV gas, long, camera SCC, HDA2 (Ioniq 5 PE)
#define HDA1 (1 | 4 | 8)       // camera SCC without HDA2 (Tucson HDA1)
#define T0 1000000U

static CANPacket_t fd(int addr, int bus, int len) {
  CANPacket_t p = {0};
  p.addr = addr;
  p.bus = bus;
  p.fd = 1U;
  for (unsigned int i = 0; i < 16U; i++) {
    if (dlc_to_len[i] == len) p.data_len_code = i;
  }
  return p;
}

static void crc(CANPacket_t *p) {
  uint32_t c = hyundai_common_canfd_compute_checksum(p);
  p->data[0] = c & 0xFFU;
  p->data[1] = (c >> 8) & 0xFFU;
}

// SPAS1 (0x165, 24 bytes) / SPAS2 (0x16A, 32 bytes, BLINKER_CONTROL in byte 16 bits 5..7), otherwise zero
static CANPacket_t spas(int addr, uint8_t counter, uint8_t blink) {
  CANPacket_t p = fd(addr, 0, (addr == 0x165) ? 24 : 32);
  p.data[2] = counter;
  if (addr == 0x16A) p.data[16] = blink << 5;
  crc(&p);
  return p;
}

static CANPacket_t with(CANPacket_t p, int i, uint8_t value) {
  p.data[i] = value;
  crc(&p);
  return p;
}

static CANPacket_t uds(int bus, uint32_t word, uint8_t byte4) {
  CANPacket_t p = fd(0x7B1, bus, 8);
  for (int i = 0; i < 4; i++) p.data[i] = (word >> (8 * i)) & 0xFFU;
  p.data[4] = byte4;
  return p;
}

static void init(int param) {
  CHECK(set_safety_hooks(SAFETY_HYUNDAI_CANFD, param) == 0);
  controls_allowed = false;
  relay_malfunction = false;
  timer.CNT = T0;
}

// 0 refused, 1 allowed and queued by the caller, 3 allowed but held here for the rx_tx hook (can_send does not queue)
static int tx(CANPacket_t p, uint32_t now) {
  timer.CNT = now;
  safety_tx_buffered_for_fwd = false;
  bool allowed = safety_tx_hook(&p);
  return (allowed ? 1 : 0) | (safety_tx_buffered_for_fwd ? 2 : 0);
}

// a frame of the stock stream arrives on bus 0: true when our held frame goes out right behind it (copied to out)
static bool stock(CANPacket_t p, uint32_t now, CANPacket_t *out) {
  timer.CNT = now;
  CHECK(safety_rx_hook(&p));
  return safety_rx_tx_hook(&p, out);
}

// the car's own SPAS2 as joongyu01/carrot-wip-dev echoes it: GV80 (bytes 3/4 01, 10..13 80, 15 03, 20 10, and 18 = 40
// with a lamp request), Ioniq 5 (3/4 01, 14/15 03)
static CANPacket_t gv80(uint8_t counter, uint8_t blink) {
  CANPacket_t p = spas(0x16A, counter, blink);
  p.data[3] = 0x01; p.data[4] = 0x01;
  for (int i = 10; i <= 13; i++) p.data[i] = 0x80;
  p.data[15] = 0x03; p.data[20] = 0x10;
  if (blink != 0U) p.data[18] = 0x40;
  crc(&p);
  return p;
}

int main(void) {
  CANPacket_t out = {0};

  // The gate is unchanged: without CANFD_BLINKER_KICK on a camera-SCC harness (or with the lease) nothing is admitted.
  const int closed[] = {HDA2, HDA1, HDA2 | DIRECT, (HDA2 & ~8) | KICK, (HDA2 & ~8) | KICK | DIRECT, HDA2 | KICK | LEASE};
  for (unsigned int i = 0; i < (sizeof(closed) / sizeof(closed[0])); i++) {
    init(closed[i]);
    CHECK(tx(spas(0x165, 1, 0), T0) == 0);
    CHECK(tx(spas(0x16A, 1, 3), T0) == 0);
    CHECK(tx(gv80(1, 3), T0) == 0);
    CHECK(tx(uds(0, 0x00031002U, 0), T0) == 0);
    CHECK(tx(uds(1, 0x00011002U, 0), T0) == 0);
    CHECK(!stock(spas(0x16A, 5, 0), T0 + 1000U, &out));
  }

  // With the Kick, no stock stream: the frames go straight out. BLINKER_CONTROL is 0/3/4 only.
  const int open[] = {HDA2 | KICK, HDA1 | KICK, HDA2 | KICK | DIRECT};
  for (unsigned int i = 0; i < (sizeof(open) / sizeof(open[0])); i++) {
    init(open[i]);
    CHECK(tx(spas(0x165, 1, 0), T0) == 1);
    for (uint8_t blink = 0; blink < 8U; blink++) {
      bool lamp = (blink == 0U) || (blink == 3U) || (blink == 4U);
      CHECK(tx(spas(0x16A, 1, blink), T0) == (lamp ? 1 : 0));  // 1/2/5-7 (hazard tests) stay refused
    }
    CHECK(tx(with(spas(0x16A, 1, 3), 16, 0x61), T0) == 0);  // only the three BLINKER_CONTROL bits of byte 16
    // SPAS1 stays all zero: no steering request (byte 3 4B, mode in byte 11, angle in bytes 12/13), no stock echo
    CHECK(tx(with(spas(0x165, 1, 0), 3, 0x4B), T0) == 0);
    CHECK(tx(with(spas(0x165, 1, 0), 11, 0x10), T0) == 0);
    CHECK(tx(with(spas(0x165, 1, 0), 12, 0x01), T0) == 0);
    CHECK(tx(with(spas(0x165, 1, 0), 3, 0x01), T0) == 0);

    // SPAS2 stock-field echo: exactly the constants the car's own frame carries
    CHECK(tx(gv80(1, 3), T0) == 1);
    CHECK(tx(gv80(1, 4), T0) == 1);
    CHECK(tx(gv80(1, 0), T0) == 1);
    CHECK(tx(with(gv80(1, 3), 3, 0x26), T0) == 1);   // GV80 byte 3 while its parking system is armed
    CHECK(tx(with(with(with(with(spas(0x16A, 1, 3), 3, 0x01), 4, 0x01), 14, 0x03), 15, 0x03), T0) == 1);  // Ioniq 5
    const struct { int byte; uint8_t value; } bad[] = {
      {3, 0x02}, {4, 0x26}, {4, 0x02}, {10, 0x81}, {11, 0x40}, {12, 0x01}, {13, 0x7F}, {14, 0x04}, {15, 0x01},
      {18, 0x41}, {18, 0x80}, {20, 0x11}, {20, 0x40}, {5, 0x01}, {9, 0x80}, {17, 0x01}, {19, 0x40}, {21, 0x10}, {31, 0x01},
    };
    for (unsigned int k = 0; k < (sizeof(bad) / sizeof(bad[0])); k++) {
      CHECK(tx(with(gv80(1, 3), bad[k].byte, bad[k].value), T0) == 0);
    }

    // APRK UDS: extended session, disable rx/tx (no response), default session, tester present; ECAN 0 and ACAN 1
    const uint32_t good[] = {0x00031002U, 0x01832803U, 0x00011002U, 0x00803E02U};
    for (int bus = 0; bus < 3; bus++) {
      for (unsigned int k = 0; k < 4U; k++) {
        CHECK(tx(uds(bus, good[k], 0), T0) == ((bus < 2) ? 1 : 0));
        CHECK(tx(uds(bus, good[k], 1), T0) == 0);  // bytes 4..7 must be zero
      }
      CHECK(tx(uds(bus, 0x01032803U, 0), T0) == 0);  // 28 03 01 belongs to the lease, not the Kick
      CHECK(tx(uds(bus, 0x00011102U, 0), T0) == 0);  // ECU reset
      CHECK(tx(uds(bus, 0x00021002U, 0), T0) == 0);  // programming session
    }

    // a relay malfunction closes everything
    relay_malfunction = true;
    CHECK(tx(spas(0x16A, 1, 3), T0) == 0);
    CHECK(tx(uds(0, 0x00031002U, 0), T0) == 0);
    relay_malfunction = false;
  }

  // Piggyback (no DIRECT): while the stock stream is on the bus our frame is held and sent behind the next stock one.
  const int held[] = {HDA2 | KICK, HDA1 | KICK};
  for (unsigned int i = 0; i < (sizeof(held) / sizeof(held[0])); i++) {
    init(held[i]);
    CHECK(!stock(spas(0x16A, 40, 0), T0, &out));                 // nothing pending yet
    CHECK(tx(spas(0x16A, 7, 3), T0 + 5000U) == 3);               // held, not queued
    CHECK(stock(spas(0x16A, 41, 0), T0 + 20000U, &out));
    CHECK((GET_ADDR(&out) == 0x16A) && (GET_BUS(&out) == 0) && (GET_LEN(&out) == 32));
    CHECK((out.data[16] == 0x60U) && (out.data[2] == 42U));      // our lamp request, the stock counter continued
    CHECK(hyundai_canfd_get_checksum(&out) == hyundai_common_canfd_compute_checksum(&out));
    CHECK(!stock(spas(0x16A, 42, 0), T0 + 40000U, &out));        // sent once

    // the stock-field echo rides the same way
    CHECK(tx(gv80(9, 4), T0 + 45000U) == 3);
    CHECK(stock(spas(0x16A, 43, 0), T0 + 60000U, &out));
    CHECK((out.data[16] == 0x80U) && (out.data[18] == 0x40U) && (out.data[3] == 0x01U) && (out.data[2] == 44U));
    CHECK(hyundai_canfd_get_checksum(&out) == hyundai_common_canfd_compute_checksum(&out));

    // SPAS1 is held too and leaves as the host built it (its own counter)
    CHECK(stock(spas(0x165, 10, 0), T0 + 61000U, &out) == false);
    CHECK(tx(spas(0x165, 77, 0), T0 + 62000U) == 3);
    CHECK(stock(spas(0x165, 11, 0), T0 + 81000U, &out));
    CHECK((GET_ADDR(&out) == 0x165) && (GET_LEN(&out) == 24) && (out.data[2] == 77U));

    // a held frame older than 50 ms is dropped; a malformed stock frame carries nothing and keeps the frame waiting
    CHECK(tx(spas(0x16A, 8, 3), T0 + 85000U) == 3);
    CHECK(!stock(spas(0x16A, 45, 0), T0 + 136000U, &out));
    CHECK(tx(spas(0x16A, 9, 3), T0 + 140000U) == 3);
    CANPacket_t broken = spas(0x16A, 46, 0);
    broken.data[0] ^= 0x01U;
    timer.CNT = T0 + 150000U;
    CHECK(!safety_rx_tx_hook(&broken, &out));
    CHECK(stock(spas(0x16A, 46, 0), T0 + 156000U, &out));

    // a relay malfunction: the held frame is not sent
    CHECK(tx(spas(0x16A, 10, 3), T0 + 160000U) == 3);
    relay_malfunction = true;
    timer.CNT = T0 + 176000U;
    CANPacket_t next = spas(0x16A, 47, 0);
    CHECK(!safety_rx_tx_hook(&next, &out));
    relay_malfunction = false;

    // 100 ms after the last stock frame the stream counts as gone: straight out again
    CHECK(tx(spas(0x16A, 11, 3), T0 + 300000U) == 1);
  }

  // CANFD_SPAS_DIRECT: never held, with or without a stock stream; the content rules are the same (checked above).
  init(HDA2 | KICK | DIRECT);
  CHECK(!stock(spas(0x16A, 40, 0), T0, &out));
  CHECK(!stock(spas(0x165, 40, 0), T0, &out));
  CHECK(tx(spas(0x16A, 7, 3), T0 + 5000U) == 1);
  CHECK(tx(spas(0x165, 7, 0), T0 + 5000U) == 1);
  CHECK(tx(gv80(8, 4), T0 + 6000U) == 1);
  CHECK(!stock(spas(0x16A, 41, 0), T0 + 20000U, &out));
  CHECK(!stock(spas(0x165, 41, 0), T0 + 20000U, &out));
  // the flag is read at init only: the next init without it holds again
  init(HDA2 | KICK);
  CHECK(!stock(spas(0x16A, 40, 0), T0, &out));
  CHECK(tx(spas(0x16A, 7, 3), T0 + 5000U) == 3);

  // CanfdBlinkerKickMode 2/3 on every camera-SCC variant card may report for the car (openpilot or stock longitudinal,
  // alt buttons, alt steering, cluster direct TX, HDA1): direct next to a live stock stream; without the Kick, refused.
  const int variants[] = {HDA2, HDA2 & ~4, (HDA2 & ~4) | 32, HDA2 | 128, HDA2 | 2048, HDA1, HDA1 & ~4};
  for (unsigned int i = 0; i < (sizeof(variants) / sizeof(variants[0])); i++) {
    init(variants[i] | KICK | DIRECT);
    CHECK(!stock(spas(0x16A, 40, 0), T0, &out));
    CHECK(tx(spas(0x16A, 7, 3), T0 + 5000U) == 1);         // queued as it comes, not held
    CHECK(tx(spas(0x165, 7, 0), T0 + 5000U) == 1);
    CHECK(tx(uds(1, 0x00031002U, 0), T0 + 5000U) == 1);    // APRK 10 03 on ACAN as well
    CHECK(!stock(spas(0x16A, 41, 0), T0 + 20000U, &out));  // nothing rides behind the stock frame
    init(variants[i] | DIRECT);
    CHECK(tx(spas(0x16A, 7, 3), T0 + 5000U) == 0);
    CHECK(tx(spas(0x165, 7, 0), T0 + 5000U) == 0);
    CHECK(tx(uds(0, 0x00031002U, 0), T0 + 5000U) == 0);
  }

  printf("Hyundai CAN-FD Kick production safety: %u checks passed\n", checks);
  return 0;
}
