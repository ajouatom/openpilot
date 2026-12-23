// Host test of the production CAN-FD safety hooks: CANFD_HIDE_PADDLES (virtual gears: hidden paddles, limiter button).
// Build from the repository root (no NDEBUG: every check is an assert):
//   gcc -O1 -UNDEBUG -Ipanda/board -Ipanda -Iopendbc_repo/opendbc/safety
//     opendbc_repo/opendbc/safety/tests/hyundai_canfd_hide_paddles.c -o /tmp/hide-paddles && /tmp/hide-paddles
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

#define HIDE 8192              // HyundaiSafetyFlags.CANFD_HIDE_PADDLES
#define PE (1 | 4 | 8 | 16)    // EV gas, long, camera SCC, HDA2: Ioniq 5 PE
#define T0 1000000U

// frames of the owner's car, 2026-12-22 (route 6c seg 4, 11 and 21)
static const uint8_t REAL[][8] = {
  {0x2b, 0x40, 0, 0x2a, 0, 0, 0, 0},  // both paddles
  {0xf5, 0xb0, 0, 0x22, 0, 0, 0, 0},  // right
  {0x98, 0x10, 0, 0x28, 0, 0, 0, 0},  // left
  {0x29, 0xc0, 0, 0x20, 0, 0, 0, 0},  // nothing
  {0x4c, 0x10, 0, 0x2a, 0, 0, 0, 0},
  {0x5e, 0x70, 0, 0x20, 0, 0, 0, 0},
};

// the car's 0x2B5 around a warning, 2026-12-22 (route 6f seg 11): the frame before it, the first with it, one beside bit 6
static const uint8_t BEFORE[32] = {0x57, 0x43, 0xc7, 0x01, 0x00, 0x00, 0x8f, 0x00, 0x3d, 0x01, 0x9d, 0x34, 0xbc, 0x0c, 0x72, 0x00,
  0x93, 0x99, 0x0c, 0x00, 0x00, 0x2f, 0x15, 0x0a, 0x85, 0x02, 0x00, 0x7c, 0x09, 0x64, 0x2a, 0x00};
static const uint8_t WARNS[32] = {0x30, 0xc7, 0xc8, 0x01, 0x00, 0x01, 0x8f, 0x00, 0x3d, 0x01, 0x9d, 0x34, 0xbc, 0x0c, 0x72, 0x00,
  0x93, 0x99, 0x0c, 0x00, 0x00, 0x2f, 0x15, 0x0a, 0x85, 0x02, 0x00, 0x7c, 0x09, 0x64, 0x2a, 0x00};
static const uint8_t WARNS_TOO[32] = {0x68, 0x72, 0x39, 0x01, 0x00, 0x41, 0x00, 0x00, 0x3d, 0x01, 0x9d, 0x34, 0xc0, 0x1f, 0x72, 0x00,
  0x93, 0x99, 0x0c, 0x00, 0xf0, 0x2e, 0x15, 0x0a, 0x85, 0x02, 0x00, 0x7c, 0x64, 0x2a, 0x00, 0x00};

static CANPacket_t popup(const uint8_t *data, int bus) {
  CANPacket_t p = {0};
  p.addr = 0x2B5;
  p.bus = bus;
  p.fd = 1U;
  p.data_len_code = 13U;
  memcpy(p.data, data, 32);
  return p;
}

static CANPacket_t wheel(const uint8_t *data, int bus) {
  CANPacket_t p = {0};
  p.addr = 0x1CF;
  p.bus = bus;
  p.fd = 1U;
  p.data_len_code = 8U;
  memcpy(p.data, data, 8);
  return p;
}

static CANPacket_t pressed(uint8_t counter, uint8_t buttons, uint8_t paddles) {
  const uint8_t data[8] = {0, (uint8_t)(counter << 4), buttons, (uint8_t)(0x20U | paddles), 0, 0, 0, 0};
  CANPacket_t p = wheel(data, 0);
  p.data[0] = hyundai_wheel_checksum(&p);
  return p;
}

static void init(int param) {
  timer.CNT = T0;
  CHECK(set_safety_hooks(SAFETY_HYUNDAI_CANFD, param) == 0);
  controls_allowed = false;
  relay_malfunction = false;
}

// 0 refused, 1 sent, 3 taken as a request and not sent
static int tx(CANPacket_t p, uint32_t now) {
  timer.CNT = now;
  safety_tx_buffered_for_fwd = false;
  bool allowed = safety_tx_hook(&p);
  return (allowed ? 1 : 0) | (safety_tx_buffered_for_fwd ? 2 : 0);
}

static bool behind(CANPacket_t p, uint32_t now, CANPacket_t *out) {
  timer.CNT = now;
  return safety_rx_tx_hook(&p, out);
}

int main(void) {
  CANPacket_t out = {0};
  for (unsigned int i = 0; i < (sizeof(REAL) / sizeof(REAL[0])); i++) {
    CANPacket_t p = wheel(REAL[i], 0);
    CHECK(hyundai_wheel_checksum(&p) == REAL[i][0]);
  }

  // Without the flag, or without the camera harness or openpilot longitudinal: exactly as before.
  const int off[] = {PE, HIDE | (PE & ~8), HIDE | (PE & ~4)};
  for (unsigned int i = 0; i < (sizeof(off) / sizeof(off[0])); i++) {
    init(off[i]);
    CHECK((tx(pressed(1, 0, 0), T0) & 2) == 0);
    CHECK(!behind(wheel(REAL[0], 0), T0, &out));
  }

  // With the flag nothing happens until the host asks.
  init(PE | HIDE);
  CHECK(!behind(wheel(REAL[0], 0), T0, &out));
  CHECK(tx(pressed(1, 0, 0), T0) == 3);
  for (unsigned int i = 0; i < (sizeof(REAL) / sizeof(REAL[0])); i++) {
    CANPacket_t p = wheel(REAL[i], 0);
    memset(&out, 0, sizeof(out));
    bool paddle = (REAL[i][3] & 0x0AU) != 0U;
    CHECK(behind(p, T0 + 99999U, &out) == paddle);
    if (paddle) {
      // the wheel's own frame, counter included, only the paddles gone
      CHECK((out.addr == 0x1CFU) && (out.bus == 0U) && (out.fd == 1U) && (GET_LEN(&out) == 8U));
      CHECK((out.data[1] == p.data[1]) && (out.data[2] == p.data[2]) && (out.data[3] == 0x20U));
      CHECK(memcmp(&out.data[4], &p.data[4], 4) == 0);
      CHECK(out.data[0] == hyundai_wheel_checksum(&out));
      // it is a real frame of this car with nothing pressed: seen as 29 c0 .., 5e 70 .. and so on
      CHECK(!behind(out, T0 + 99999U, &p));
    }
  }
  // Every counter and button beside a paddle comes through.
  for (int counter = 0; counter < 16; counter++) {
    for (int buttons = 0; buttons < 256; buttons++) {
      CANPacket_t p = pressed(counter, buttons, 0x08);
      CHECK(behind(p, T0 + 5000U, &out));
      CHECK((out.data[1] == p.data[1]) && (out.data[2] == buttons) && (out.data[3] == 0x20U));
    }
  }
  // The camera's side, a broken frame and another length are left alone.
  CHECK(!behind(wheel(REAL[0], 2), T0 + 5000U, &out));
  CHECK(!behind(wheel(REAL[0], 1), T0 + 5000U, &out));
  CANPacket_t broken = wheel(REAL[0], 0);
  broken.data[0] ^= 1U;
  CHECK(!behind(broken, T0 + 5000U, &out));
  CANPacket_t longer = wheel(REAL[0], 0);
  longer.data_len_code = 9U;
  CHECK(!behind(longer, T0 + 5000U, &out));

  // 0.1 s without a request: the paddles are back, and stay back until the next one, also when the timer wraps.
  CHECK(!behind(wheel(REAL[0], 0), T0 + 100000U, &out));
  CHECK(!behind(wheel(REAL[0], 0), T0 + 5000U, &out));
  CHECK(tx(pressed(2, 0, 0), 0xFFFFFFF0U) == 3);
  CHECK(behind(wheel(REAL[1], 0), 0x00000100U, &out));
  CHECK(!behind(wheel(REAL[1], 0), 0x00020000U, &out));

  // The warning itself: taken back for 1 s after a paddle, asked or not, and nothing else in the frame.
  init(PE | HIDE);
  CHECK(GET_LEN(&(CANPacket_t){.data_len_code = 13U}) == 32U);
  CHECK(!behind(popup(WARNS, 0), T0, &out));  // no paddle yet
  CHECK(!behind(wheel(REAL[3], 0), T0, &out));
  CHECK(!behind(popup(WARNS, 0), T0, &out));  // a wheel frame alone is no paddle
  CHECK(!behind(wheel(REAL[1], 0), T0, &out));  // nobody asked: the car keeps its paddle
  CHECK(!behind(popup(BEFORE, 0), T0 + 100000U, &out));
  memset(&out, 0, sizeof(out));
  CHECK(behind(popup(WARNS, 0), T0 + 200000U, &out));
  CHECK((out.addr == 0x2B5U) && (out.bus == 0U) && (out.fd == 1U) && (GET_LEN(&out) == 32U));
  CHECK((out.data[2] == 0xc9U) && (out.data[5] == 0U) && (memcmp(&out.data[6], &WARNS[6], 26) == 0) && (memcmp(&out.data[3], &WARNS[3], 2) == 0));
  CHECK(hyundai_canfd_get_checksum(&out) == hyundai_common_canfd_compute_checksum(&out));
  // The same content one counter earlier becomes the car's own frame without the warning, checksum included.
  CANPacket_t earlier = popup(WARNS, 0);
  canfd_apply_counter_and_update_checksum(&earlier, 0xc6);
  CHECK(behind(earlier, T0 + 200000U, &out));
  CHECK(memcmp(out.data, BEFORE, 32) == 0);
  CHECK(!behind(out, T0 + 200000U, &earlier));
  CANPacket_t last = popup(WARNS, 0);
  canfd_apply_counter_and_update_checksum(&last, 0xff);
  CHECK(behind(last, T0 + 200000U, &out) && (out.data[2] == 0U));
  CANPacket_t other = popup(WARNS_TOO, 0);
  canfd_apply_counter_and_update_checksum(&other, 0x39);
  CHECK(behind(other, T0 + 999999U, &out) && (out.data[5] == 0x40U) && (out.data[2] == 0x3aU));
  CHECK(!behind(popup(WARNS, 2), T0 + 200000U, &out));
  CANPacket_t torn = popup(WARNS, 0);
  torn.data[9] ^= 1U;
  CHECK(!behind(torn, T0 + 200000U, &out));
  CANPacket_t brief = popup(WARNS, 0);
  brief.data_len_code = 12U;
  canfd_apply_counter_and_update_checksum(&brief, 0xc8);
  CHECK(!behind(brief, T0 + 200000U, &out));
  CHECK(!behind(popup(WARNS, 0), T0 + 1000000U, &out));
  CHECK(!behind(popup(WARNS, 0), T0 + 200000U, &out));  // until the next paddle
  CHECK(!behind(wheel(REAL[2], 0), T0 + 2000000U, &out));
  CHECK(behind(popup(WARNS, 0), T0 + 2100000U, &out));
  init(PE | HIDE);
  CHECK(!behind(popup(WARNS, 0), T0 + 200000U, &out));
  for (unsigned int i = 0; i < (sizeof(off) / sizeof(off[0])); i++) {
    init(off[i]);
    CHECK(!behind(wheel(REAL[1], 0), T0, &out));
    CHECK(!behind(popup(WARNS, 0), T0 + 1000U, &out));
  }

  // The limiter button: one request, or a burst of them, is one press, two wheel frames long, and only that.
  init(PE | HIDE);
  CHECK(!behind(wheel(REAL[3], 0), T0, &out));
  CHECK(tx(pressed(6, 0x20, 0), T0) == 3);
  CHECK(tx(pressed(7, 0x20, 0), T0 + 20000U) == 3);
  for (unsigned int i = 0; i < 2U; i++) {
    CANPacket_t p = pressed((uint8_t)(8U + i), 0, 0);
    memset(&out, 0, sizeof(out));
    CHECK(behind(p, T0 + 25000U + (i * 20000U), &out));
    // the wheel's own frame, counter included, and in it the button as the wheel sends it (20 20 00 .., 12-21 to 12-22)
    CHECK((out.addr == 0x1CFU) && (out.bus == 0U) && (out.fd == 1U) && (GET_LEN(&out) == 8U));
    CHECK((out.data[1] == p.data[1]) && (out.data[2] == 0x20U) && (out.data[3] == 0x20U) && (memcmp(&out.data[4], &p.data[4], 4) == 0));
    CHECK(out.data[0] == hyundai_wheel_checksum(&out));
    CHECK(tx(pressed(9, 0x20, 0), T0 + 30000U + (i * 20000U)) == 3);
  }
  // Held on and on by the host it is let go of all the same, for 0.15 s from the first request on.
  for (uint32_t late = 65000U; late < 150000U; late += 5000U) {
    CHECK(tx(pressed(1, 0x20, 0), T0 + late) == 3);
    CHECK(!behind(pressed(1, 0, 0), T0 + late, &out));
  }
  CHECK(tx(pressed(1, 0x20, 0), T0 + 149999U) == 3);
  CHECK(!behind(pressed(1, 0, 0), T0 + 149999U, &out));
  CHECK(tx(pressed(1, 0x20, 0), T0 + 150000U) == 3);
  CHECK(behind(pressed(2, 0, 0), T0 + 150000U, &out) && (out.data[2] == 0x20U));
  CHECK(behind(pressed(3, 0, 0), T0 + 170000U, &out) && (out.data[2] == 0x20U));
  CHECK(!behind(pressed(4, 0, 0), T0 + 190000U, &out));
  // A paddle in the same frames is still hidden, and goes on being hidden after the press.
  CHECK(tx(pressed(1, 0x20, 0), T0 + 600000U) == 3);
  CHECK(behind(pressed(5, 0, 0x02), T0 + 600100U, &out) && (out.data[2] == 0x20U) && (out.data[3] == 0x20U));
  CHECK(behind(pressed(6, 0, 0x08), T0 + 620000U, &out) && (out.data[2] == 0x20U) && (out.data[3] == 0x20U));
  CHECK(behind(pressed(7, 0, 0x0A), T0 + 640000U, &out) && (out.data[2] == 0U) && (out.data[3] == 0x20U));
  // The driver at any button ends it, and his own frame stays as it is.
  for (int buttons = 1; buttons < 256; buttons++) {
    init(PE | HIDE);
    CHECK(tx(pressed(1, 0x20, 0), T0) == 3);
    CHECK(!behind(pressed(2, (uint8_t)buttons, 0), T0 + 1000U, &out));
    CHECK(!behind(pressed(3, 0, 0), T0 + 21000U, &out));
  }
  // Too late, broken, from another side, at a relay fault, after a new start: nothing.
  init(PE | HIDE);
  CHECK(tx(pressed(1, 0x20, 0), T0) == 3);
  CHECK(!behind(pressed(2, 0, 0), T0 + 100000U, &out));
  CHECK(!behind(pressed(2, 0, 0), T0 + 5000U, &out));
  init(PE | HIDE);
  CHECK(tx(pressed(1, 0x20, 0), T0) == 3);
  CANPacket_t bent = pressed(2, 0, 0);
  bent.data[0] ^= 1U;
  CHECK(!behind(bent, T0 + 1000U, &out));
  CANPacket_t aside = pressed(2, 0, 0);
  aside.bus = 2;
  CHECK(!behind(aside, T0 + 1000U, &out));
  CHECK(behind(pressed(2, 0, 0), T0 + 2000U, &out) && (out.data[2] == 0x20U));
  relay_malfunction = true;
  CHECK(!behind(pressed(3, 0, 0), T0 + 22000U, &out));
  CHECK(tx(pressed(1, 0x20, 0), T0 + 400000U) == 0);
  init(PE | HIDE);
  CHECK(!behind(pressed(3, 0, 0), T0 + 1000U, &out));
  CHECK(tx(pressed(1, 0x20, 0), T0 + 2000U) == 3);  // a new start waits for nothing
  CHECK(behind(pressed(3, 0, 0), T0 + 3000U, &out));
  // What is left of a press that came too late, or from before a new start, does not wait for the next plain request.
  init(PE | HIDE);
  CHECK(tx(pressed(1, 0x20, 0), T0) == 3);
  CHECK(!behind(pressed(2, 0, 0), T0 + 100000U, &out));
  CHECK(tx(pressed(1, 0, 0), T0 + 110000U) == 3);
  CHECK(!behind(pressed(3, 0, 0), T0 + 120000U, &out));
  CHECK(tx(pressed(1, 0x20, 0), T0 + 300000U) == 3);
  init(PE | HIDE);
  CHECK(tx(pressed(1, 0, 0), T0) == 3);
  CHECK(!behind(pressed(3, 0, 0), T0 + 1000U, &out));
  // The first request right after the timer wrapped.
  init(PE | HIDE);
  CHECK(tx(pressed(1, 0x20, 0), 0x10U) == 3);
  CHECK(behind(pressed(2, 0, 0), 0x20U, &out) && (out.data[2] == 0x20U));
  // Without the flag the request is no request.
  for (unsigned int i = 0; i < (sizeof(off) / sizeof(off[0])); i++) {
    init(off[i]);
    CHECK((tx(pressed(1, 0x20, 0), T0) & 2) == 0);
    CHECK(!behind(pressed(2, 0, 0), T0 + 1000U, &out));
  }

  // Nothing else can be pressed through it: every other 0x1CF of the host on bus 0 is refused and asks for nothing.
  init(PE | HIDE);
  controls_allowed = true;
  for (int buttons = 0; buttons < 256; buttons++) {
    for (int paddles = 0; paddles < 16; paddles++) {
      bool nothing = ((buttons == 0) || (buttons == 0x20)) && ((paddles & 0x0A) == 0);
      CHECK(tx(pressed(3, buttons, paddles), T0) == (nothing ? 3 : 0));
    }
  }
  init(PE | HIDE);
  CHECK(tx(pressed(3, 2, 0), T0) == 0);
  CHECK(!behind(wheel(REAL[0], 0), T0, &out));
  // The camera still gets its copy of the buttons.
  CANPacket_t copy = pressed(3, 0, 0);
  copy.bus = 2;
  CHECK((tx(copy, T0) & 1) == 1);

  // A relay fault and a new start end it.
  CHECK(tx(pressed(4, 0, 0), T0) == 3);
  relay_malfunction = true;
  CHECK(!behind(wheel(REAL[0], 0), T0, &out));
  CHECK(tx(pressed(4, 0, 0), T0) == 0);
  init(PE | HIDE);
  CHECK(!behind(wheel(REAL[0], 0), T0, &out));

  // The blinker piggyback shares the hook and is not touched.
  init(PE | HIDE | 32768);
  CHECK(tx(pressed(5, 0, 0), T0) == 3);
  CHECK(behind(wheel(REAL[2], 0), T0 + 10U, &out));
  CHECK(out.data[3] == 0x20U);

  printf("hide paddles: %u checks passed\n", checks);
  return 0;
}
