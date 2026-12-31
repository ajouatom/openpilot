// Host test of the production classic-CAN safety RX hook: CLU11_CRUISE_BUTTONS (Elantra CN7 broadcasts an unrelated
// 0x3EF, its cruise buttons are on CLU11). Port of carrot-wip test_hyundai.py test_cn7_and_casper_cruise_sources.
// Build from the repository root (no NDEBUG: every check is an assert):
//   gcc -O1 -UNDEBUG -Ipanda/board -Ipanda -Iopendbc_repo/opendbc/safety
//     opendbc_repo/opendbc/safety/tests/hyundai_clu11_buttons.c -o /tmp/clu11 && /tmp/clu11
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

#define LONG_CAMERA (4 | 8)
#define EV 1
#define CGW 1024    // HyundaiSafetyFlags.CLASSIC_CGW_BLINKER
#define CLU11 2048  // HyundaiSafetyFlags.CLU11_CRUISE_BUTTONS

static void rx(bool clu11, int button, bool main_button, int bus, int length_change) {
  CANPacket_t pkt = {0};
  pkt.addr = clu11 ? 0x4F1 : 0x3EF;
  pkt.bus = bus;
  pkt.data_len_code = (clu11 ? 4 : 8) + length_change;
  if (clu11) {
    pkt.data[0] = button | (main_button ? 8 : 0);
  } else {
    pkt.data[7] = (button << 4) | (main_button ? 4 : 0);
  }
  current_hooks->rx(&pkt);
}

int main(void) {
  // Reconfigure in both directions to catch a latched alternate source. The CGW1 blinker bit changes nothing.
  const struct { int param; bool cn7; } cars[] = {{EV, false}, {CLU11, true}, {CLU11 | CGW, true}, {EV | CGW, false}};
  for (int i = 0; i < 4; i++) {
    bool cn7 = cars[i].cn7;
    CHECK(set_safety_hooks(SAFETY_HYUNDAI, LONG_CAMERA | cars[i].param) == 0);
    rx(false, 0, false, 0, 0);
    // A different bus or malformed DLC must not toggle MAIN.
    for (int clu11 = 0; clu11 < 2; clu11++) {
      rx(clu11, 0, true, 2, 0);
      CHECK(!acc_main_on);
      rx(clu11, 0, true, 0, -1);
      CHECK(!acc_main_on);
    }
    rx(!cn7, 0, true, 0, 0);
    CHECK(!acc_main_on);
    rx(cn7, 0, true, 0, 0);
    CHECK(acc_main_on);
    rx(cn7, 0, false, 0, 0);
    for (int button = 1; button < 3; button++) {
      rx(!cn7, button, false, 0, 0);
      rx(!cn7, 0, false, 0, 0);
      CHECK(!controls_allowed);
      rx(cn7, button, false, 0, 0);
      rx(!cn7, 0, false, 0, 0);
      CHECK(!controls_allowed);
      rx(cn7, 0, false, 0, 0);
      CHECK(controls_allowed);
      rx(!cn7, 4, false, 0, 0);
      CHECK(controls_allowed);
      rx(cn7, 4, false, 0, 0);
      CHECK(!controls_allowed);
    }
  }
  printf("%u checks passed\n", checks);
  return 0;
}
