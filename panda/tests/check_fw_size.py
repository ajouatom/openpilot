#!/usr/bin/env python3
import subprocess
from collections import defaultdict


# The deployed F4 bootstub and application share this fixed handoff word.
F4_STACK_TOP = 0x2001FFFC
F4_DATA_BASE = 0x20020000


def check_f4_layout(sections):
  bss_size, bss = sections[".bss"]
  data_size, data = sections[".data"]
  reserved, base = sections["._user_heap_stack"]
  if not (0x20000000 <= bss <= bss + bss_size <= base and reserved >= 8192 and base + reserved <= F4_STACK_TOP):
    raise ValueError("F4 static RAM overlaps the stack or leaves less than 8 KiB")
  if not F4_DATA_BASE <= data <= data + data_size <= 0x20040000:
    raise ValueError("F4 .data outside upper SRAM1")
  print(f"F4 stack space before runtime use: {F4_STACK_TOP - (bss + bss_size)} bytes")


def check_space(file, mcu):
  MCUS = {
    "H7": {
      ".flash": 1024*1024, # FLASH
      ".dtcmram": 128*1024, # DTCMRAM
      ".itcmram": 64*1024, # ITCMRAM
      ".axisram": 320*1024, # AXI SRAM
      ".sram12": 32*1024, # SRAM1(16kb) + SRAM2(16kb)
      ".sram4": 16*1024, # SRAM4
      ".backup_sram": 4*1024, # SRAM4
    },
    "F4": {
      ".flash": 1024*1024, # FLASH
      ".sram1_low": F4_STACK_TOP - 0x20000000,
      ".sram1_high": 128*1024,
      ".ram_d1": 64*1024, # RAM2
    },
  }
  IGNORE_LIST = [
    ".ARM.attributes",
    ".comment",
    ".debug_line",
    ".debug_info",
    ".debug_abbrev",
    ".debug_aranges",
    ".debug_str",
    ".debug_ranges",
    ".debug_loc",
    ".debug_frame",
    ".debug_line_str",
    ".debug_rnglists",
    ".debug_loclists",
  ]
  FLASH = [
    ".isr_vector",
    ".text",
    ".rodata",
    ".data"
  ]
  RAM = [
    ".data",
    ".bss",
    "._user_heap_stack" # _user_heap_stack considered free?
  ]

  result = {}
  calcs = defaultdict(int)

  output = subprocess.check_output(["arm-none-eabi-size", "-x", "--format=sysv", file], text=True)
  sections = {}

  for row in output.split('\n'):
    pop = False
    line = row.split()
    if len(line) == 3 and line[0].startswith('.'):
      if line[0] in IGNORE_LIST:
        continue
      result[line[0]] = [line[1], line[2]]
      if line[0] in FLASH:
        calcs[".flash"] += int(line[1], 16)
        pop = True
      if line[0] in RAM:
        if mcu == "F4":
          sections[line[0]] = (int(line[1], 16), int(line[2], 16))
          region = ".sram1_high" if line[0] == ".data" else ".sram1_low"
        else:
          region = ".dtcmram"
        calcs[region] += int(line[1], 16)
        pop = True
      if pop:
        result.pop(line[0])

  if mcu == "F4":
    check_f4_layout(sections)

  if len(result):
    for line in result:
      calcs[line] += int(result[line][0], 16)

  print(f"=======SUMMARY FOR {mcu} FILE {file}=======")
  for line in calcs:
    if line in MCUS[mcu]:
      used_percent = (100 - (MCUS[mcu][line] - calcs[line]) / MCUS[mcu][line] * 100)
      print(f"SECTION: {line} size: {MCUS[mcu][line]} USED: {calcs[line]}({used_percent:.2f}%) FREE: {MCUS[mcu][line] - calcs[line]}")
    else:
      print(line, calcs[line])
  print()


if __name__ == "__main__":
  # red panda
  check_space("../board/obj/bootstub.panda_h7.elf", "H7")
  check_space("../board/obj/panda_h7.elf", "H7")
  # black panda
  check_space("../board/obj/bootstub.panda.elf", "F4")
  check_space("../board/obj/panda.elf", "F4")
  # jungle v1
  check_space("../board/jungle/obj/bootstub.panda_jungle.elf", "F4")
  check_space("../board/jungle/obj/panda_jungle.elf", "F4")
  # jungle v2
  check_space("../board/jungle/obj/bootstub.panda_jungle_h7.elf", "H7")
  check_space("../board/jungle/obj/panda_jungle_h7.elf", "H7")
