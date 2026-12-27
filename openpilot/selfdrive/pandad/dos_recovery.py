"""Startup-only fallback for a C3 DOS which still enumerates but cannot answer USB reads."""
from contextlib import closing, contextmanager
from pathlib import Path
import re
import struct
import time

import usb1

from panda import FW_PATH, McuType, Panda, PandaDFU
from panda.firmware_version import firmware_source_version
from openpilot.common.swaglog import cloudlog
from openpilot.system.hardware import HARDWARE


USB_READ_ERRORS = (usb1.USBErrorTimeout, usb1.USBErrorPipe, usb1.USBErrorIO, usb1.USBErrorOverflow)


class PandaReadError(Exception):
  pass


@contextmanager
def startup_read(serial: str):
  # Do not count firmware file/flash failures or an intentional reset/disconnect.
  try:
    yield
  except (*USB_READ_ERRORS, struct.error) as exc:
    raise PandaReadError(serial) from exc
  except RuntimeError as exc:
    # A missing 0xdd response is represented as version zero. Real protocol
    # incompatibilities must go through the regular version checks.
    if not str(exc).startswith("health packet version mismatch: panda's firmware v0,"):
      raise
    raise PandaReadError(serial) from exc
  except ValueError as exc:
    if not str(exc).startswith("unknown HW type:"):
      raise
    raise PandaReadError(serial) from exc


def unresponsive_dos(serial: str) -> bool:
  # Read the independent USB descriptor even if the vendor HW type request failed.
  # A missing, ambiguous, busy or inaccessible device is not proof of a bad app.
  with usb1.USBContext() as ctx:
    devices = [d for d in ctx.getDeviceList() if d.getVendorID() in Panda.USB_VIDS and
               d.getProductID() == 0xddcc and d.getbcdDevice() == (Panda.HW_TYPE_DOS[0] << 8)]
    if len(devices) != 1 or devices[0].getSerialNumber() != serial:
      return False
    with closing(devices[0].open()) as handle:
      handle.claimInterface(0)
      try:
        def read(request, length):
          return handle.controlRead(Panda.REQUEST_IN, request, 0, 0, length, timeout=1000)

        hw = read(0xc1, 64)
        if hw != Panda.HW_TYPE_DOS:
          return not hw
        versions = read(0xdd, 3)
        if len(versions) != 3:
          return True
        if not read(0xd6, 64) or len(read(0xd3, 64)) != 64 or len(read(0xd4, 64)) != 64:
          return True
        return versions[0] == Panda.HEALTH_PACKET_VERSION and len(read(0xd2, Panda.HEALTH_STRUCT.size)) != Panda.HEALTH_STRUCT.size
      except USB_READ_ERRORS:
        return True


def check_f4_images(app_path: str):
  # Don't erase flash if a prebuilt checkout retained the old broken firmware.
  board = Path(FW_PATH).resolve().parent
  version = firmware_source_version(board.parent, board.parent.parent / "opendbc/safety")
  tag = f"-{version}-".encode()
  config = McuType.F4.config
  boot = (Path(FW_PATH) / config.bootstub_fn).read_bytes()
  app = Path(app_path).read_bytes()
  if not (8 <= len(boot) <= config.sector_sizes[0] and int.from_bytes(boot[:4], "little") == 0x2001fffc and
          len(app) > 136 and int.from_bytes(app[:4], "little") == len(app) - 128 and app[-136:-132] == b"VERS" and
          tag in boot and tag in app):
    raise ValueError("C3 recovery requires matching F4 bootstub and application. Rebuild panda first.")


class DosRecovery:
  def __init__(self):
    self.serial: str | None = None
    self.failures = 0
    self.target: str | None = None
    self.attempted = False

  def clear_failures(self):
    self.serial = None
    self.failures = 0

  @staticmethod
  def eligible(params):
    return (HARDWARE.has_internal_panda() and HARDWARE.get_device_type() == "tici" and
            params.get_bool("IsOffroad") and not params.get_bool("IsOnroad"))

  def failed(self, serial: str, params, app_path: str):
    if self.target is not None:
      time.sleep(1)
      return
    if not self.eligible(params) or not re.fullmatch(r"[0-9a-fA-F]{24}", serial):
      self.clear_failures()
      return
    if serial != self.serial:
      self.clear_failures()
    if not unresponsive_dos(serial) or not self.eligible(params):
      self.clear_failures()
      return
    self.serial = serial
    self.failures += 1
    cloudlog.warning(f"C3 DOS {serial} USB reads failed, confirmed {self.failures}/5")
    if self.failures == 3:
      cloudlog.warning("Resetting unresponsive C3 DOS before considering DFU")
      HARDWARE.reset_internal_panda()
      time.sleep(3)
    elif self.failures >= 5:
      check_f4_images(app_path)
      expected = PandaDFU.st_serial_to_dfu_serial(serial, McuType.F4)
      if not expected or PandaDFU.list() or not self.eligible(params):
        self.clear_failures()
        return
      self.target = expected
      cloudlog.warning(f"C3 DOS {serial} still unresponsive after reset, requesting DFU")
      HARDWARE.recover_internal_panda()
      time.sleep(3)
    else:
      time.sleep(1)

  def recover(self, dfu_serials, params, app_path: str):
    # A failed/mismatched DFU must never fall through to the generic DFU loop.
    if self.attempted or not self.target or not self.eligible(params):
      return
    if dfu_serials != [self.target] or PandaDFU.usb_list() != [self.target]:
      cloudlog.error("Refusing C3 recovery: unexpected DFU device")
      return
    check_f4_images(app_path)
    with PandaDFU(self.target) as dfu:
      if dfu.get_mcu_type() != McuType.F4 or not self.eligible(params):
        cloudlog.error("Refusing C3 recovery: wrong MCU or no longer offroad")
        return
      self.attempted = True
      cloudlog.warning("Restoring C3 DOS bootstub via DFU")
      dfu.recover()
    # The normal flash_panda path installs and verifies the selected app.
    cloudlog.info("C3 DOS bootstub restored, waiting for application flash")
