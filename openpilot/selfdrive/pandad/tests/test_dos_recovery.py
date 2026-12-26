from types import SimpleNamespace

import pytest
import usb1

from panda import McuType, Panda, PandaDFU
from openpilot.selfdrive.pandad import dos_recovery as dr, pandad

SERIAL = "001122330000112233440000"
DFU = PandaDFU.st_serial_to_dfu_serial(SERIAL, McuType.F4)


@pytest.fixture
def rig(tmp_path, monkeypatch, mocker):
  hw = mocker.Mock()
  hw.get_device_type.return_value = "tici"
  hw.has_internal_panda.return_value = True
  params = mocker.Mock()
  flags = {"IsOffroad": True, "IsOnroad": False}
  params.get_bool.side_effect = lambda name: flags.get(name, False)
  monkeypatch.setattr(dr, "HARDWARE", hw)
  monkeypatch.setattr(pandad, "HARDWARE", hw)
  monkeypatch.setattr(pandad, "Params", lambda: params)
  monkeypatch.setattr(dr.time, "sleep", lambda _: None)
  dev = mocker.Mock()
  dev.getVendorID.return_value = 0x3801
  dev.getProductID.return_value = 0xddcc
  dev.getbcdDevice.return_value = 0x0600
  dev.getSerialNumber.return_value = SERIAL
  handle = dev.open.return_value
  handle.controlRead.side_effect = usb1.USBErrorTimeout
  ctx = mocker.MagicMock()
  ctx.__enter__.return_value.getDeviceList.return_value = [dev]
  monkeypatch.setattr(usb1, "USBContext", mocker.Mock(return_value=ctx))
  dfu = mocker.MagicMock()
  dfu.list.return_value = []
  dfu.usb_list.return_value = [DFU]
  dfu.st_serial_to_dfu_serial = PandaDFU.st_serial_to_dfu_serial
  target = dfu.return_value.__enter__.return_value
  target.get_mcu_type.return_value = McuType.F4
  monkeypatch.setattr(dr, "PandaDFU", dfu)
  monkeypatch.setattr(pandad, "PandaDFU", dfu)
  tag = b"DEV-123456abcdef-DEBUG"
  app = tmp_path / "panda.bin.signed"
  data = tag + bytes(1024) + b"VERS" + bytes(4)
  app.write_bytes((len(data) + 4).to_bytes(4, "little") + data + bytes(128))
  (tmp_path / "bootstub.panda.bin").write_bytes((0x2001fffc).to_bytes(4, "little") + tag)
  monkeypatch.setattr(dr, "firmware_source_version", lambda *_: "123456abcdef")
  monkeypatch.setattr(dr, "FW_PATH", str(tmp_path))
  monkeypatch.setattr(pandad, "FW_PATH", str(tmp_path))
  return SimpleNamespace(hw=hw, flags=flags, params=params, dev=dev, handle=handle, dfu=dfu, target=target,
                         ctx=ctx, app=app, recovery=dr.DosRecovery())


def fail(rig, n=1):
  for _ in range(n):
    rig.recovery.failed(SERIAL, rig.params, str(rig.app))


def good_read(_, request, _value, _index, length, timeout):
  assert timeout == 1000
  return {0xc1: Panda.HW_TYPE_DOS, 0xdd: bytes([Panda.HEALTH_PACKET_VERSION, 4, 5])}.get(request, bytes(length))


@pytest.mark.parametrize("error", dr.USB_READ_ERRORS)
def test_persistent_failure_reset_then_targeted_dfu_once(rig, error):
  rig.handle.controlRead.side_effect = error
  fail(rig, 2)
  rig.hw.reset_internal_panda.assert_not_called()
  fail(rig, 2)
  rig.hw.reset_internal_panda.assert_called_once()
  rig.hw.recover_internal_panda.assert_not_called()
  fail(rig, 3)
  rig.hw.recover_internal_panda.assert_called_once()
  for _ in range(2):
    rig.recovery.recover([DFU], rig.params, str(rig.app))
  rig.dfu.assert_called_once_with(DFU)
  rig.target.recover.assert_called_once()


def test_probe_success_breaks_streak(rig):
  fail(rig, 2)
  rig.handle.controlRead.side_effect = good_read
  fail(rig, 5)
  rig.handle.controlRead.side_effect = usb1.USBErrorPipe
  fail(rig, 2)
  rig.hw.reset_internal_panda.assert_not_called()
  rig.hw.recover_internal_panda.assert_not_called()


@pytest.mark.parametrize("case", ["onroad", "unknown", "external", "bootstub", "tres", "cuatro", "different", "ambiguous"])
def test_no_reset_without_positive_identity_and_offroad(rig, case):
  if case == "onroad":
    rig.flags["IsOnroad"] = True
  elif case == "unknown":
    rig.flags["IsOffroad"] = False
  elif case == "external":
    rig.dev.getbcdDevice.return_value = 0x0700
  elif case == "bootstub":
    rig.dev.getProductID.return_value = 0xddee
  elif case in ("tres", "cuatro"):
    rig.hw.get_device_type.return_value = case
  elif case == "different":
    rig.dev.getSerialNumber.return_value = "0123456789abcdef01234567"
  elif case == "ambiguous":
    rig.ctx.__enter__.return_value.getDeviceList.return_value = [rig.dev, rig.dev]
  fail(rig, 7)
  rig.handle.controlRead.assert_not_called()
  rig.hw.reset_internal_panda.assert_not_called()
  rig.hw.recover_internal_panda.assert_not_called()


@pytest.mark.parametrize("serials", [[], ["foreign"], [DFU, "foreign"]])
def test_wrong_dfu_never_opened(rig, serials):
  fail(rig, 5)
  rig.recovery.recover(serials, rig.params, str(rig.app))
  rig.dfu.assert_not_called()


def test_recheck_mcu_and_offroad_before_erase(rig):
  fail(rig, 5)
  rig.target.get_mcu_type.return_value = McuType.H7
  rig.recovery.recover([DFU], rig.params, str(rig.app))
  rig.target.get_mcu_type.return_value = McuType.F4
  rig.flags["IsOnroad"] = True
  rig.recovery.recover([DFU], rig.params, str(rig.app))
  rig.target.recover.assert_not_called()


@pytest.mark.parametrize("image", ["bootstub.panda.bin", "panda.bin.signed"])
def test_stale_images_do_not_enter_dfu(rig, image):
  path = rig.app.with_name(image)
  path.write_bytes(path.read_bytes().replace(b"abcdef", b"ffffff"))
  with pytest.raises(ValueError, match="Rebuild"):
    fail(rig, 5)
  rig.hw.recover_internal_panda.assert_not_called()


@pytest.mark.parametrize("err", [usb1.USBErrorBusy(), usb1.USBErrorNoDevice(), usb1.USBErrorAccess(), FileNotFoundError(), AssertionError()])
def test_other_errors_are_not_usb_read_failures(err):
  with pytest.raises(type(err)), dr.startup_read(SERIAL):
    raise err


def test_constructor_releases_failed_usb_handle(monkeypatch, mocker):
  ctx, handle = mocker.Mock(), mocker.Mock()
  handle.controlRead.side_effect = usb1.USBErrorTimeout
  monkeypatch.setattr(Panda, "usb_connect", mocker.Mock(return_value=(ctx, handle, SERIAL, False, None)))
  with pytest.raises(usb1.USBErrorTimeout):
    Panda(SERIAL)
  handle.close.assert_called_once()
  ctx.close.assert_called_once()


@pytest.mark.parametrize("failures", [0, 2, 3, 5])
def test_manager_startup_through_verified_app(rig, monkeypatch, mocker, failures):
  # Exercise the real manager loop, including a DOS plus an external red panda.
  factory = mocker.Mock()
  factory.get_signature_from_firmware.return_value = bytes(128)
  factory.list.return_value = ["red", SERIAL]
  dos, red = mocker.Mock(), mocker.Mock()
  for p, serial, internal in ((dos, SERIAL, True), (red, "red", False)):
    p.bootstub = False
    p.get_mcu_type.return_value = McuType.F4 if internal else McuType.H7
    p.get_signature.return_value = bytes(128)
    p.get_usb_serial.return_value = serial
    p.is_internal.return_value = internal
    p.health.return_value = {"heartbeat_lost": False, "som_reset_triggered": False}
  attempts = 0

  def connect(serial):
    nonlocal attempts
    if serial == "red":
      return red
    attempts += 1
    if attempts <= failures:
      raise usb1.USBErrorTimeout()
    return dos

  def enter_dfu():
    rig.dfu.list.return_value = [DFU]

  def restore_bootstub():
    rig.dfu.list.return_value = []
    dos.bootstub = True

  rig.hw.recover_internal_panda.side_effect = enter_dfu
  rig.target.recover.side_effect = restore_bootstub
  dos.flash.side_effect = lambda **_: setattr(dos, "bootstub", False)
  factory.side_effect = connect
  monkeypatch.setattr(pandad, "Panda", factory)
  monkeypatch.setattr(pandad, "signal", mocker.Mock())
  monkeypatch.setattr(pandad, "subprocess", mocker.Mock())
  pandad.subprocess.Popen.return_value.wait.side_effect = lambda: pandad.signal.signal.call_args.args[1](2, None)
  rig.params.remove.side_effect = [None] * 9 + [SystemExit("retry loop")]
  pandad.main()
  assert attempts == failures + 1
  assert rig.hw.reset_internal_panda.call_count == int(failures >= 3)
  assert rig.hw.recover_internal_panda.call_count == rig.target.recover.call_count == dos.flash.call_count == int(failures == 5)
  red.flash.assert_not_called()
  if not failures:
    rig.dev.open.assert_not_called()
  pandad.subprocess.Popen.assert_called_once()


def test_dfu_error_does_not_repeat_erase(rig):
  fail(rig, 5)
  rig.target.recover.side_effect = usb1.USBErrorNoDevice
  with pytest.raises(usb1.USBErrorNoDevice):
    rig.recovery.recover([DFU], rig.params, str(rig.app))
  rig.recovery.recover([DFU], rig.params, str(rig.app))
  rig.target.recover.assert_called_once()


def test_healthy_reply_after_reset(rig):
  fail(rig, 3)
  rig.handle.controlRead.side_effect = good_read
  fail(rig, 1)
  rig.handle.controlRead.side_effect = usb1.USBErrorTimeout
  fail(rig, 2)
  rig.hw.reset_internal_panda.assert_called_once()
  rig.hw.recover_internal_panda.assert_not_called()


@pytest.mark.parametrize("endpoint", [0xc1, 0xdd, 0xd6, 0xd3, 0xd4, 0xd2])
def test_empty_reply_confirmed_independently(rig, endpoint):
  rig.handle.controlRead.side_effect = lambda *args, **kw: b"" if args[1] == endpoint else good_read(*args, **kw)
  assert dr.unresponsive_dos(SERIAL)


def test_version_zero_only():
  with pytest.raises(dr.PandaReadError), dr.startup_read(SERIAL):
    raise RuntimeError("health packet version mismatch: panda's firmware v0, library v17. Reflash panda.")
  with pytest.raises(RuntimeError), dr.startup_read(SERIAL):
    raise RuntimeError("health packet version mismatch: panda's firmware v16, library v17. Reflash panda.")


def test_dos_reconnect_deadline_returns_original_error(monkeypatch, mocker):
  import panda.python as panda_python
  timer = mocker.Mock()
  timer.monotonic.side_effect = [0, 15]
  monkeypatch.setattr(panda_python, "time", timer)
  p = mocker.Mock(_handle_open=False, _usb_dos=True)
  p.connect.side_effect = usb1.USBErrorTimeout
  with pytest.raises(usb1.USBErrorTimeout):
    Panda.reconnect(p)
  p.connect.assert_called_once_with(claim=False, wait=False)
  p.close.assert_called_once()


def test_red_panda_reconnect_preserves_wait(mocker):
  p = mocker.Mock(_handle_open=False, _usb_dos=False)
  Panda.reconnect(p)
  p.connect.assert_called_once_with(claim=False, wait=True)


def test_no_second_recovery_when_bootstub_persists(rig, monkeypatch, mocker):
  board = mocker.Mock(bootstub=True)
  board.get_mcu_type.return_value = McuType.F4
  factory = mocker.Mock(return_value=board)
  factory.get_signature_from_firmware.return_value = bytes(128)
  monkeypatch.setattr(pandad, "Panda", factory)
  with pytest.raises(AssertionError):
    pandad.flash_panda(SERIAL, rig.params, allow_recovery=False)
  board.flash.assert_called_once()
  board.recover.assert_not_called()
  rig.hw.recover_internal_panda.assert_not_called()


def test_ambiguous_or_preexisting_dfu_blocks_request(rig):
  rig.dfu.list.return_value = ["other"]
  fail(rig, 5)
  rig.hw.recover_internal_panda.assert_not_called()
  assert rig.recovery.target is None


def test_usb_identification_changes_before_erase(rig):
  fail(rig, 5)
  rig.dfu.usb_list.return_value = ["other"]
  rig.recovery.recover([DFU], rig.params, str(rig.app))
  rig.dfu.assert_not_called()


def test_readable_wrong_hardware_never_counts(rig):
  rig.handle.controlRead.side_effect = None
  rig.handle.controlRead.return_value = Panda.HW_TYPE_RED_PANDA
  fail(rig, 6)
  rig.hw.reset_internal_panda.assert_not_called()
  rig.hw.recover_internal_panda.assert_not_called()
