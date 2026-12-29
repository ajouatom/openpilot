import os
import platform
import importlib.util
from functools import cache

from openpilot.cereal import car
from openpilot.common.params import Params
from openpilot.common.api import comma_connect_enabled
from openpilot.system.hardware import HARDWARE, PC, TICI
from openpilot.system.manager.process import PythonProcess, NativeProcess, DaemonProcess

try:
  BODYTELEOP_AVAILABLE = importlib.util.find_spec("openpilot.tools.bodyteleop.web") is not None
except ModuleNotFoundError:
  BODYTELEOP_AVAILABLE = False

WEBCAM = os.getenv("USE_WEBCAM") is not None
CARROT_WEB_EXTERNAL = os.getenv("CARROT_WEB_EXTERNAL") == "1"

def driverview(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started or params.get_bool("IsDriverViewEnabled")

def notcar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and CP.notCar

def iscar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not CP.notCar

def logging(started: bool, params: Params, CP: car.CarParams) -> bool:
  run = (not CP.notCar) or not params.get_bool("DisableLogging")
  return started and run

def ublox_available() -> bool:
  return os.path.exists('/dev/ttyHS0') and not os.path.exists('/persist/comma/use-quectel-gps')

def ublox(started: bool, params: Params, CP: car.CarParams) -> bool:
  use_ublox = ublox_available()
  if use_ublox != params.get_bool("UbloxAvailable"):
    params.put_bool("UbloxAvailable", use_ublox)
  return started and use_ublox

def joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("JoystickDebugMode")

def not_joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("JoystickDebugMode")

def long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LongitudinalManeuverMode")

def lat_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LateralManeuverMode")

def not_long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("LongitudinalManeuverMode")

def qcomgps(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not ublox_available()

def always_run(started: bool, params: Params, CP: car.CarParams) -> bool:
  return True

@cache
def jetlink_at_startup() -> bool:
  return "JETLINK_TRANSPORT" in os.environ or os.path.lexists("/data/jetlink-transport") or Params().get_int("JetlinkTransport") != 3

def jetlink_enabled(started: bool, params: Params, CP: car.CarParams) -> bool:
  return jetlink_at_startup()

def only_onroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started


def signal_color_observer(started: bool, params: Params, CP: car.CarParams) -> bool:
  from openpilot.selfdrive.modeld.signal_color_shadow import requested
  return started and requested()


def only_offroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started

def enable_updated(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started and params.get_bool("SoftwareMenu")

def or_(*fns):
  return lambda *args: any(fn(*args) for fn in fns)

def and_(*fns):
  return lambda *args: all(fn(*args) for fn in fns)

def enable_dm(started, params, CP: car.CarParams) -> bool:
  return started or params.get_bool("IsDriverViewEnabled")

def enable_dm_model(started, params, CP: car.CarParams) -> bool:
  # The three-CANCEL session marker only pauses inference inside dmonitoringmodeld (dm_session_pause.py):
  # restarting the process mid-drive forks this manager, which froze its loop 1-24 s on the C4 (12-14 rlogs).
  return (started and params.get_bool("DriverMonitoringEnabled")) or params.get_bool("IsDriverViewEnabled")

#def enable_connect(started, params, CP: car.CarParams) -> bool:
#  return params.get_int("EnableConnect") > 0

def enable_xiaoge_data(started, params, CP: car.CarParams) -> bool:
  # Manager additionally waits for this onroad session's healthy startup.
  return started and params.get_bool("ShareData")

def enable_ccnc_lane_type(started, params, CP: car.CarParams) -> bool:
  # Lane type recogniser for HDA1 CCNC cameras, which send no lane type (Tucson, Sonata): cluster painting, and its yellow
  # blocks lane changes with LaneLineCheck 0 (DesireHelper). Any other car
  # never starts it. CcncLaneTypeDetection > 0 picks its rate (lane_type.marking.RATES); 0 does not start it at all.
  if not started:
    return False
  from opendbc.car.hyundai.values import is_hda1_ccnc
  from openpilot.selfdrive.carrot.lane_type.marking import RATES  # json only, no OpenCV
  try:
    return is_hda1_ccnc(CP) and params.get_int("CcncLaneTypeDetection") in RATES
  except (TypeError, ValueError):
    return False

def enable_obd_ble(started, params, CP: car.CarParams) -> bool:
  # OBD is on while a dongle is picked on the Carrot Web Bluetooth page (ObdBleAddress); "unused"/Delete clears it.
  # Onroad only: offroad stops obdd, which releases the BLE dongle for the phone app.
  return started and bool(params.get("ObdBleAddress"))

def cluster_hud_active(params: Params) -> bool:
  try:
    return params.get_int("ClusterHud") == 1
  except Exception:
    return False

def enable_webrtc(started, params, CP: car.CarParams) -> bool:
  # Cluster HUD and Carrot Vision can consume the road camera concurrently.
  # The web encoder remains idle until a Carrot Vision session requests it.
  # The native web owns its own camera/encoder. Follow the running server,
  # not a selection the user may be editing for the next boot.
  return params.get_bool("CarrotVisionEnabled") and not (CARROT_WEB_EXTERNAL and os.path.isdir("/dev/shm/carrot_web_native"))

def c3x_lite(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("HardwareC3xLite")



def enable_cluster_hud(started, params, CP: car.CarParams) -> bool:
  return cluster_hud_active(params)

procs = [
  DaemonProcess("manage_athenad", "openpilot.system.athena.manage_athenad", "AthenadPid", enabled=comma_connect_enabled()),

  NativeProcess("loggerd", "openpilot/system/loggerd", ["./loggerd"], logging),
  NativeProcess("encoderd", "openpilot/system/loggerd", ["./encoderd"], only_onroad),
  # Preserve generic multi-camera WebRTC for notCar users. Carrot Vision on a
  # real device is road-only and independently enabled by CarrotVisionEnabled.
  NativeProcess("stream_encoderd", "openpilot/system/loggerd", ["./encoderd", "--stream"], notcar),
  # Prewarm the hardware encoder with the rest of the onroad stack. The
  # encoder process stays idle until CarrotVisionActive is set by a session.
  NativeProcess("carrot_vision_encoderd", "openpilot/system/loggerd", ["./encoderd", "--carrot-vision-road"], and_(iscar, enable_webrtc)),
  PythonProcess("logmessaged", "openpilot.system.logmessaged", always_run),

  NativeProcess("camerad", "openpilot/system/camerad", ["./camerad"], driverview, enabled=not WEBCAM),
  PythonProcess("webcamerad", "openpilot.tools.webcam.camerad", driverview, enabled=WEBCAM),
  PythonProcess("proclogd", "openpilot.system.proclogd", only_onroad, enabled=platform.system() != "Darwin"),
  PythonProcess("journald", "openpilot.system.journald", only_onroad, platform.system() != "Darwin"),
  PythonProcess("micd", "openpilot.system.micd", iscar),
  PythonProcess("timed", "openpilot.system.timed", always_run, enabled=not PC),

  PythonProcess("modeld", "openpilot.selfdrive.modeld.modeld", only_onroad),
  PythonProcess("signalcolord", "openpilot.selfdrive.modeld.signal_color_shadow", signal_color_observer, spawn=True),
  PythonProcess("jetlinkd", "openpilot.selfdrive.modeld.jetlink.daemon", jetlink_enabled, enabled=TICI, restart_if_crash=True),
  PythonProcess("dmonitoringmodeld", "openpilot.selfdrive.modeld.dmonitoringmodeld", enable_dm_model, enabled=(WEBCAM or not PC)),
  PythonProcess("sensord", "openpilot.system.sensord.sensord", only_onroad, enabled=not PC),
  PythonProcess("ui", "openpilot.selfdrive.ui.ui", always_run, restart_if_crash=True),
  PythonProcess("soundd", "openpilot.selfdrive.ui.soundd", driverview),
  PythonProcess("locationd", "openpilot.selfdrive.locationd.locationd", only_onroad),
  NativeProcess("_pandad", "openpilot/selfdrive/pandad", ["./pandad"], always_run, enabled=False),
  PythonProcess("calibrationd", "openpilot.selfdrive.locationd.calibrationd", only_onroad),
  PythonProcess("torqued", "openpilot.selfdrive.locationd.torqued", only_onroad),
  PythonProcess("controlsd", "openpilot.selfdrive.controls.controlsd", and_(not_joystick, iscar)),
  PythonProcess("joystickd", "openpilot.tools.joystick.joystickd", or_(joystick, notcar)),
  PythonProcess("selfdrived", "openpilot.selfdrive.selfdrived.selfdrived", only_onroad),
  PythonProcess("card", "openpilot.selfdrive.car.card", only_onroad),
  PythonProcess("deleter", "openpilot.system.loggerd.deleter", always_run),
  PythonProcess("dmonitoringd", "openpilot.selfdrive.monitoring.dm2d", enable_dm, enabled=(WEBCAM or not PC)),
  # Restart GPS without forking the running manager's IPC state.
  PythonProcess("qcomgpsd", "openpilot.system.qcomgpsd.qcomgpsd", qcomgps, enabled=TICI, spawn=True),
  PythonProcess("navd", "openpilot.selfdrive.navd.navd", only_onroad),
  PythonProcess("mapsd", "openpilot.selfdrive.navigation.mapsd", only_onroad),
  PythonProcess("pandad", "openpilot.selfdrive.pandad.pandad", always_run),
  PythonProcess("paramsd", "openpilot.selfdrive.locationd.paramsd", only_onroad),
  PythonProcess("lagd", "openpilot.selfdrive.locationd.lagd", only_onroad),
  PythonProcess("ubloxd", "openpilot.system.ubloxd.ubloxd", ublox, enabled=TICI),
  PythonProcess("pigeond", "openpilot.system.ubloxd.pigeond", ublox, enabled=TICI),
  PythonProcess("plannerd", "openpilot.selfdrive.controls.plannerd", not_long_maneuver),
  PythonProcess("maneuversd", "openpilot.tools.longitudinal_maneuvers.maneuversd", long_maneuver),
  PythonProcess("lateral_maneuversd", "openpilot.tools.lateral_maneuvers.lateral_maneuversd", lat_maneuver),
  PythonProcess("radard", "openpilot.selfdrive.carrot.radar.radard_dpath", only_onroad),
  PythonProcess("radarcan", "openpilot.selfdrive.carrot.radar.radarcan", only_onroad),
  PythonProcess("hardwared", "openpilot.system.hardware.hardwared", always_run),
  # One PPP owner. AGNOS 20.8 runs the modem daemon as a system service.
  PythonProcess("modem", "openpilot.system.hardware.tici.modem", always_run,
                enabled=TICI and HARDWARE.get_device_type() != "tici" and not os.path.isfile("/usr/lib/systemd/system/modem.service")),
  PythonProcess("tombstoned", "openpilot.system.tombstoned", always_run, enabled=not PC),
  PythonProcess("updated", "openpilot.system.updated.updated", enable_updated, enabled=not PC),
  #PythonProcess("uploader", "openpilot.system.loggerd.uploader", enable_connect),
  PythonProcess("statsd", "openpilot.system.statsd", always_run),
  PythonProcess("feedbackd", "openpilot.selfdrive.ui.feedback.feedbackd", only_onroad),

  # debug procs
  NativeProcess("bridge", "openpilot/cereal/messaging", ["./bridge"], notcar),
  PythonProcess("webrtcd", "openpilot.system.webrtc.webrtcd", notcar),
  PythonProcess("carrot_webrtcd", "openpilot.system.webrtc.carrot_webrtcd", and_(iscar, enable_webrtc)),
  PythonProcess("webjoystick", "openpilot.tools.bodyteleop.web", notcar, enabled=BODYTELEOP_AVAILABLE),
  PythonProcess("joystick", "openpilot.tools.joystick.joystick_control", and_(joystick, iscar)),

  # Recovery happens after manager's IPC threads are running. Do not fork that
  # live interpreter: a blocked restart also stops managerState publication.
  PythonProcess("carrot_man", "openpilot.selfdrive.carrot.carrot_man", always_run, restart_if_crash=True, spawn=True),
  # carrot_navi permanently owns TCP 7714 and publishes navigation data over cereal.
  PythonProcess("carrot_navi", "openpilot.selfdrive.carrot.carrot_navi", always_run, restart_if_crash=True),

  PythonProcess("carrot_server", "openpilot.selfdrive.carrot.carrot_server", always_run, enabled=not CARROT_WEB_EXTERNAL),
  PythonProcess("carrot_assist", "openpilot.selfdrive.carrot.assistant_publisher", only_onroad, restart_if_crash=True),
  PythonProcess("carrot_bluetooth", "openpilot.selfdrive.carrot.bluetooth.daemon", always_run, enabled=TICI, restart_if_crash=True),
  PythonProcess("cweb_push", "openpilot.selfdrive.carrot.cweb_push", always_run, enabled=not PC),
  PythonProcess("carrot_cluster", "openpilot.selfdrive.carrot.cluster_autorun", enable_cluster_hud, restart_if_crash=True),

  #Xiaoge data broadcaster (conditional on ShareData param)
  # Starts after onroad readiness, when manager already has live IPC mappings.
  # Launch a fresh interpreter instead of forking that running manager state.
  PythonProcess("xiaoge_data", "openpilot.selfdrive.carrot.xiaoge_data", enable_xiaoge_data, spawn=True),
  PythonProcess("ccnc_lane_type", "openpilot.selfdrive.carrot.lane_type.marking_daemon", enable_ccnc_lane_type, spawn=True),
  # BLE ELM327 OBD dongle -> obdData (display/logging only). Can start mid-drive, so a fresh interpreter like xiaoge_data.
  PythonProcess("obdd", "openpilot.selfdrive.carrot.obd.obdd", enable_obd_ble, enabled=TICI, spawn=True),

  # C3x lite has no speaker; mirror alerts to the GPIO buzzer instead.
  PythonProcess("beep", "openpilot.selfdrive.controls.beep", c3x_lite, enabled=TICI),
]

managed_processes = {p.name: p for p in procs}
