from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, CANFD_RADAR_SCC_CAR, CANFD_1CF_BUTTONS_CAR, \
                                                   CANFD_UNSUPPORTED_LONGITUDINAL_CAR, \
                                                   UNSUPPORTED_LONGITUDINAL_CAR, HyundaiSafetyFlags, HyundaiExtFlags, \
                                                   CANFD_HYBRID_STATUS_ADDR, CANFD_HYBRID_STATUS_DLC, \
                                                   EV_MODE_STATUS_ADDR, EV_MODE_STATUS_DLC, bosch_mrrevo14f_bus
from opendbc.car.hyundai.radar_interface import RADAR_START_ADDR
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.disable_ecu import disable_ecu
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.radar_interface import RadarInterface
from opendbc.car.hyundai.values import PEDAL_INTERCEPTOR_PARAMS, get_pedal_interceptor_params
from opendbc.car.pedal_interceptor import PEDAL_INTERCEPTOR_SENSOR_ADDR, PEDAL_INTERCEPTOR_BUS

from openpilot.common.params import Params

ButtonType = structs.CarState.ButtonEvent.Type
Ecu = structs.CarParams.Ecu

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.cancel, ButtonType.mainCruise)

SteerControlType = structs.CarParams.SteerControlType


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:

    params = Params()
    camera_scc = params.get_int("HyundaiCameraSCC")
    hda2 = params.get_int("CanfdHDA2") > 0
    if camera_scc > 0:
      ret.flags |= HyundaiFlags.CAMERA_SCC.value
      print("$$$CAMERA_SCC toggled...")
    elif hda2 and ret.flags & HyundaiFlags.CANFD:
      # A stock HDA2 harness reads SCC on ECAN. A platform's HDA1 camera
      # default must not override the explicitly selected harness topology.
      ret.flags &= ~HyundaiFlags.CAMERA_SCC.value

    ret.brand = "hyundai"

    if candidate == CAR.KIA_SORENTO:
      ret.extFlags |= HyundaiExtFlags.RADAR_GROUP4.value

    CAN = CanBus(None, fingerprint, hda2)

    # Prefer the current camera wiring, while supporting recorded src=1 wiring.
    bosch_bus = bosch_mrrevo14f_bus(candidate, ret.flags, fingerprint, (CAN.CAM, CAN.ACAN))
    if bosch_bus is not None:
      ret.extFlags |= HyundaiExtFlags.BOSCH_RADAR.value
      if bosch_bus == CAN.ACAN:
        ret.extFlags |= HyundaiExtFlags.BOSCH_RADAR_BUS1.value

    if ret.flags & HyundaiFlags.CANFD:
      # Shared configuration for CAN-FD cars
      ret.alphaLongitudinalAvailable = True #candidate not in (CANFD_UNSUPPORTED_LONGITUDINAL_CAR | CANFD_RADAR_SCC_CAR)
      ret.enableBsm = any(fingerprint[bus].get(addr) == size
                          for bus in (CAN.ECAN, CAN.CAM) for addr, size in ((0x1BA, 24), (0x1E5, 16)))

      if 0x105 in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlags.HYBRID.value

      # Keep drivetrain/safety classification unchanged: this capability is display-only and requires both exact ECAN frames.
      has_ev_mode_status = fingerprint[CAN.ECAN].get(CANFD_HYBRID_STATUS_ADDR) == CANFD_HYBRID_STATUS_DLC and \
                           fingerprint[CAN.ECAN].get(EV_MODE_STATUS_ADDR) == EV_MODE_STATUS_DLC
      if has_ev_mode_status:
        ret.extFlags |= HyundaiExtFlags.EV_MODE_STATUS_230.value

      # Tucson can broadcast LFA_ALT while using LFA torque steering.
      # Keep its torque controller instead of inferring angle support from 0xCB alone.
      if candidate != CAR.HYUNDAI_TUCSON_4TH_GEN and 0xCB in fingerprint[CAN.CAM]:  # LFA_ALT
        print("##### Anglecontrol detected (LFA_ALT)")
        ret.flags |= HyundaiFlags.ANGLE_CONTROL.value

      print("ACAN=", fingerprint[CAN.ACAN])

      if 0x210 in fingerprint[CAN.ACAN]:
        print("##### Radar Group 1 detected (0x210)")
        ret.extFlags |= HyundaiExtFlags.RADAR_GROUP1.value
      elif 0x400 in fingerprint[CAN.ACAN] and 0x41D in fingerprint[CAN.ACAN]:
        print("##### Radar Group 3 detected (0x400-0x41D)")
        ret.extFlags |= HyundaiExtFlags.RADAR_GROUP3.value
      if all(fingerprint[CAN.ACAN].get(addr) == 32 for addr in range(0x235, 0x249)):
        ret.extFlags |= HyundaiExtFlags.CORNER_RADAR_OBJECTS_235.value
        print("##### Corner radar objects 0x235 group detected")
      if all(fingerprint[CAN.ACAN].get(addr) == 32 for addr in range(0x180, 0x185)):
        ret.extFlags |= HyundaiExtFlags.CORNER_RADAR_OBJECTS_180.value
        print("##### Corner radar objects 0x180 group detected")
      # The 0x430/0x440 layout is not validated as object data. Keep these
      # frames available in raw logs for offline analysis, but do not advertise
      # them as live corner-radar tracks.

      # detect HDA2 with ADAS Driving ECU
      if hda2:
        print("$$$CANFD HDA2")
        ret.flags |= HyundaiFlags.CANFD_HDA2.value
        if camera_scc > 0:
          if 0x110 in fingerprint[CAN.ACAN]:
            ret.flags |= HyundaiFlags.CANFD_HDA2_ALT_STEERING.value
            print("$$$CANFD ALT_STEERING1")
        else:
          if 0x110 in fingerprint[CAN.CAM]: # 0x110(272): LKAS_ALT
            ret.flags |= HyundaiFlags.CANFD_HDA2_ALT_STEERING.value
            print("$$$CANFD ALT_STEERING1")
          ## carrot_todo: sorento: 
          if 0x2a4 not in fingerprint[CAN.CAM]: # 0x2a4(676): CAM_0x2a4
            ret.flags |= HyundaiFlags.CANFD_HDA2_ALT_STEERING.value
            print("$$$CANFD ALT_STEERING2")

        ## carrot: canival 4th, no 0x1cf
        if 0x1cf not in fingerprint[CAN.ECAN] and candidate not in CANFD_1CF_BUTTONS_CAR: # 0x1cf(463): CRUISE_BUTTONS
          ret.flags |= HyundaiFlags.CANFD_ALT_BUTTONS.value
          print("$$$CANFD ALT_BUTTONS")
      else:
        # non-HDA2
        print("$$$CANFD non HDA2")
        if 0x1cf not in fingerprint[CAN.ECAN] and candidate not in CANFD_1CF_BUTTONS_CAR:
          ret.flags |= HyundaiFlags.CANFD_ALT_BUTTONS.value
          print("$$$CANFD ALT_BUTTONS")
        #if not ret.flags & HyundaiFlags.RADAR_SCC:
        #  ret.flags |= HyundaiFlags.CANFD_CAMERA_SCC.value
        #  print("$$$CANFD CAMERA_SCC")
      # Some HDA2 cars have alternative messages for gear checks
      # ICE cars do not have 0x130; GEARS message on 0x40 or 0x70 instead
      if 0x40 in fingerprint[CAN.ECAN]:  # 0x40(64): GEAR_ALT
        ret.flags |= HyundaiFlags.CANFD_ALT_GEARS.value
        print("$$$CANFD ALT_GEARS")
      elif 69 in fingerprint[CAN.ECAN]:  # Special case
        ret.extFlags |= HyundaiExtFlags.CANFD_GEARS_69.value
        print("$$$CANFD GEARS_69")
      elif 112 in fingerprint[CAN.ECAN]:  # carrot: eGV70
        ret.flags |= HyundaiFlags.CANFD_ALT_GEARS_2.value
        print("$$$CANFD ALT_GEARS_2")
      elif 0x130 in fingerprint[CAN.ECAN]:  # 0x130(304): GEAR_SHIFTER
        print("$$$CANFD GEAR_SHIFTER present")
      else:
        ret.extFlags |= HyundaiExtFlags.CANFD_GEARS_NONE.value
        print("$$$CANFD GEARS_NONE")
          
      cfgs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiCanfd), ]
      if CAN.ECAN >= 4:
        cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
      ret.safetyConfigs = cfgs
      # carrot-wip 6af3073e: an external indicator hold where the camera sends ADRV_0x1EA with DLC 32
      if ret.flags & HyundaiFlags.CAMERA_SCC and fingerprint[CAN.CAM].get(0x1EA) == 32:
        ret.extFlags |= HyundaiExtFlags.CANFD_INDICATOR_HOLD.value
      # carrot-wip b32b2dc47 retired the host SPAS path; CanfdBlinkerControl now only blocks external USB/BLE output
      # (tools/jetlink/blink_owner.py). Our CanfdBlinkerKick (carcontroller, not limited to kick_compatible) clears it.
      if not docs and params.get_bool("CanfdBlinkerKick") and params.get_bool("CanfdBlinkerControl"):
        params.put_bool("CanfdBlinkerControl", False)
      # CanfdBlinkerKickMode 2/3: panda queues our SPAS frames as they come instead of holding them for the stock
      # frame (carcontroller.aprk_blinkers). Read at fingerprint time, so it applies from the next onroad start.
      if params.get_bool("CanfdBlinkerKick") and params.get_int("CanfdBlinkerKickMode") in (2, 3):
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_SPAS_DIRECT.value


      if ret.flags & HyundaiFlags.CANFD_HDA2:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEERING.value
        if ret.flags & HyundaiFlags.CANFD_HDA2_ALT_STEERING:
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEERING_ALT.value
      if ret.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_ALT_BUTTONS.value
      if ret.flags & HyundaiFlags.CANFD_CAMERA_SCC:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value
        if params.get_bool("HyundaiCanfdClusterDirectTx"):
          ret.flags |= HyundaiFlags.CANFD_CLUSTER_DIRECT_TX.value
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_CLUSTER_DIRECT_TX.value

    else:
      # Shared configuration for non CAN-FD cars
      ret.alphaLongitudinalAvailable = True #candidate not in (UNSUPPORTED_LONGITUDINAL_CAR | CAMERA_SCC_CAR)
      ret.enableBsm = 0x58b in fingerprint[0]
      print(f"$$$ enableBsm = {ret.enableBsm}")

      # Send LFA message on cars with HDA
      if 0x485 in fingerprint[2]:
        ret.flags |= HyundaiFlags.SEND_LFA.value
        print("$$$SEND_LFA")

      # These cars use the FCA11 message for the AEB and FCW signals, all others use SCC12
      if 0x38d in fingerprint[0] or 0x38d in fingerprint[2]:
        ret.flags |= HyundaiFlags.USE_FCA.value
        print("$$$USE_FCA")

      if ret.flags & HyundaiFlags.LEGACY:
        # these cars require a special panda safety mode due to missing counters and checksums in the messages
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiLegacy)]
        print("$$$Legacy Safety Model")
      else:
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundai, 0)]

      if ret.flags & HyundaiFlags.CAMERA_SCC:
        ret.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value
        print("$$$CAMERA_SCC")


    # Common lateral control setup

    ret.centerToFront = ret.wheelbase * 0.4
    ret.steerActuatorDelay = 0.1
    ret.steerLimitTimer = 0.4
    if ret.flags & HyundaiFlags.ANGLE_CONTROL:
      ret.steerControlType = SteerControlType.angle
    else:
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    if ret.flags & HyundaiFlags.ALT_LIMITS:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.ALT_LIMITS.value

    # Common longitudinal control setup

    ret.radarUnavailable = RADAR_START_ADDR not in fingerprint[1] or Bus.radar not in DBC[ret.carFingerprint]
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable

    # carrot, if camera_scc enabled, enable openpilotLongitudinalControl
    enable_radar_tracks = params.get_int("EnableRadarTracks")
    if ret.flags & HyundaiFlags.CAMERA_SCC.value or enable_radar_tracks > 0 or enable_radar_tracks == -2:
      ret.radarUnavailable = False
      ret.openpilotLongitudinalControl = True if camera_scc < 3 else False
      print(f"$$$OenpilotLongitudinalControl = True, CAMERA_SCC({ret.flags & HyundaiFlags.CAMERA_SCC.value}) or RadarTracks{enable_radar_tracks}")
    else:
      print(f"$$$OenpilotLongitudinalControl = {alpha_long}")

    #ret.radarUnavailable = False  # TODO: canfd... carrot, hyundai cars have radar

    ret.radarTimeStep = 0.05 #if params.get_int("EnableRadarTracks") > 0 else 0.02

    ret.pcmCruise = not ret.openpilotLongitudinalControl
    ret.startingState = False # True  # carrot
    ret.vEgoStarting = 0.1
    ret.startAccel = 1.0
    ret.longitudinalActuatorDelay = 0.5

    ret.longitudinalTuning.kpBP = [0.]
    ret.longitudinalTuning.kpV = [1.]
    ret.longitudinalTuning.kf = 1.0

    # *** feature detection ***
    if ret.flags & HyundaiFlags.CANFD:
      print(f"$$$$$ CanFD ECAN = {CAN.ECAN}")
      if 0x1fa in fingerprint[CAN.ECAN]:
        ret.extFlags |= HyundaiExtFlags.NAVI_CLUSTER.value
        print("$$$$ NaviCluster = True")
      else:
        print("$$$$ NaviCluster = False")

    else:
      if 1348 in fingerprint[0]:
        ret.extFlags |= HyundaiExtFlags.NAVI_CLUSTER.value
        print("$$$$ NaviCluster = True")
      # The same 0x485 address also exists with a different 8-byte layout.
      # Do not change SEND_LFA or enable new messages for this display option.
      if (ret.openpilotLongitudinalControl and ret.flags & HyundaiFlags.CAMERA_SCC and
          fingerprint[0].get(0x544) == 8 and fingerprint[2].get(0x420) == 8 and
          fingerprint[2].get(0x485) == 4 and params.get_int("NaviLimitDisplay") == 1):
        ret.extFlags |= HyundaiExtFlags.NAVI_LIMIT_DISPLAY.value
      if 1157 in fingerprint[0] or 1157 in fingerprint[2]:
        ret.extFlags |= HyundaiExtFlags.HAS_LFAHDA.value
        print("$$$$ HasLFAHDA")
      # CN7 also broadcasts 0x3EF, but its physical cruise switches are on CLU11.
      # Select one source at startup for both CarState and Panda, even if 0x3EF arrives late.
      if candidate == CAR.HYUNDAI_ELANTRA_2021 and fingerprint[0].get(0x4F1) == 4:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CLU11_CRUISE_BUTTONS.value

    print(f"$$$$ enableBsm = {ret.enableBsm}")

    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.LONG.value
    if ret.flags & HyundaiFlags.HYBRID:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.HYBRID_GAS.value
    elif ret.flags & HyundaiFlags.EV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.EV_GAS.value
    elif ret.flags & HyundaiFlags.FCEV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.FCEV_GAS.value

    # Only explicitly configured, ACC-less classic-CAN adapters use the new
    # protocol. The toggle leaves all existing vehicle paths unchanged otherwise.
    pedal_interceptor_params = PEDAL_INTERCEPTOR_PARAMS.get(candidate)
    if (ret.flags & HyundaiFlags.CC_ONLY_CAR and pedal_interceptor_params is not None and
        params.get_bool("CommaPedalEnabled") and
        not ret.flags & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY | HyundaiFlags.CAMERA_SCC) and
        fingerprint[PEDAL_INTERCEPTOR_BUS].get(PEDAL_INTERCEPTOR_SENSOR_ADDR) == 6 and
        not any(addr in fingerprint[bus] for bus in (0, 2) for addr in (0x420, 0x421))):
      ret.flags |= HyundaiFlags.PEDAL_INTERCEPTOR.value
      ret.enableGasInterceptorDEPRECATED = True
      ret.alphaLongitudinalAvailable = True
      ret.openpilotLongitudinalControl = True
      ret.pcmCruise = False
      ret.radarUnavailable = True
      ret.autoResumeSng = False
      ret.minEnableSpeed = pedal_interceptor_params.min_enable_speed
      ret.safetyConfigs[-1].safetyParam |= (HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.PEDAL_INTERCEPTOR).value
      ret.safetyConfigs[-1].safetyParam |= pedal_interceptor_params.safety_profile

    # Every classic model with a stock CGW1 (Palisade only until 11-14): PalisadeBlinkerTest and CanfdBlinkerKick forge
    # CGW1 (carcontroller.cgw_blinkers), panda sends it behind the stock frame; modes 2/3 send it directly. Not with the
    # pedal interceptor: its panda branch takes one exact safetyParam and would refuse every TX with an extra flag
    if (not ret.flags & (HyundaiFlags.CANFD | HyundaiFlags.PEDAL_INTERCEPTOR) and 0x541 in fingerprint[0]):
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.PALISADE_CGW_TEST.value
      if params.get_bool("CanfdBlinkerKick") and params.get_int("CanfdBlinkerKickMode") in (2, 3):
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CLASSIC_CGW_DIRECT.value

    # Car specific configuration overrides

    if candidate == CAR.KIA_OPTIMA_G4_FL:
      ret.steerActuatorDelay = 0.2

    # Dashcam cars are missing a test route, or otherwise need validation
    # TODO: Optima Hybrid 2017 uses a different SCC12 checksum
    #ret.dashcamOnly = candidate in {CAR.KIA_OPTIMA_H, }

    return ret

  @staticmethod
  def init(CP, can_recv, can_send):

    params = Params()
    bosch_passive = bool(CP.extFlags & HyundaiExtFlags.BOSCH_RADAR) and params.get_int("EnableRadarTracks") > 0
    pedal_interceptor = get_pedal_interceptor_params(CP) is not None
    if CP.openpilotLongitudinalControl and not (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) and not pedal_interceptor and not bosch_passive:
      addr, bus = 0x7d0, 0
      if CP.flags & HyundaiFlags.CANFD_HDA2.value:
        addr, bus = 0x730, CanBus(CP).ECAN
      disable_ecu(can_recv, can_send, bus=bus, addr=addr, com_cont_req=b'\x28\x83\x01')

    if params.get_int("EnableRadarTracks") > 0 and not CP.flags & HyundaiFlags.CANFD and not pedal_interceptor and not bosch_passive:
      result = enable_radar_tracks(CP, can_recv, can_send)
      params.put_bool("EnableRadarTracksResult", result)

    # for blinkers
    if CP.flags & HyundaiFlags.ENABLE_BLINKERS:
      disable_ecu(can_recv, can_send, bus=CanBus(CP).ECAN, addr=0x7B1, com_cont_req=b'\x28\x83\x01')

def enable_radar_tracks(CP, logcan, sendcan):
  from opendbc.car.isotp_parallel_query import IsoTpParallelQuery
  print("################ Try To Enable Radar Tracks ####################")

  ret = False
  sccBus = 2 if CP.flags & HyundaiFlags.CAMERA_SCC.value else 0
  rdr_fw = None
  rdr_fw_address = 0x7d0 #
  try:
    try:
      query = IsoTpParallelQuery(sendcan, logcan, sccBus, [rdr_fw_address], [b'\x10\x07'], [b'\x50\x07'])
      for addr, dat in query.get_data(0.1).items(): # pylint: disable=unused-variable
        print("ecu write data by id ...")
        new_config = b"\x00\x00\x00\x01\x00\x01"
        #new_config = b"\x00\x00\x00\x00\x00\x01"
        dataId = b'\x01\x42'
        WRITE_DAT_REQUEST = b'\x2e'
        WRITE_DAT_RESPONSE = b'\x68'
        query = IsoTpParallelQuery(sendcan, logcan, sccBus, [rdr_fw_address], [WRITE_DAT_REQUEST+dataId+new_config], [WRITE_DAT_RESPONSE])
        result = query.get_data(0)
        print("result=", result)
        ret = True
        break
    except Exception as e:
      print(f"Failed : {e}") 
  except Exception as e:
    print("##############  Failed to enable tracks" + str(e))
  print("################ END Try to enable radar tracks")
  return ret
