from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.values import TeslaSafetyFlags, TeslaFlags, CANBUS, CAR, DBC, FSD_14_FW, Ecu
from opendbc.car.tesla.radar_interface import RadarInterface, RADAR_START_ADDR
from openpilot.common.params import Params


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  def update(self, can_packets):
    if getattr(getattr(self, "CC", None), "speed_sync", None) is not None:
      can_packets = list(can_packets)
      self.CC.speed_sync.observe(can_packets)
    # Keep the exact vehicle-bus idle frame as the only template for generated
    # speed-wheel messages. Repacking the DBC fields would lose unknown bits.
    for mono_time, frames in can_packets:
      for address, data, source in frames:
        if address == 0x3C2 and source == CANBUS.vehicle:
          self.CS.observe_speed_wheel_frame(data, mono_time)
        elif address == 0x249:
          self.CS.observe_turn_stalk_frame(data, source, mono_time)
        elif address == 0x25D and self.CS.traffic_control is not None:
          self.CS.traffic_control.observe(data, source, mono_time)
    return super().update(can_packets)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "tesla"

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.tesla)]

    ret.steerLimitTimer = 0.4
    ret.steerActuatorDelay = 0.1
    ret.steerAtStandstill = True

    ret.steerControlType = structs.CarParams.SteerControlType.angle

    # Only the observed Model Y Gen2 body protocol is supported here. Other buses
    # reuse 0x399 with different lengths; retain the legacy path when UI_warning exists.
    hw4_gen2 = (candidate == CAR.TESLA_MODEL_Y and
                fingerprint[CANBUS.autopilot_party].get(0x399) == 8 and
                fingerprint[CANBUS.party].get(0x1E5) == 8 and
                fingerprint[CANBUS.party].get(0x311) != 7)
    if hw4_gen2:
      ret.flags |= TeslaFlags.HW4_GEN2.value
      ret.safetyConfigs[0].safetyParam |= TeslaSafetyFlags.HW4_GEN2.value
      if all(fingerprint[CANBUS.vehicle].get(addr) == 8 for addr in (0x3F5, 0x40A)):
        ret.flags |= TeslaFlags.HW4_GEN2_VEHICLE_BUS.value
    # Model X and HW 2.5 vehicles are missing DAS_settings
    elif 0x293 not in fingerprint[CANBUS.autopilot_party]:
      ret.flags |= TeslaFlags.MISSING_DAS_SETTINGS.value

    # Radar support is intended to work for:
    # - Tesla Model 3 vehicles built approximately mid-2017 through early-2021
    # - Tesla Model Y vehicles built approximately mid-2020 through early-2021
    # - Vehicles equipped with the Continental ARS4-B radar (used on HW2 / HW2.5 / early HW3)
    # - Radar CAN lines must be tapped and connected to CAN bus 1 (normally not used for tesla vehicles)
    ret.radarUnavailable = hw4_gen2 or RADAR_START_ADDR not in fingerprint[1] or Bus.radar not in DBC[candidate]

    # The same extension-bus detection gates gestures, the speed wheel and automatic turn signals.
    # Speed-wheel control additionally requires Tesla openpilot longitudinal control.
    has_vehicle_bus = 0x3DF in fingerprint[CANBUS.vehicle]
    if has_vehicle_bus:
      ret.flags |= TeslaFlags.HAS_VEHICLE_BUS.value
      if candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y) and Params().get_bool("TeslaAutoTurnSignals"):
        ret.flags |= TeslaFlags.AUTO_TURN_SIGNALS.value
        ret.safetyConfigs[0].safetyParam |= TeslaSafetyFlags.AUTO_TURN_SIGNALS.value

    ret.alphaLongitudinalAvailable = True
    if alpha_long:
      ret.openpilotLongitudinalControl = True
      ret.safetyConfigs[0].safetyParam |= TeslaSafetyFlags.LONG_CONTROL.value
      if candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y) and Params().get_bool("TeslaCanTrafficStop"):
        ret.flags |= TeslaFlags.CAN_TRAFFIC_STOP.value
      supported = candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y)
      if supported and Params().get_bool("TeslaDashSpeed"):
        ret.flags |= TeslaFlags.DASH_SPEED.value
      if (supported and fingerprint[CANBUS.vehicle].get(0x3DF) == 8 and
          fingerprint[CANBUS.vehicle].get(0x3C2) == 8 and Params().get_bool("TeslaSpeedSync")):
        ret.flags |= TeslaFlags.SPEED_SYNC.value
        ret.safetyConfigs[0].safetyParam |= TeslaSafetyFlags.SPEED_SYNC.value
      elif has_vehicle_bus and Params().get_bool("TeslaAutoSpeedLimit"):
        ret.flags |= TeslaFlags.AUTO_SPEED_LIMIT.value
        ret.safetyConfigs[0].safetyParam |= TeslaSafetyFlags.AUTO_SPEED_LIMIT.value

      ret.vEgoStopping = 0.1
      ret.vEgoStarting = 0.1
      ret.stoppingDecelRate = 0.3

    fsd_14 = any(fw.ecu == Ecu.eps and fw.fwVersion in FSD_14_FW.get(candidate, []) for fw in car_fw)
    if fsd_14:
      ret.flags |= TeslaFlags.FSD_14.value
      ret.safetyConfigs[0].safetyParam |= TeslaSafetyFlags.FSD_14.value

    ret.dashcamOnly = candidate in (CAR.TESLA_MODEL_X,)  # dashcam only, pending find invalidLkasSetting signal

    return ret
