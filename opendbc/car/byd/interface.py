from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.fw_versions import build_fw_dict, match_fw_to_car_exact
from opendbc.car.interfaces import CarInterfaceBase, PandaSafetyTxTestCase
from opendbc.car.byd.carcontroller import CarController
from opendbc.car.byd.carstate import CarState
from opendbc.car.byd.radar_interface import RadarInterface
from opendbc.car.byd.values import BydFlags, BydSafetyFlags, DBC, DOLPHIN_WHEELS, SAFETY_PLATFORM_PARAMS


def has_exact_firmware(candidate, car_fw) -> bool:
  """Whether all of the car's control units are in the list. The shared matching code also accepts a car that has only
  two of them in common with it. BYD uses the same units in several models, so that is not enough to control one."""
  return candidate in match_fw_to_car_exact(build_fw_dict(car_fw, filter_brand="byd"), match_brand="byd", log=False)


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  @classmethod
  def panda_safety_tx_test_cases(cls, CP, safety):
    # Only TX 0x1E2 while engaged; seed angle/speed so VM limits pass. No resume button TX.
    from opendbc.can.packer import CANPacker
    from opendbc.safety.tests.libsafety import libsafety_py

    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    speed = {"WHEELSPEED_CLEAN": 36.0}
    if CP.flags & BydFlags.DOLPHIN:
      speed = dict.fromkeys(DOLPHIN_WHEELS, 36.0 / SAFETY_PLATFORM_PARAMS[CP.carFingerprint].wheelspeed_to_kph)
    for _ in range(6):
      for name, values in (("STEER_MODULE_2", {"STEER_ANGLE_2": 0.0}), ("WHEELSPEED_CLEAN", speed)):
        addr, dat, bus = packer.make_can_msg(name, 0, values)
        assert safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat)) == 1
    safety.set_desired_angle_last(0)
    safety.set_controls_allowed(True)

    def on_frame(s, i):
      # RT angle limits and byd_fwd timestamps need a non-zero clock.
      s.set_timer(int((i + 1) * 1e6 / 50))

    def setup_cancel(s):
      s.set_cruise_engaged_prev(True)

    return [
      PandaSafetyTxTestCase(structs.CarControl(enabled=True, latActive=True), on_frame=on_frame),
      PandaSafetyTxTestCase(structs.CarControl(cruiseControl=structs.CarControl.CruiseControl(cancel=True)),
                            setup=setup_cancel, on_frame=on_frame),
    ]

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "byd"

    # LKS_ON matches first-boot persist. card.py clears/sets it from BydLksEnabled.
    # The platform bit selects this platform's steering/long limits in byd_init.
    platform = SAFETY_PLATFORM_PARAMS[candidate]
    safety_param = int(BydSafetyFlags.LKS_ON) | platform.safety_param
    if platform.acc_bus == 0:
      safety_param |= int(BydSafetyFlags.ACC_ON_CAR_BUS)
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.byd, safety_param)]

    ret.dashcamOnly = not platform.measured or (not docs and not has_exact_firmware(candidate, car_fw))
    ret.hudLaneFromModel = True
    ret.hudLeadShading = True

    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerActuatorDelay = 0.25
    ret.steerLimitTimer = 0.4
    ret.longitudinalActuatorDelay = 0.5

    ret.radarUnavailable = Bus.radar not in DBC[candidate]

    # TODO(from-drive-log): the harness can only replace the Dolphin's 0x32E if it comes from the camera
    ret.alphaLongitudinalAvailable = not ret.flags & BydFlags.DOLPHIN
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
    ret.pcmCruise = not ret.openpilotLongitudinalControl
    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.LONG_CONTROL.value

    return ret