from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.interfaces import CarInterfaceBase, PandaSafetyTxTestCase
from opendbc.car.byd.carcontroller import CarController
from opendbc.car.byd.carstate import CarState
from opendbc.car.byd.fingerprints import FW_VERSIONS
from opendbc.car.byd.radar_interface import RadarInterface
from opendbc.car.byd.values import BydFlags, BydSafetyFlags, DBC, DOLPHIN_WHEELS, SAFETY_PLATFORM_PARAMS


def has_exact_firmware(candidate, car_fw) -> bool:
  """Whether the car has exactly the control units in the list: every one has answered, with a version that is listed, and
  no other one has. The shared matching code needs less, two units in common can be enough for it. BYD uses the same units
  in several models, so that doesn't tell which car this is.

  openpilot only asks at the addresses in fingerprints.py, so a unit that no BYD in there has stays unnoticed."""
  listed = {(addr, sub_addr): set(versions) for (_, addr, sub_addr), versions in FW_VERSIONS.get(candidate, {}).items()}
  found = build_fw_dict(car_fw, filter_brand="byd")
  return bool(listed) and found.keys() == listed.keys() and all(found[unit] <= listed[unit] for unit in listed)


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

    def receive(s, name, values):
      addr, dat, bus = packer.make_can_msg(name, 0, values)
      assert s.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat)) == 1

    for _ in range(6):
      receive(safety, "STEER_MODULE_2", {"STEER_ANGLE_2": 0.0})
      receive(safety, "WHEELSPEED_CLEAN", speed)
    safety.set_desired_angle_last(0)
    safety.set_controls_allowed(True)

    def on_frame(s, i):
      # RT angle limits need a running clock, and the start of steering a fresh wheel angle.
      s.set_timer(int((i + 1) * 1e6 / 50))
      receive(s, "STEER_MODULE_2", {"STEER_ANGLE_2": 0.0})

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
    ret.steerActuatorDelay = 0.25  # TODO(from-drive-log): the Atto 3's, see DOLPHIN_UNCONFIRMED
    ret.steerLimitTimer = 0.4  # how long the steering may stay at its limit before openpilot warns
    ret.longitudinalActuatorDelay = 0.5

    ret.radarUnavailable = Bus.radar not in DBC[candidate]

    # TODO(from-drive-log): the harness can only replace the Dolphin's 0x32E if it comes from the camera
    ret.alphaLongitudinalAvailable = not ret.flags & BydFlags.DOLPHIN
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
    ret.pcmCruise = not ret.openpilotLongitudinalControl
    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.LONG_CONTROL.value

    return ret