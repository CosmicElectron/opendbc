#!/usr/bin/env python3
import itertools
import unittest
from collections import Counter
from dataclasses import replace
from unittest import mock

import numpy as np

from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus, CanData, gen_empty_fingerprint, structs
from opendbc.car.byd.fingerprints import FW_VERSIONS
from opendbc.car.byd.interface import CarInterface
from opendbc.car.byd.values import CAR, DBC, DOLPHIN_WHEELS, SAFETY_PLATFORM_PARAMS, BydSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

DOLPHIN = SAFETY_PLATFORM_PARAMS[CAR.BYD_DOLPHIN]
STEERING_MODULE_ADAS = 0x1E2
LKAS_HUD_ADAS = 0x316
PCM_BUTTONS = 0x3B0

# The made-up constants of byd_dolphin_pretend_measured() in libsafety/safety.c
PRETEND = {
  "steer_ratio": 15.0,
  "steer_angle_max": 120.,
  "wheelspeed_to_kph": 0.065,
  "steer_driver_override": 15.,
  "steer_driver_disengage": 30.,
  "steer_set_me_ff": 0x64,
}


@unittest.skipIf(DOLPHIN.measured, "the Dolphin has been measured")
class TestDolphinNotMeasured(unittest.TestCase):
  """Nothing may control a Dolphin before its constants are known, not even with a forced fingerprint."""

  def test_dashcam_only(self):
    fw = [structs.CarParams.CarFw(ecu=ecu, address=addr, subAddress=sub_addr or 0, brand="byd", fwVersion=versions[0])
          for (ecu, addr, sub_addr), versions in FW_VERSIONS[CAR.BYD_ATTO_3].items()]
    for car_fw, alpha_long, is_release, docs in itertools.product(([], fw), (False, True), (False, True), (False, True)):
      CP = CarInterface.get_params(CAR.BYD_DOLPHIN, gen_empty_fingerprint(), car_fw, alpha_long, is_release, docs)
      self.assertTrue(CP.dashcamOnly)
      self.assertFalse(CP.openpilotLongitudinalControl)

  def test_not_recognized(self):
    # not even an empty entry: that one would match every car
    self.assertNotIn(CAR.BYD_DOLPHIN, FW_VERSIONS)

  def test_controller_sends_nothing(self):
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True, cruiseControl=structs.CarControl.CruiseControl(cancel=True))
    CI = CarInterface(CarInterface.get_non_essential_params(CAR.BYD_DOLPHIN))
    for i in range(500):
      CI.update([])
      self.assertEqual([], CI.apply(CC.as_reader(), i * 10_000_000)[1])


class TestDolphin(unittest.TestCase):
  """Drives a simulated Dolphin with made-up constants. The panda has to accept every message openpilot sends."""
  ACC_BUS = 2

  def setUp(self):
    config = CAR.BYD_DOLPHIN.config
    platform = replace(DOLPHIN, acc_bus=self.ACC_BUS, **PRETEND)
    config = config.override(specs=config.specs.override(steerRatio=platform.steer_ratio))
    for patch in (mock.patch.dict(SAFETY_PLATFORM_PARAMS, {CAR.BYD_DOLPHIN: platform}), mock.patch.object(CAR.BYD_DOLPHIN, "config", config)):
      patch.start()
      self.addCleanup(patch.stop)

    self.CP = CarInterface.get_non_essential_params(CAR.BYD_DOLPHIN)
    self.CI = CarInterface(self.CP)
    self.packer = CANPacker(DBC[CAR.BYD_DOLPHIN][Bus.pt])
    self.parser = CANParser(DBC[CAR.BYD_DOLPHIN][Bus.pt], [("STEERING_MODULE_ADAS", 0)], 0)

    self.safety = libsafety_py.libsafety
    self.assertEqual(0, self.safety.set_safety_hooks(structs.CarParams.SafetyModel.byd, self.CP.safetyConfigs[0].safetyParam))
    self.safety.init_tests()
    self.safety.byd_dolphin_pretend_measured(0)

    self.frame = 0
    self.speed = 0.  # m/s
    self.angle = 0.  # deg
    self.driver_torque = 0.
    self.acc_state = 3
    self.sent = Counter()

  def _car_messages(self):
    """What a real one sends in these 10 ms."""
    yield 0, "STEER_MODULE_2", {"STEER_ANGLE_2": self.angle}
    if self.frame % 2 == 0:
      yield 0, "WHEELSPEED_CLEAN", dict.fromkeys(DOLPHIN_WHEELS, self.speed * 3.6 / PRETEND["wheelspeed_to_kph"])
      yield 0, "STEERING_TORQUE", {"DRIVER_TORQUE": self.driver_torque}
      yield 0, "DRIVE_STATE", {"GEAR": 4}
      yield 0, "PEDAL", {}
      yield self.ACC_BUS, "ACC_HUD_ADAS", {"ACC_STATE": self.acc_state, "SET_SPEED": 100}
      yield self.ACC_BUS, "ACC_CMD", {}
      yield 2, "LKAS_HUD_ADAS", {"LKAS_STATE": 1}
    if self.frame % 5 == 0:
      yield 0, "PCM_BUTTONS", {"SET_ME_1_1": 1, "SET_ME_1_2": 1}
      yield self.ACC_BUS, "PCW_ADAS", {}
      for name in ("STALKS", "METER_CLUSTER", "BSD_RADAR", "EPB_STATUS"):
        yield 0, name, {}

  def step(self, target=0., cancel=False):
    """10 ms: the car sends, openpilot answers. Returns the car's state and the steering command, if there is one."""
    self.safety.set_timer((self.frame + 1) * 10_000)
    now = (self.frame + 1) * 10_000_000
    can = []
    for bus, name, values in self._car_messages():
      addr, dat, _ = self.packer.make_can_msg(name, bus, values)
      self.assertTrue(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), name)
      can.append(CanData(addr, dat, bus))
    CS = self.CI.update([(now, can)])

    CC = structs.CarControl(enabled=CS.cruiseState.enabled, latActive=CS.cruiseState.enabled)
    CC.actuators.steeringAngleDeg = float(target)
    CC.cruiseControl.cancel = cancel

    steer = None
    for addr, dat, bus in self.CI.apply(CC.as_reader(), now)[1]:
      self.assertEqual(0, bus)
      self.assertTrue(addr in (STEERING_MODULE_ADAS, LKAS_HUD_ADAS, PCM_BUTTONS), hex(addr))
      self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)),
                      (hex(addr), dat.hex(), self.frame, self.speed, self.angle, target))
      self.sent[addr] += 1
      if addr == STEERING_MODULE_ADAS:
        self.parser.update([(now, [CanData(addr, dat, bus)])])
        steer = dict(self.parser.vl["STEERING_MODULE_ADAS"])
        if steer["STEER_REQ"]:  # the car follows with a delay
          self.angle += 0.2 * (steer["STEER_ANGLE"] - self.angle)
    self.frame += 1
    return CS, steer

  def test_whole_drive(self):
    rng = np.random.default_rng(0)
    target = largest = 0.
    for i in range(8000):  # 80 s
      self.speed = 20 - 20 * np.cos(i / 8000 * 4 * np.pi)
      if i % 50 == 0:
        target = rng.uniform(-200, 200) * rng.choice((0.02, 0.2, 1))
      CS, steer = self.step(target)
      self.assertAlmostEqual(self.speed, CS.vEgoRaw, delta=0.05)
      if steer is not None:
        self.assertEqual(PRETEND["steer_set_me_ff"], steer["SET_ME_FF"])
        largest = max(largest, abs(steer["STEER_ANGLE"]))
    self.assertEqual(PRETEND["steer_angle_max"], largest)  # its own limit, not the Atto 3's
    self.assertTrue(CS.canValid)
    self.assertEqual({STEERING_MODULE_ADAS, LKAS_HUD_ADAS}, set(self.sent))
    self.assertGreater(self.sent[STEERING_MODULE_ADAS], 3990)  # 50 Hz

  def test_driver_holds_the_wheel(self):
    self.speed = 15.
    for _ in range(100):
      CS, steer = self.step()
    self.assertFalse(CS.steeringPressed)
    self.assertTrue(self.safety.get_controls_allowed())

    # a little: openpilot stops steering, but stays on
    self.driver_torque = -PRETEND["steer_driver_override"] - 1
    commands = [steer for _, steer in (self.step() for _ in range(50)) if steer is not None]
    self.assertTrue(commands[0]["STEER_REQ"])
    self.assertFalse(commands[-1]["STEER_REQ"])
    self.assertTrue(self.safety.get_controls_allowed())

    # a lot: openpilot and the panda turn off, at the same moment
    self.driver_torque = -PRETEND["steer_driver_disengage"] - 1
    disengaged = []
    for _ in range(20):
      CS, _ = self.step()
      disengaged.append(CS.steeringDisengage)
      self.assertEqual(CS.steeringDisengage, not self.safety.get_controls_allowed())
    self.assertFalse(disengaged[0])
    self.assertTrue(disengaged[-1])

  def test_engages_with_the_cars_cruise(self):
    for state in range(8):
      self.acc_state = state
      for _ in range(4):
        CS, _ = self.step()
      with self.subTest(state=state):
        self.assertEqual(state in (3, 5), CS.cruiseState.enabled)
        self.assertEqual(CS.cruiseState.enabled, self.safety.get_controls_allowed())
        self.assertAlmostEqual(100 / 3.6, CS.cruiseState.speed, places=2)

  def test_cancel(self):
    for _ in range(100):
      self.step(cancel=True)
    self.assertEqual(10, self.sent[PCM_BUTTONS])

  def test_every_wheel_counts(self):
    self.CI.update([])
    for wheel, raw in itertools.product(DOLPHIN_WHEELS, (4000, 1, 0)):
      with self.subTest(wheel=wheel, raw=raw):
        addr, dat, bus = self.packer.make_can_msg("WHEELSPEED_CLEAN", 0, {wheel: raw})
        CS = self.CI.update([(self.frame, [CanData(addr, dat, bus)])])
        self.assertTrue(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
        self.assertAlmostEqual(raw / 4 * PRETEND["wheelspeed_to_kph"] / 3.6, CS.vEgoRaw, places=3)
        self.assertEqual(raw == 0, CS.standstill)
        self.assertEqual(CS.standstill, not self.safety.get_vehicle_moving())

  def test_params(self):
    self.assertTrue(self.CP.dashcamOnly)  # still no firmware in the list
    self.assertTrue(self.CP.radarUnavailable)
    self.assertFalse(self.CP.alphaLongitudinalAvailable)
    self.assertTrue(self.CP.pcmCruise)
    param = self.CP.safetyConfigs[0].safetyParam
    self.assertEqual(self.ACC_BUS == 0, bool(param & BydSafetyFlags.ACC_ON_CAR_BUS))
    self.assertFalse(param & BydSafetyFlags.LONG_CONTROL)

  def test_panda_safety_tx_cases(self):
    # the shared test for cars with a recorded drive does the same
    for case in CarInterface.panda_safety_tx_test_cases(self.CP, self.safety):
      if case.setup is not None:
        case.setup(self.safety)
      CI = CarInterface(self.CP)
      sent = 0
      for i in range(1000):
        case.on_frame(self.safety, i)
        CI.update([])
        for addr, dat, bus in CI.apply(case.car_control.as_reader(), i * 10_000_000)[1]:
          self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), hex(addr))
          sent += 1
      self.assertGreater(sent, 50)


class TestDolphinAccOnCarBus(TestDolphin):
  """The same if the cruise messages come from the car, as on the Seal."""
  ACC_BUS = 0


if __name__ == "__main__":
  unittest.main()
