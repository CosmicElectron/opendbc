#!/usr/bin/env python3
import itertools
import math
import unittest
from collections import Counter, deque
from dataclasses import fields, replace
from unittest import mock

import numpy as np

from opendbc.can.dbc import DBC as CANDefine
from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus, CanData, gen_empty_fingerprint, structs
from opendbc.car.byd.bydcan import create_steering_control
from opendbc.car.byd.carstate import CarState
from opendbc.car.byd.fingerprints import FW_VERSIONS
from opendbc.car.byd.interface import CarInterface
from opendbc.car.byd.values import CAR, DBC, DOLPHIN, DOLPHIN_WHEELS, SAFETY_PLATFORM_PARAMS, BydSafetyFlags, CarControllerParams
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py

STEERING_MODULE_ADAS = 0x1E2
LKAS_HUD_ADAS = 0x316
PCM_BUTTONS = 0x3B0
REFUSED_BY_PANDA = 192  # CAN_REJECTED_BUS_OFFSET in openpilot's pandad
MAX_ANGLE_STEP = CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE

VALUES_KNOWN = not set(DOLPHIN.missing) - set(DOLPHIN.unconfirmed)

# The made-up constants of byd_dolphin_pretend_measured() in libsafety/safety.c
PRETEND = replace(DOLPHIN, steer_ratio=15., tire_stiffness_factor=1., steer_angle_max=120., wheelspeed_to_kph=0.065, acc_bus=2,
                  steer_driver_override=15., steer_driver_disengage=30., steer_set_me_ff=0x64, unconfirmed=())

ATTO_3_FIRMWARE = {unit: versions[:1] for unit, versions in FW_VERSIONS[CAR.BYD_ATTO_3].items()}


def car_fw(firmware):
  return [structs.CarParams.CarFw(ecu=ecu, address=addr, subAddress=sub_addr or 0, brand="byd", fwVersion=versions[0])
          for (ecu, addr, sub_addr), versions in firmware.items()]


def set_platform(test, platform):
  """What the port knows about the Dolphin, until the test ends."""
  config = CAR.BYD_DOLPHIN.config
  config = config.override(specs=config.specs.override(steerRatio=platform.steer_ratio, tireStiffnessFactor=platform.tire_stiffness_factor))
  for patch in (mock.patch.dict(SAFETY_PLATFORM_PARAMS, {CAR.BYD_DOLPHIN: platform}), mock.patch.object(CAR.BYD_DOLPHIN, "config", config)):
    patch.start()
    test.addCleanup(patch.stop)


class TestDolphinNotMeasured(unittest.TestCase):
  """Nothing may control a Dolphin before everything about it is known, not even with a forced fingerprint."""

  def _assert_dashcam(self, fw):
    for alpha_long, is_release, docs in itertools.product((False, True), repeat=3):
      CP = CarInterface.get_params(CAR.BYD_DOLPHIN, gen_empty_fingerprint(), fw, alpha_long, is_release, docs)
      self.assertTrue(CP.dashcamOnly)
      self.assertFalse(CP.openpilotLongitudinalControl)

  def _assert_silent(self):
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True, cruiseControl=structs.CarControl.CruiseControl(cancel=True))
    CI = CarInterface(CarInterface.get_non_essential_params(CAR.BYD_DOLPHIN))
    for i in range(200):
      CI.update([])
      self.assertEqual([], CI.apply(CC.as_reader(), i * 10_000_000)[1])

  @unittest.skipIf(DOLPHIN.measured, "the Dolphin has been measured")
  def test_as_it_is(self):
    self.assertNotEqual([], DOLPHIN.missing)
    self._assert_dashcam([])
    self._assert_dashcam(car_fw(ATTO_3_FIRMWARE))
    self._assert_silent()

  @unittest.skipIf(DOLPHIN.measured, "the Dolphin has been measured")
  def test_not_recognized(self):
    # not even an empty entry: that one would match every car
    self.assertNotIn(CAR.BYD_DOLPHIN, FW_VERSIONS)

  def test_one_unknown_thing_is_enough(self):
    # as if its firmware were in the list already
    with mock.patch.dict(FW_VERSIONS, {CAR.BYD_DOLPHIN: ATTO_3_FIRMWARE}):
      set_platform(self, PRETEND)
      self.assertEqual([], PRETEND.missing)
      fw = car_fw(ATTO_3_FIRMWARE)
      self.assertFalse(CarInterface.get_params(CAR.BYD_DOLPHIN, gen_empty_fingerprint(), fw, False, False, False).dashcamOnly)
      for field in fields(PRETEND):
        unknown = ("something",) if field.name == "unconfirmed" else math.nan
        with self.subTest(field.name):
          platform = replace(PRETEND, **{field.name: unknown})
          self.assertEqual(["something" if field.name == "unconfirmed" else field.name], platform.missing)
          if field.name in ("wheelbase", "safety_param"):
            continue  # numbers that are known and have to be
          with mock.patch.dict(SAFETY_PLATFORM_PARAMS, {CAR.BYD_DOLPHIN: platform}):
            self._assert_dashcam(fw)
            self._assert_silent()

  def test_dashcam_mode_works(self):
    # openpilot calculates with the car's state and parameters even then, and NaN would spread to its screen
    set_platform(self, replace(PRETEND, wheelspeed_to_kph=math.nan))
    CP = CarInterface.get_non_essential_params(CAR.BYD_DOLPHIN)
    CI = CarInterface(CP)
    packer = CANPacker(DBC[CAR.BYD_DOLPHIN][Bus.pt])
    CI.update([])
    for i in range(1, 100):
      CS = CI.update([(i * 20_000_000, [CanData(*packer.make_can_msg("WHEELSPEED_CLEAN", 0, dict.fromkeys(DOLPHIN_WHEELS, 500)))])])
    self.assertEqual((0, 0, 0), (CS.vEgoRaw, CS.vEgo, CS.aEgo))
    self.assertFalse(CS.standstill)

  def test_messages_are_the_atto_3s(self):
    # except for these, and until a drive of a Dolphin shows something else
    different = {("WHEELSPEED_CLEAN", name) for name in DOLPHIN_WHEELS} | {("DRIVE_STATE", "COUNTER")}
    dolphin, atto_3 = (CANDefine(DBC[car][Bus.pt]).name_to_msg for car in (CAR.BYD_DOLPHIN, CAR.BYD_ATTO_3))
    for name, msg in dolphin.items():
      self.assertEqual((atto_3[name].address, atto_3[name].size), (msg.address, msg.size))
      for signal in msg.sigs:
        with self.subTest(message=name, signal=signal):
          self.assertEqual((name, signal) in different, atto_3[name].sigs.get(signal) != msg.sigs[signal])

  def test_placeholders(self):
    CP = CarInterface.get_non_essential_params(CAR.BYD_DOLPHIN)
    self.assertTrue(math.isfinite(VehicleModel(CP).calc_curvature(0.1, 20., 0.)))


def assert_short_presses_count(test, CI, packer, platform):
  """openpilot is late and gets several messages at once. The panda has seen each of them, and is off already."""
  def update(name, *values):
    return CI.update([(1, [CanData(*packer.make_can_msg(name, 0, v)) for v in values])])

  dolphin = platform is not SAFETY_PLATFORM_PARAMS["BYD_ATTO_3"]
  for name, on, get, counts in (
    ("PEDAL", {"BRAKE_PEDAL": 0.01}, lambda CS: CS.brakePressed, dolphin),  # the Atto 3's port doesn't look at it
    ("DRIVE_STATE", {"BRAKE_PRESSED": 1}, lambda CS: CS.brakePressed, True),
    ("PEDAL", {"GAS_PEDAL": 0.01}, lambda CS: CS.gasPressed, True),
  ):
    with test.subTest(name=name, on=on):
      test.assertFalse(get(update(name, {}, {})))
      test.assertEqual(counts, get(update(name, {}, on, {})))
      test.assertFalse(get(update(name, {})))
      test.assertEqual(counts, get(update(name, on)))
      test.assertEqual(counts, get(update(name)), "nothing new, so it is still pressed")
      test.assertFalse(get(update(name, {})))

  high, low = ({"DRIVER_TORQUE": platform.steer_driver_disengage * x} for x in (1.1, 0.5))
  for frames, disengaged in (((high,) * 4 + (low,), False), ((high,) * 5 + (low,), True), ((low,), False), ((high,) * 5, True), ((), True), ((low,), False)):
    test.assertEqual(disengaged, update("STEERING_TORQUE", *frames).steeringDisengage, len(frames))


class TestAtto3(unittest.TestCase):
  """What the Dolphin's port has changed for the Atto 3 as well."""

  def test_short_presses_between_two_updates(self):
    CI = CarInterface(CarInterface.get_non_essential_params(CAR.BYD_ATTO_3))
    CI.update([])
    assert_short_presses_count(self, CI, CANPacker(DBC[CAR.BYD_ATTO_3][Bus.pt]), SAFETY_PLATFORM_PARAMS["BYD_ATTO_3"])


class TestDolphin(unittest.TestCase):
  """Drives a simulated Dolphin with made-up constants. The panda has to accept every message openpilot sends."""
  PLATFORM = PRETEND

  def _set_constants(self):
    self.safety.byd_dolphin_pretend_measured(0, int(self.PLATFORM.steer_angle_max * 10))

  def setUp(self):
    set_platform(self, self.PLATFORM)
    self.CP = CarInterface.get_non_essential_params(CAR.BYD_DOLPHIN)
    self.VM = VehicleModel(self.CP)
    self.packer = CANPacker(DBC[CAR.BYD_DOLPHIN][Bus.pt])
    self.parser = CANParser(DBC[CAR.BYD_DOLPHIN][Bus.pt], [("STEERING_MODULE_ADAS", 0)], 0)
    self.safety = libsafety_py.libsafety
    self._restart()

  def _restart(self):
    self.CI = CarInterface(self.CP)
    self.CI.update([])  # the first one only tells the parser which messages to look for
    self.assertEqual(0, self.safety.set_safety_hooks(structs.CarParams.SafetyModel.byd, self.CP.safetyConfigs[0].safetyParam))
    self.safety.init_tests()
    self._set_constants()

    self.frame = 0
    self.speed = 0.  # m/s
    self.angle = 0.  # deg
    self.angles = deque(maxlen=4)
    self.driver_torque = 0.
    self.brake = 0
    self.acc_state = 3
    self.lane_keeping_button = 0
    self.enabled = self.cruise_before = False
    self.follows = True  # what the steering unit says about openpilot's commands
    self.last_command: float | None = None
    self.sent = Counter()
    self.silent: set[str] = set()  # messages that don't arrive
    self.only_panda_sees: dict[str, dict[str, int]] = {}  # openpilot misses that something was different for a moment
    self.refused: list[CanData] = []  # on the way back to openpilot

  def _car_messages(self):
    """What a real one sends in these 10 ms."""
    acc_bus = self.PLATFORM.acc_bus
    yield 0, "STEER_MODULE_2", {"STEER_ANGLE_2": self.angle}
    if self.frame % 2 == 0:
      yield 0, "WHEELSPEED_CLEAN", dict.fromkeys(DOLPHIN_WHEELS, self.speed * 3.6 / self.PLATFORM.wheelspeed_to_kph)
      yield 0, "STEERING_TORQUE", {"DRIVER_TORQUE": self.driver_torque, "LKS_PREPARED": not self.follows}
      yield 0, "DRIVE_STATE", {"GEAR": 4}
      yield 0, "PEDAL", {"BRAKE_PEDAL": self.brake / 100}
      yield acc_bus, "ACC_HUD_ADAS", {"ACC_STATE": self.acc_state, "SET_SPEED": 100}
      yield acc_bus, "ACC_CMD", {}
      yield 2, "LKAS_HUD_ADAS", {"LKAS_STATE": 1}
    if self.frame % 5 == 0:
      yield 0, "PCM_BUTTONS", {"SET_ME_1_1": 1, "SET_ME_1_2": 1, "LKAS_ON_BTN": self.lane_keeping_button}
      yield acc_bus, "PCW_ADAS", {}
      for name in ("STALKS", "METER_CLUSTER", "BSD_RADAR", "EPB_STATUS"):
        yield 0, name, {}

  def _car(self):
    """The next 10 ms begin, and the panda gets what the car sends."""
    self.safety.set_timer((self.frame + 1) * 10_000)
    self.angles.append(self.angle)
    can = []
    for bus, name, values in self._car_messages():
      if name not in self.silent:
        for panda, sees in ((True, values | self.only_panda_sees.get(name, {})), (False, values)):
          if panda or name in self.only_panda_sees:
            addr, dat, _ = self.packer.make_can_msg(name, bus, sees)
          if panda:
            self.assertTrue(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), name)
        can.append(CanData(addr, dat, bus))
    return can

  def step(self, target=0., cancel=False, driver_steers=False, may_refuse=False):
    """10 ms: the car sends, openpilot answers. Returns the car's state and the steering command, if there is one."""
    can = self._car() + self.refused
    self.refused = []
    now = (self.frame + 1) * 10_000_000
    CS = self.CI.update([(now, can)])

    # as in selfdrived: the car's cruise turns openpilot on when it starts, and several things turn it off
    if CS.cruiseState.enabled and not self.cruise_before:
      self.enabled = True
    if not CS.cruiseState.enabled or CS.brakePressed or CS.steeringDisengage:
      self.enabled = False
    self.cruise_before = CS.cruiseState.enabled
    CC = structs.CarControl(enabled=self.enabled, latActive=self.enabled)
    CC.actuators.steeringAngleDeg = float(target)
    CC.cruiseControl.cancel = cancel

    steer = None
    for addr, dat, bus in self.CI.apply(CC.as_reader(), now)[1]:
      self.assertEqual(0, bus)
      self.assertTrue(addr in (STEERING_MODULE_ADAS, LKAS_HUD_ADAS, PCM_BUTTONS), hex(addr))
      if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
        self.assertTrue(may_refuse, (hex(addr), dat.hex(), self.frame, self.speed, self.angle, target))
        self.refused.append(CanData(addr, dat, bus + REFUSED_BY_PANDA))
        self.sent[addr, "refused"] += 1
        if addr == STEERING_MODULE_ADAS:
          self.last_command = None  # the car sees an end, and then a new start
        continue
      self.sent[addr] += 1
      if addr == STEERING_MODULE_ADAS:
        self.parser.update([(now, [CanData(addr, dat, bus)])])
        steer = dict(self.parser.vl["STEERING_MODULE_ADAS"])
        if steer["STEER_REQ"]:
          if self.last_command is None:  # the first one is where the wheel was in the last 30 ms
            self.assertLessEqual(min(self.angles) - 0.05, steer["STEER_ANGLE"])
            self.assertGreaterEqual(max(self.angles) + 0.05, steer["STEER_ANGLE"])
          else:
            self.assertLessEqual(abs(steer["STEER_ANGLE"] - self.last_command), MAX_ANGLE_STEP + 0.05)
          if not driver_steers:  # the car follows with a delay
            self.angle += 0.2 * (steer["STEER_ANGLE"] - self.angle)
        self.last_command = steer["STEER_ANGLE"] if steer["STEER_REQ"] else None
    if not self.enabled:
      self.last_command = None
    self.frame += 1
    return CS, steer

  def _reach(self):
    """The largest angle openpilot may ask for at this speed."""
    return min(self.PLATFORM.steer_angle_max, get_max_angle_vm(max(self.speed, 1), self.VM, CarControllerParams))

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
        self.assertEqual(self.PLATFORM.steer_set_me_ff, steer["SET_ME_FF"])
        largest = max(largest, abs(steer["STEER_ANGLE"]))
    self.assertGreater(largest, 0.9 * min(self.PLATFORM.steer_angle_max, 120))
    self.assertLessEqual(largest, self.PLATFORM.steer_angle_max)  # its own limit, not the Atto 3's
    self.assertTrue(CS.canValid)
    self.assertEqual(structs.CarState.GearShifter.drive, CS.gearShifter)
    self.assertEqual({STEERING_MODULE_ADAS, LKAS_HUD_ADAS}, set(self.sent))
    self.assertGreater(self.sent[STEERING_MODULE_ADAS], 3990)  # 50 Hz

  def test_starts_only_within_reach(self):
    # The driver turns tighter than openpilot may when the cruise comes on, or while openpilot steers. Then the wheel comes back.
    for speed, sign, engaged in itertools.product((1., 5., 15., 30.), (-1, 1), (False, True)):
      with self.subTest(speed=speed, sign=sign, engaged=engaged):
        self._restart()
        self.speed = speed
        if engaged:
          for _ in range(100):
            _, steer = self.step()
          self.assertTrue(self.last_command is not None)
          self.driver_torque = sign * (self.PLATFORM.steer_driver_override + 1)
          for _ in range(20):  # until openpilot lets go
            self.step(driver_steers=True)
          self.assertTrue(self.last_command is None)
        else:
          self.acc_state = 2
        self.angle = sign * (self._reach() * 1.3 + 10)
        for _ in range(100):
          self.step(driver_steers=True)
        self.acc_state = 3
        self.driver_torque = 0
        for _ in range(100):  # openpilot could steer now, but not from there
          self.step(target=sign * 300, driver_steers=True)
          self.assertTrue(self.last_command is None)

        started_at = None
        while started_at is None and abs(self.angle) > 1:
          self.angle -= sign * 1.  # 100 deg/s
          _, steer = self.step(target=sign * 300, driver_steers=True)
          if self.last_command is not None:
            started_at = self.angle
        assert started_at is not None, "it never started"
        self.assertLessEqual(abs(started_at), self._reach())
        self.assertGreater(abs(started_at), self._reach() - 5)  # and not much later
        for _ in range(200):
          self.step(target=-sign * 300)

  def test_wheel_goes_past_the_limit(self):
    # while openpilot steers. That doesn't interrupt it, or it would let go in every tight turn
    for speed in (1., 15.):
      self._restart()
      self.speed = speed
      for _ in range(500):
        self.step(target=300)
      assert self.last_command is not None, "it let go"
      self.assertAlmostEqual(self._reach(), self.last_command, delta=0.1)
      for _ in range(50):
        self.angle = self._reach() + 10
        self.step(target=300, driver_steers=True)
        self.assertTrue(self.last_command is not None)

  def _assert_recovers(self, target, **kwargs):
    # 60 ms until openpilot knows and asks for nothing, 40 ms of that, and then it steers again
    for _ in range(12):
      CS, _ = self.step(target, may_refuse=True, **kwargs)
      self.assertFalse(CS.steerFaultTemporary and self.follows)
    self.assertTrue(self.enabled)
    assert self.last_command is not None, "it doesn't steer again"
    for _ in range(50):
      CS, _ = self.step(target, **kwargs)
      self.assertFalse(CS.steerFaultTemporary and self.follows)

  def test_recovers_when_the_panda_ends_steering(self):
    # The cruise is off for one message, and openpilot doesn't get that one. A hand holds the wheel a bit away from the command.
    # What the steering unit reports must not matter: nobody knows yet what LKS_PREPARED means on the Dolphin
    for (speed, wheel, target), follows in itertools.product(((30., 1., 0.), (20., 2., 5.), (12., -4., 6.)), (True, False)):
      with self.subTest(speed=speed, follows=follows):
        self._restart()
        self.speed, self.angle = speed, wheel
        for _ in range(100):
          self.step(target, driver_steers=True)
        self.assertTrue(self.last_command is not None)
        self.follows = follows
        self.only_panda_sees = {"ACC_HUD_ADAS": {"ACC_STATE": 2}}
        for _ in range(2):
          self.step(target, driver_steers=True, may_refuse=True)
        self.only_panda_sees = {}
        self._assert_recovers(target, driver_steers=True)
        self.assertGreater(self.sent[STEERING_MODULE_ADAS, "refused"], 0, "the panda never minded")

  def test_recovers_after_a_pause(self):
    # openpilot stands still for a moment and the car goes on. The panda has given the wheel back to the camera meanwhile
    for speed, target in ((3., 100.), (8., 60.), (15., 10.)):
      with self.subTest(speed=speed):
        self._restart()
        self.speed = speed
        target = min(target, self._reach())
        while self.angle < 0.8 * target:
          self.step(target)
        for _ in range(22):
          self._car()
          self.angle *= 0.9  # and it straightens
          self.frame += 1
        self._assert_recovers(target)
        self.assertGreater(self.sent[STEERING_MODULE_ADAS, "refused"], 0, "the panda never minded")

  def test_warns_while_the_panda_keeps_refusing(self):
    # It starts again after each refusal, but doesn't forget that the steering unit hasn't followed for a while
    self.speed = 15.
    for _ in range(100):
      self.step(target=3)
    self.follows = False
    warned = False
    for _ in range(100):
      self.safety.set_controls_allowed(False)
      warned |= self.step(target=3, may_refuse=True)[0].steerFaultTemporary
    self.assertTrue(warned)
    self.assertGreater(self.sent[STEERING_MODULE_ADAS, "refused"], 10)

  def test_starts_after_a_gap_in_the_wheel_angle(self):
    # The panda wants to see the wheel for a while before it accepts a start, and the controller doesn't know that.
    # The angle is missing shortly before openpilot starts, or in the middle of it.
    refused = Counter()
    for gap, begin in itertools.product((3, 6, 7, 9), range(-6, 6)):
      with self.subTest(gap=gap, begin=begin):
        self._restart()
        self.speed = 15.
        for i in range(-100, 30):
          self.acc_state = 3 if i >= 0 else 2
          self.silent = {"STEER_MODULE_2"} if begin <= i < begin + gap else set()
          CS, _ = self.step(target=5 if i >= 0 else 0, may_refuse=True)
          self.assertFalse(CS.steerFaultTemporary)
        assert self.last_command is not None, "it never started"
        refused[gap] += self.sent[STEERING_MODULE_ADAS, "refused"]
        for _ in range(100):
          self.step(target=5)
    self.assertEqual(0, refused[3])
    for gap in (6, 7, 9):
      self.assertGreater(refused[gap], 0, "the panda never minded")

  def test_refusals_are_no_fault_of_the_bus(self):
    # Only a few messages come back, so their counter jumps. openpilot must not take that for a broken connection.
    self.speed = 15.
    for i in range(40):
      addr, dat, _ = self.packer.make_can_msg("STEERING_MODULE_ADAS", 0, {"STEER_REQ": 1, "COUNTER": i * 5 % 16})
      self.refused = [CanData(addr, dat, REFUSED_BY_PANDA)]
      for _ in range(12):
        CS, _ = self.step(target=5)
        self.assertTrue(CS.canValid)
        self.assertFalse(CS.canTimeout)
      assert self.last_command is not None, "it doesn't steer again"

    # a message without a request to steer says nothing about steering, and neither does somebody else's
    assert isinstance(self.CI.CS, CarState)
    steer, idle = (create_steering_control(self.packer, 5., steering, 0, False, 0x64) for steering in (True, False))
    display = self.packer.make_can_msg("LKAS_HUD_ADAS", 0, {})
    for (addr, dat, _), bus, counts in ((idle, REFUSED_BY_PANDA, False), (steer, 128, False), (steer, 2, False), (display, REFUSED_BY_PANDA, False),
                                        (steer, REFUSED_BY_PANDA, True)):
      self.CI.update([(self.frame, [CanData(addr, dat, bus)])])
      self.assertEqual(counts, self.CI.CS.steer_refused, (hex(addr), dat.hex(), bus))

  def test_speed_jumps_at_the_limit(self):
    # a bump, or wheel speeds that didn't arrive for a moment. The largest angle for the speed is suddenly smaller
    for speed, jump in ((8., 0.3), (10., 0.3), (15., 0.3), (15., -0.3), (30., 0.3)):
      with self.subTest(speed=speed, jump=jump):
        self._restart()
        self.speed = speed
        for _ in range(300):
          self.step(target=300)
        assert self.last_command is not None
        self.assertAlmostEqual(self._reach(), self.last_command, delta=0.3)
        self.speed += jump
        for _ in range(100):
          self.step(target=300)
        assert self.last_command is not None
        self.assertAlmostEqual(self._reach(), self.last_command, delta=0.3)

  def test_short_presses_between_two_updates(self):
    assert_short_presses_count(self, self.CI, self.packer, self.PLATFORM)

  def test_driver_and_openpilot(self):
    # both at the wheel, with cruise and brake going on and off
    rng = np.random.default_rng(1)
    target = turning = 0.
    driver_steers = False
    starts = 0
    for i in range(12000):  # 2 min
      self.speed = float(np.clip(self.speed + rng.normal(0, 0.03) + (0.012 if i % 6000 < 3000 else -0.012), 0, 40))
      if rng.random() < 0.02:
        target = rng.uniform(-1, 1) * rng.choice((1, 1, 3)) * self._reach()
      if rng.random() < 0.01:
        driver_steers = not driver_steers
        self.driver_torque = rng.uniform(-1, 1) * self.PLATFORM.steer_driver_disengage * 1.1 if driver_steers else 0
        turning = rng.uniform(-3, 3) if driver_steers else 0  # deg per 10 ms
      if driver_steers:
        self.angle = float(np.clip(self.angle + turning, -1.5 * self._reach(), 1.5 * self._reach()))
      if rng.random() < 0.02:
        self.acc_state = int(rng.choice((0, 2, 3, 3, 3, 5)))
      self.brake = int(rng.random() < (0.9 if self.brake else 0.002))
      before = self.last_command
      CS, _ = self.step(target, driver_steers=driver_steers)
      starts += before is None and self.last_command is not None
      self.assertTrue(CS.cruiseState.enabled or not self.safety.get_controls_allowed())
    self.assertGreater(starts, 10)

  def test_driver_holds_the_wheel(self):
    self.speed = 15.
    for _ in range(100):
      CS, steer = self.step()
    self.assertFalse(CS.steeringPressed)
    self.assertTrue(self.safety.get_controls_allowed())

    # a little: openpilot stops steering, but stays on
    self.driver_torque = -self.PLATFORM.steer_driver_override - 1
    commands = [steer for _, steer in (self.step() for _ in range(50)) if steer is not None]
    self.assertTrue(commands[0]["STEER_REQ"])
    self.assertFalse(commands[-1]["STEER_REQ"])
    self.assertTrue(self.safety.get_controls_allowed())

    # a lot: openpilot and the panda turn off, at the same moment
    self.driver_torque = -self.PLATFORM.steer_driver_disengage - 1
    disengaged = []
    for _ in range(20):
      CS, _ = self.step()
      disengaged.append(CS.steeringDisengage)
      self.assertEqual(CS.steeringDisengage, not self.safety.get_controls_allowed())
    self.assertFalse(disengaged[0])
    self.assertTrue(disengaged[-1])

  def test_a_light_touch_of_the_brake(self):
    self.speed = 15.
    for _ in range(20):
      CS, _ = self.step()
    self.assertFalse(CS.brakePressed)
    self.assertTrue(self.safety.get_controls_allowed())
    self.brake = 1
    for _ in range(2):
      CS, _ = self.step()
    self.assertTrue(CS.brakePressed)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_switch(self):
    for pressed in (1, 0):
      CS = self.CI.update([(pressed, [CanData(*self.packer.make_can_msg("DRIVE_STATE", 0, {"BRAKE_PRESSED": pressed}))])])
      self.assertEqual(bool(pressed), CS.brakePressed)

  def test_engages_with_the_cars_cruise(self):
    for state in range(8):
      self.acc_state = state
      for _ in range(4):
        CS, _ = self.step()
      with self.subTest(state=state):
        self.assertEqual(state in (3, 5), CS.cruiseState.enabled)
        self.assertEqual(CS.cruiseState.enabled, self.safety.get_controls_allowed())
        self.assertAlmostEqual(100 / 3.6, CS.cruiseState.speed, places=2)

  def test_lane_keeping_button(self):
    # it does nothing, and neither does the setting that remembers it on the Atto 3
    assert isinstance(self.CI.CS, CarState)
    for remembered in (True, False):
      self.CI.CS.lks_enabled = remembered
      for i in range(200):
        self.lane_keeping_button = i // 20 % 2
        CS, _ = self.step()
        self.assertTrue(CS.cruiseState.enabled)
        self.assertFalse(CS.invalidLkasSetting)
        self.assertTrue(self.safety.get_controls_allowed())

  def test_cancel(self):
    for _ in range(100):
      self.step(cancel=True)
    self.assertEqual(10, self.sent[PCM_BUTTONS])

  def test_every_wheel_counts(self):
    for wheel, raw in itertools.product(DOLPHIN_WHEELS, (4000, 1, 0)):
      with self.subTest(wheel=wheel, raw=raw):
        addr, dat, bus = self.packer.make_can_msg("WHEELSPEED_CLEAN", 0, {wheel: raw})
        CS = self.CI.update([(self.frame, [CanData(addr, dat, bus)])])
        self.assertTrue(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
        self.assertAlmostEqual(raw / 4 * self.PLATFORM.wheelspeed_to_kph / 3.6, CS.vEgoRaw, places=3)
        self.assertEqual(raw == 0, CS.standstill)
        self.assertEqual(CS.standstill, not self.safety.get_vehicle_moving())

  def test_params(self):
    self.assertTrue(self.CP.dashcamOnly)  # nothing says here which firmware it has
    self.assertTrue(self.CP.radarUnavailable)
    self.assertFalse(self.CP.alphaLongitudinalAvailable)
    self.assertTrue(self.CP.pcmCruise)
    param = self.CP.safetyConfigs[0].safetyParam
    self.assertEqual(self.PLATFORM.acc_bus == 0, bool(param & BydSafetyFlags.ACC_ON_CAR_BUS))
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


class TestDolphinSmallAngle(TestDolphin):
  """The first tests on the road begin with a limit like this one."""
  PLATFORM = replace(PRETEND, steer_angle_max=8.)


class TestDolphinLargeAngle(TestDolphin):
  PLATFORM = replace(PRETEND, steer_angle_max=300.)


class TestDolphinAccOnCarBus(TestDolphin):
  """The same if the cruise messages come from the car, as on the Seal."""
  PLATFORM = replace(PRETEND, acc_bus=0)


@unittest.skipUnless(VALUES_KNOWN, "the Dolphin hasn't been measured yet")
class TestDolphinMeasured(TestDolphin):
  """And once more with the real constants, in values.py and in byd.h."""
  PLATFORM = replace(DOLPHIN, unconfirmed=())

  def _set_constants(self):
    pass


if __name__ == "__main__":
  unittest.main()
