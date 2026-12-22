#!/usr/bin/env python3
import itertools
import unittest
import numpy as np

from opendbc.car.byd.interface import CarInterface
from opendbc.car.byd.values import CAR, BydSafetyFlags, CarControllerParams, SAFETY_PLATFORM_PARAMS
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import away_round
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_byd as test_byd  # the module, so that its tests don't run again here

DOLPHIN_PARAM = int(BydSafetyFlags.LKS_ON) | SAFETY_PLATFORM_PARAMS["BYD_DOLPHIN"].safety_param
WHEELS = ("FL", "FR", "BL", "BR")

# The made-up constants of byd_dolphin_pretend_measured() in libsafety/safety.c
PRETEND_STEER_RATIO = 15.0
PRETEND_WHEELSPEED_TO_KPH = 0.065
PRETEND_ANGLE_MAX = 120
PRETEND_DRIVER_DISENGAGE = 30
MAX_ANGLE_STEP = CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE


class TestBydDolphinNotMeasured(unittest.TestCase):
  """The panda must not send anything to a Dolphin before its constants are known."""

  def setUp(self):
    self.safety = libsafety_py.libsafety

  def _init(self, param):
    self.assertEqual(0, self.safety.set_safety_hooks(CarParams.SafetyModel.byd, param))
    self.safety.init_tests()
    self.safety.set_timer(1000000)

  def test_same_as_in_python(self):
    # fill in the constants in values.py and byd.h together
    self._init(DOLPHIN_PARAM)
    self.assertEqual(SAFETY_PLATFORM_PARAMS["BYD_DOLPHIN"].measured, self.safety.safety_a.setup.byd_platform_known)

  @unittest.skipIf(SAFETY_PLATFORM_PARAMS["BYD_DOLPHIN"].measured, "the Dolphin has been measured")
  def test_nothing_is_sent(self):
    for flags in range(1 << 4):
      self._init(DOLPHIN_PARAM | flags)
      for controls_allowed, cruise_engaged in itertools.product((False, True), repeat=2):
        self.safety.set_controls_allowed(controls_allowed)
        self.safety.set_cruise_engaged_prev(cruise_engaged)
        for bus, addr in itertools.product(range(3), range(0x800)):
          for dat in (b"\x00" * 8, b"\x00\x00\x20\x00\x00\xff\x0f\x00", b"\xff" * 8):  # the second one asks to steer to 0 degrees
            msg = libsafety_py.make_CANPacket(addr, bus, dat)
            self.assertFalse(self.safety.safety_tx_hook(msg), (flags, controls_allowed, bus, hex(addr)))

  def test_one_missing_constant_is_enough(self):
    # steer straight ahead, the display, cancel
    messages = ((test_byd.STEERING_MODULE_ADAS, b"\x00\x00\x20\x00\x00\xff\x0f\x00"), (test_byd.LKAS_HUD_ADAS, b"\x00" * 8),
                (test_byd.PCM_BUTTONS, b"\x00\x00\x08\x00\x00\x00\x00\x00"))
    for missing in range(6):
      self._init(DOLPHIN_PARAM)
      self.safety.byd_dolphin_pretend_measured(missing)
      self.safety.set_controls_allowed(True)
      self.safety.set_cruise_engaged_prev(True)
      for addr, dat in messages:
        with self.subTest(missing=missing, addr=hex(addr)):
          self.assertEqual(missing == 0, self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, 0, dat)))

  @unittest.skipIf(SAFETY_PLATFORM_PARAMS["BYD_DOLPHIN"].measured, "the Dolphin has been measured")
  def test_the_car_is_left_alone(self):
    self._init(DOLPHIN_PARAM)
    for addr in range(0x800):
      self.assertEqual(2, self.safety.safety_fwd_hook(0, addr))
      self.assertEqual(0, self.safety.safety_fwd_hook(2, addr))


class TestBydDolphinSafety(test_byd.TestBydSafety):
  """The code that will use the constants, with made-up ones."""
  DBC = "byd_dolphin"
  SAFETY_PARAM = DOLPHIN_PARAM
  TX_MSGS = [[test_byd.STEERING_MODULE_ADAS, 0], [test_byd.LKAS_HUD_ADAS, 0], [test_byd.PCM_BUTTONS, 0]]

  ACC_BUS = 2
  STEER_ANGLE_MAX = PRETEND_ANGLE_MAX
  STEER_DRIVER_DISENGAGE = PRETEND_DRIVER_DISENGAGE

  def setUp(self):
    super().setUp()
    self.safety.byd_dolphin_pretend_measured(0)
    CP = CarInterface.get_non_essential_params(CAR.BYD_DOLPHIN)
    CP.steerRatio = PRETEND_STEER_RATIO
    self.VM = VehicleModel(CP)

  def _reset_safety_hooks(self):
    super()._reset_safety_hooks()
    self.safety.byd_dolphin_pretend_measured(0)

  def _wheels_msg(self, *raw):
    return self.packer.make_can_msg_safety("WHEELSPEED_CLEAN", self.MAIN_BUS, {f"WHEELSPEED_{w}": v for w, v in zip(WHEELS, raw, strict=True)})

  def _speed_msg(self, speed):
    return self._wheels_msg(*[away_round(speed * 3.6 / PRETEND_WHEELSPEED_TO_KPH)] * 4)

  def _pcm_status_msg(self, enable):
    return self._acc_state_msg(3 if enable else 0)

  def _acc_state_msg(self, state, bus=None):
    return self.packer.make_can_msg_safety("ACC_HUD_ADAS", self.ACC_BUS if bus is None else bus, {"ACC_STATE": state})

  def _seen_speed(self, raw):
    """The speed the panda works with, after both roundings."""
    return away_round(raw * PRETEND_WHEELSPEED_TO_KPH / 3.6 * 1000) / 1000

  # not on the Dolphin: a switch for the platform, openpilot longitudinal, the camera's lane keeping switched by button
  test_platform_bit_default_falls_back_to_atto3 = None
  test_platform_bit_unknown_denies_steer = None
  test_platform_bit_atto3_explicit = None
  test_platform_param_low_bit = None
  test_lks_param_exact_bit = None
  test_lks_switch_gates_controls = None
  test_lks_btn_held_and_rising_without_acc = None
  test_lks_button_on_camera_bus_does_not_toggle = None
  test_bus2_buttons_follow_stock = None
  # covered below, or for every message by the shared tests
  test_rx_checksums = None
  test_rx_checksum = None
  test_rx_counters = None

  def test_long_param_is_ignored(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | BydSafetyFlags.LONG_CONTROL)
    self.safety.init_tests()
    self.safety.byd_dolphin_pretend_measured(0)
    self.assertFalse(self.safety.safety_a.setup.byd_longitudinal)
    self.test_long_msgs_blocked_without_long()

  def test_cruise_buttons(self):
    # only cancel, only towards the car, only while its cruise is active
    buttons = ("SET_BTN", "RES_BTN", "LKAS_ON_BTN", "DEC_DISTANCE_BTN", "INC_DISTANCE_BTN", "ACC_ON_BTN")
    for cruise_engaged in (False, True):
      self.assertTrue(self._rx(self._pcm_status_msg(cruise_engaged)))
      for pressed in itertools.product((False, True), repeat=len(buttons)):
        values = dict(zip(buttons, pressed, strict=True)) | {"SET_ME_1_1": True, "SET_ME_1_2": True}
        with self.subTest(cruise_engaged=cruise_engaged, buttons=pressed):
          should_tx = not any(pressed[:5]) and (not pressed[5] or cruise_engaged)
          self.assertEqual(should_tx, self._tx(self.packer.make_can_msg_safety("PCM_BUTTONS", self.MAIN_BUS, values)))
          self.assertFalse(self._tx(self.packer.make_can_msg_safety("PCM_BUTTONS", self.CAM_BUS, values)))

  def test_lane_keeping_button_does_nothing(self):
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    for pressed in (True, False, True, True, False):
      self.assertTrue(self._rx(self._lks_btn_msg(pressed)))
      self.assertTrue(self._rx(self._pcm_status_msg(True)))
      self.assertTrue(self.safety.get_controls_allowed())

  def test_acc_states_gate_controls(self):
    for state in range(8):
      with self.subTest(state=state):
        self.assertTrue(self._rx(self._acc_state_msg(0)))
        self.assertTrue(self._rx(self._acc_state_msg(state)))
        self.assertEqual(state in (3, 5), self.safety.get_controls_allowed())

  def test_acc_state_on_the_other_bus_is_ignored(self):
    other = 2 - self.ACC_BUS
    self._rx(self._acc_state_msg(3, other))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self._rx(self._acc_state_msg(0, other))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_vehicle_speed_measurements(self):
    # twelve bits end at 266 km/h, a little before the shared test does
    self._common_measurement_test(self._speed_msg, 0, 70, 1, self.safety.get_vehicle_speed_min, self.safety.get_vehicle_speed_max)

  def test_wheel_speeds(self):
    # each wheel counts with its own twelve bits, and the four fault bits next to the first one don't
    for i in range(4):
      for bit in range(12):
        raw = [0] * 4
        raw[i] = 1 << bit
        for _ in range(common.MAX_SAMPLE_VALS):
          self.assertTrue(self._rx(self._wheels_msg(*raw)))
        self.assertTrue(self.safety.get_vehicle_moving())
        self.assertAlmostEqual(self._seen_speed(raw[i] / 4), self.safety.get_vehicle_speed_max(), delta=0.0011)

    for _ in range(common.MAX_SAMPLE_VALS):
      dat = bytearray(bytes(self._wheels_msg(0, 0, 0, 0)[0].data[0:8]))
      dat[1] |= 0xF0
      dat[7] = (~sum(dat[:7])) & 0xFF
      self.assertTrue(self._rx(common.make_msg(self.MAIN_BUS, 0x1F0, dat=bytes(dat))))
    self.assertFalse(self.safety.get_vehicle_moving())
    self.assertEqual(0, self.safety.get_vehicle_speed_max())

  def test_lateral_accel_limit(self):
    for speed in np.linspace(1, 40, 100):
      raw = away_round((speed + 1) * 3.6 / PRETEND_WHEELSPEED_TO_KPH)  # the safety code takes 1 m/s off
      limit = test_byd.safety_max_can(get_max_angle_vm(self._seen_speed(raw) - 1, self.VM, CarControllerParams))
      limit = min(limit, self.STEER_ANGLE_MAX * self.DEG_TO_CAN)
      for sign in (-1, 1):
        for over in (0, 1):
          with self.subTest(speed=speed, sign=sign, over=over):
            self.safety.set_controls_allowed(True)
            for _ in range(common.MAX_SAMPLE_VALS):
              self._rx(self._wheels_msg(*[raw] * 4))
            self.safety.set_desired_angle_last(sign * limit)
            self.assertEqual(not over, self._tx(self._angle_cmd_msg(sign * (limit + over) / self.DEG_TO_CAN, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(1, 40, 100):
      raw = away_round((speed + 1) * 3.6 / PRETEND_WHEELSPEED_TO_KPH)
      step = test_byd.safety_max_can(get_max_angle_delta_vm(self._seen_speed(raw) - 1, self.VM, CarControllerParams))
      # at low speed the vehicle model would allow any angle at once
      step = min(step, MAX_ANGLE_STEP * self.DEG_TO_CAN)
      for start, sign, over in itertools.product((-200, 0, 200), (-1, 1), (0, 1)):
        limit = test_byd.safety_max_can(get_max_angle_vm(self._seen_speed(raw) - 1, self.VM, CarControllerParams))
        if abs(start) + step + 1 > min(limit, self.STEER_ANGLE_MAX * self.DEG_TO_CAN):
          continue
        with self.subTest(speed=speed, start=start, sign=sign, over=over):
          self.safety.set_controls_allowed(True)
          for _ in range(common.MAX_SAMPLE_VALS):
            self._rx(self._wheels_msg(*[raw] * 4))
          self.safety.set_desired_angle_last(start)
          self.assertEqual(not over, self._tx(self._angle_cmd_msg((start + sign * (step + over)) / self.DEG_TO_CAN, True)))

  def test_standstill(self):
    # the vehicle model alone accepts 200 degrees in one frame here
    self._reset_speed_measurement(0)
    self.safety.set_controls_allowed(True)
    self.safety.set_desired_angle_last(0)
    self.assertFalse(self._tx(self._angle_cmd_msg(MAX_ANGLE_STEP + 0.1, True)))
    for angle in np.arange(MAX_ANGLE_STEP, self.STEER_ANGLE_MAX + 0.1, MAX_ANGLE_STEP):
      self.assertTrue(self._tx(self._angle_cmd_msg(angle, True)))
    self.assertFalse(self._tx(self._angle_cmd_msg(self.STEER_ANGLE_MAX + 0.1, True)))

  def test_wheel_turned_further_than_openpilot_may(self):
    # the driver can turn the wheel past openpilot's limit, and the idle message then has to stay at the limit
    self.safety.set_controls_allowed(True)
    self._reset_angle_measurement(self.STEER_ANGLE_MAX + 100)
    self.assertTrue(self._tx(self._angle_cmd_msg(self.STEER_ANGLE_MAX, False)))
    self.assertFalse(self._tx(self._angle_cmd_msg(self.STEER_ANGLE_MAX + 100, True)))


class TestBydDolphinAccOnCarBusSafety(TestBydDolphinSafety):
  """The same if the cruise messages come from the car, as on the Seal."""
  SAFETY_PARAM = DOLPHIN_PARAM | BydSafetyFlags.ACC_ON_CAR_BUS
  ACC_BUS = 0


class TestBydAtto3IgnoresDolphinFlags(unittest.TestCase):
  def test_acc_bus(self):
    safety = libsafety_py.libsafety
    param = SAFETY_PLATFORM_PARAMS["BYD_ATTO_3"].safety_param | BydSafetyFlags.LKS_ON | BydSafetyFlags.ACC_ON_CAR_BUS
    self.assertEqual(0, safety.set_safety_hooks(CarParams.SafetyModel.byd, param))
    self.assertFalse(safety.safety_a.setup.byd_acc_on_car_bus)
    self.assertFalse(safety.safety_a.setup.byd_dolphin)


if __name__ == "__main__":
  unittest.main()
