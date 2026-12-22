#!/usr/bin/env python3
import itertools
import math
import unittest
import numpy as np

from opendbc.car import DT_CTRL, scale_tire_stiffness_per_mass
from opendbc.car.byd.interface import CarInterface
from opendbc.car.byd.values import CAR, DOLPHIN, BydSafetyFlags, CarControllerParams, SAFETY_PLATFORM_PARAMS, known_or
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import away_round
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_byd as test_byd  # the module, so that its tests don't run again here

DOLPHIN_PARAM = int(BydSafetyFlags.LKS_ON) | DOLPHIN.safety_param
WHEELS = ("FL", "FR", "BL", "BR")
MAX_ANGLE_STEP = CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE
STEER_TIMEOUT_US = 200000

VALUES_KNOWN = not set(DOLPHIN.missing) - set(DOLPHIN.unconfirmed)


class TestBydDolphinNotMeasured(unittest.TestCase):
  """The panda must not send anything to a Dolphin before its constants are known."""

  def setUp(self):
    self.safety = libsafety_py.libsafety

  def _init(self, param):
    self.assertEqual(0, self.safety.set_safety_hooks(CarParams.SafetyModel.byd, param))
    self.safety.init_tests()
    self.safety.set_timer(1000000)

  def _skip_if_known(self):
    self._init(DOLPHIN_PARAM)
    if self.safety.safety_a.setup.byd_platform_known:
      self.skipTest("the constants in byd.h are filled in")

  def test_same_as_in_python(self):
    """Fill in values.py first. This test then says what byd.h needs."""
    self._init(DOLPHIN_PARAM)
    setup = self.safety.safety_a.setup
    params, limits = setup.byd_steer_params, setup.byd_steer_limits
    slip_factor = calc_slip_factor(VehicleModel(CarInterface.get_non_essential_params(CAR.BYD_DOLPHIN)))
    for name, python, panda in (
      ("BYD_DOLPHIN_STEER_RATIO", DOLPHIN.steer_ratio, params.steer_ratio),
      ("BYD_DOLPHIN_SLIP_FACTOR", math.nan if math.isnan(DOLPHIN.tire_stiffness_factor) else slip_factor, params.slip_factor),
      ("BYD_DOLPHIN_WHEELSPEED_TO_KPH", DOLPHIN.wheelspeed_to_kph, setup.byd_wheelspeed_to_kph),
      ("BYD_DOLPHIN_MAX_ANGLE", DOLPHIN.steer_angle_max * 10, limits.max_angle),
      ("BYD_DOLPHIN_MAX_DRIVER_TORQUE", DOLPHIN.steer_driver_disengage * 10, setup.byd_max_driver_torque),
      ("wheelbase", DOLPHIN.wheelbase, params.wheelbase),
      ("angle_deg_to_can", 10, limits.angle_deg_to_can),
      ("frequency", 1 / (CarControllerParams.STEER_STEP * DT_CTRL), limits.frequency),
    ):
      with self.subTest(name):
        expected = known_or(python, 0.)  # not measured
        self.assertAlmostEqual(expected, panda, delta=abs(expected) * 1e-6, msg=f"{name} in byd.h has to be {expected:.10g}")

  def test_plausible(self):
    """A decimal point in the wrong place, or miles, would pass everything else: the panda gets the same number."""
    for name, low, high in (
      ("steer_ratio", 12, 20),  # Atto 3: 17.2
      ("tire_stiffness_factor", 0.4, 2),  # Atto 3: 0.56 to 1, depending on the ratio it is used with
      ("steer_angle_max", 5, 390),
      ("wheelspeed_to_kph", 0.06, 0.08),  # Atto 3: 0.069
      ("steer_driver_override", 5, 100),  # Atto 3: 22. A hand that only rests on the wheel already gives 6 to 10.
      ("steer_driver_disengage", 10, 200),  # Atto 3: 100. The signal ends at 204.7.
      ("steer_set_me_ff", 0, 255),
    ):
      with self.subTest(name):
        value = getattr(DOLPHIN, name)
        if not math.isnan(value):
          self.assertTrue(low <= value <= high, f"{value} is hardly possible, it should be between {low} and {high}")
    self.assertTrue(math.isnan(DOLPHIN.acc_bus) or DOLPHIN.acc_bus in (0, 2))
    self.assertFalse(DOLPHIN.steer_driver_override >= DOLPHIN.steer_driver_disengage)

  def test_nothing_is_sent(self):
    self._skip_if_known()
    for flags in range(1 << 4):
      self._init(DOLPHIN_PARAM | flags)
      for controls_allowed, cruise_engaged in itertools.product((False, True), repeat=2):
        self.safety.set_controls_allowed(controls_allowed)
        self.safety.set_cruise_engaged_prev(cruise_engaged)
        for bus, addr in itertools.product(range(3), range(0x800)):
          for dat in (b"\x00" * 8, b"\x00\x00\x20\x00\x00\xff\x0f\x00", b"\xff" * 8):  # the second one asks to steer to 0 degrees
            msg = libsafety_py.make_CANPacket(addr, bus, dat)
            self.assertFalse(self.safety.safety_tx_hook(msg), (flags, controls_allowed, bus, hex(addr)))
      # and trying it doesn't keep the camera's own messages away from the car
      for addr in range(0x800):
        self.assertEqual(2, self.safety.safety_fwd_hook(0, addr))
        self.assertEqual(0, self.safety.safety_fwd_hook(2, addr))

  def test_one_missing_constant_is_enough(self):
    # steer straight ahead, the display, cancel
    messages = ((test_byd.STEERING_MODULE_ADAS, b"\x00\x00\x20\x00\x00\xff\x0f\x00"), (test_byd.LKAS_HUD_ADAS, b"\x00" * 8),
                (test_byd.PCM_BUTTONS, b"\x00\x00\x08\x00\x00\x00\x00\x00"))
    for missing in range(6):
      self._init(DOLPHIN_PARAM)
      self.safety.byd_dolphin_pretend_measured(missing, 1200)
      for counter in range(common.MAX_SAMPLE_VALS):  # the wheel is at 0
        self.assertTrue(self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x11F, 0, bytes([0, 0, 0, 0, counter * 0x11]))))
      self.safety.set_controls_allowed(True)
      self.safety.set_cruise_engaged_prev(True)
      for addr, dat in messages:
        with self.subTest(missing=missing, addr=hex(addr)):
          self.assertEqual(missing == 0, self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, 0, dat)))


class TestBydDolphinSafety(test_byd.TestBydSafety):
  """The code that will use the constants, with the made-up ones of byd_dolphin_pretend_measured() in libsafety/safety.c."""
  DBC = "byd_dolphin"
  SAFETY_PARAM = DOLPHIN_PARAM
  TX_MSGS = [[test_byd.STEERING_MODULE_ADAS, 0], [test_byd.LKAS_HUD_ADAS, 0], [test_byd.PCM_BUTTONS, 0]]

  ACC_BUS = 2
  STEER_RATIO = 15.
  TIRE_STIFFNESS_FACTOR = 1.
  WHEELSPEED_TO_KPH = 0.065
  STEER_ANGLE_MAX = 120
  STEER_DRIVER_DISENGAGE = 30

  def setUp(self):
    super().setUp()
    self._set_constants()
    CP = CarInterface.get_non_essential_params(CAR.BYD_DOLPHIN)
    CP.steerRatio = self.STEER_RATIO
    CP.tireStiffnessFrontPerMass, CP.tireStiffnessRearPerMass = scale_tire_stiffness_per_mass(CP.wheelbase, CP.centerToFront,
                                                                                              self.TIRE_STIFFNESS_FACTOR)
    self.VM = VehicleModel(CP)

  def _set_constants(self):
    self.safety.byd_dolphin_pretend_measured(0, self.STEER_ANGLE_MAX * 10)

  def _reset_safety_hooks(self):
    super()._reset_safety_hooks()
    self._set_constants()

  def _wheels_msg(self, *raw):
    return self.packer.make_can_msg_safety("WHEELSPEED_CLEAN", self.MAIN_BUS, {f"WHEELSPEED_{w}": v for w, v in zip(WHEELS, raw, strict=True)})

  def _speed_msg(self, speed):
    return self._wheels_msg(*[away_round(speed * 3.6 / self.WHEELSPEED_TO_KPH)] * 4)

  def _pedal_msg(self, gas=0, brake=0):
    return self.packer.make_can_msg_safety("PEDAL", self.MAIN_BUS, {"GAS_PEDAL": gas / 100, "BRAKE_PEDAL": brake / 100})

  def _brake_switch_msg(self, pressed):
    return self.packer.make_can_msg_safety("DRIVE_STATE", self.MAIN_BUS, {"BRAKE_PRESSED": pressed})

  def _user_gas_msg(self, gas):
    return self._pedal_msg(gas=gas)

  def _user_brake_msg(self, brake):
    return self._pedal_msg(brake=int(brake))  # the lightest press there is

  def _pcm_status_msg(self, enable):
    return self._cruise_state_msg(3 if enable else 0)

  def _cruise_state_msg(self, state, bus=None):
    return self.packer.make_can_msg_safety("ACC_HUD_ADAS", self.ACC_BUS if bus is None else bus, {"ACC_STATE": state})

  def _angle_cmd_msg(self, angle, enabled, increment_timer=True):
    msg = super()._angle_cmd_msg(angle, enabled, increment_timer)
    # the car sends the wheel's angle all the time, the shared tests only when it changes
    for copy in (self.safety.safety_a, self.safety.safety_b):
      copy.state.byd_angle_ts = self.safety.microsecond_timer_get()
      copy.state.byd_angle_frames = common.MAX_SAMPLE_VALS
    return msg

  def _seen_speed(self, raw):
    """The speed the panda works with, after both roundings."""
    return away_round(raw * self.WHEELSPEED_TO_KPH / 3.6 * 1000) / 1000

  def _start_steering(self, wheel=0, speed=0):
    """openpilot steers, and has just asked for the angle that the wheel has."""
    self._reset_safety_hooks()
    self.__class__.cnt_angle_cmd = 50  # one second after the start, so that the timeouts have passed
    self._reset_speed_measurement(speed)
    self._reset_angle_measurement(wheel)
    self.safety.set_controls_allowed(True)
    for steer in (False, True):
      self.assertTrue(self._tx(self._angle_cmd_msg(wheel, steer)))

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
  test_brake_pedal_position_is_ignored = None  # see test_both_brake_signals_count
  # test_rx_checks makes sure that the shared tests check every message
  test_rx_checksums = None
  test_rx_counters = None

  def test_rx_checks(self):
    # the shared tests skip what a check says it ignores, so this is where it says that it ignores nothing
    config = self.safety.safety_a.setup.current_safety_config
    checks = {}
    for i in range(config.rx_checks_len):
      first, *others = config.rx_checks[i].msg
      self.assertEqual([0] * len(others), [m.addr for m in others])
      checks[first.addr, first.bus] = (first.len, first.frequency)
      self.assertEqual((15, False, False), (first.max_counter, first.ignore_counter, first.ignore_checksum), hex(first.addr))
    self.assertEqual({
      (0x11F, 0): (5, 100),
      (0x1FC, 0): (8, 50),
      (0x1F0, 0): (8, 50),
      (0x242, 0): (8, 50),
      (0x342, 0): (8, 50),
      (0x32D, self.ACC_BUS): (8, 50),
      (0x316, 2): (8, 50),
    }, checks)

  def test_every_low_byte_is_a_dolphin(self):
    # only the high byte says which car it is
    for low in range(0x100):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, DOLPHIN.safety_param | low)
      setup = self.safety.safety_a.setup
      self.assertEqual((True, bool(low & BydSafetyFlags.ACC_ON_CAR_BUS), False), (setup.byd_dolphin, setup.byd_acc_on_car_bus, setup.byd_longitudinal))

  def test_long_param_is_ignored(self):
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | BydSafetyFlags.LONG_CONTROL)
    self.safety.init_tests()
    self._set_constants()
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

  def test_both_brake_signals_count(self):
    for order in itertools.permutations((self._brake_switch_msg, self._user_brake_msg)):
      self._reset_safety_hooks()
      self.safety.set_controls_allowed(True)
      for msg in order:
        self.assertTrue(self._rx(msg(0)))
      self.assertFalse(self.safety.get_brake_pressed_prev())
      self.assertTrue(self.safety.get_controls_allowed())

      # the first one turns controls off, and the brake counts as pressed until both are released
      for i, msg in enumerate(order):
        self.assertTrue(self._rx(msg(1)))
        self.assertTrue(self.safety.get_brake_pressed_prev())
        if i == 0:
          self.assertFalse(self.safety.get_controls_allowed())
      self.assertTrue(self._rx(order[0](0)))
      self.assertTrue(self.safety.get_brake_pressed_prev())
      self.assertTrue(self._rx(order[1](0)))
      self.assertFalse(self.safety.get_brake_pressed_prev())

  def test_lane_keeping_button_does_nothing(self):
    # and neither does the setting that remembers it on the Atto 3
    for param in (self.SAFETY_PARAM, self.SAFETY_PARAM & ~int(BydSafetyFlags.LKS_ON)):
      self.safety.set_safety_hooks(self.SAFETY_MODEL, param)
      self.safety.init_tests()
      self._set_constants()
      self.assertTrue(self._rx(self._pcm_status_msg(True)))
      self.assertTrue(self.safety.get_controls_allowed())
      for pressed in (True, False, True, True, False):
        self.assertTrue(self._rx(self._lks_btn_msg(pressed)))
        self.assertTrue(self._rx(self._pcm_status_msg(True)))
        self.assertTrue(self.safety.get_controls_allowed())

  def test_acc_states_gate_controls(self):
    for state in range(8):
      with self.subTest(state=state):
        self.assertTrue(self._rx(self._cruise_state_msg(0)))
        self.assertTrue(self._rx(self._cruise_state_msg(state)))
        self.assertEqual(state in (3, 5), self.safety.get_controls_allowed())

  def test_acc_state_on_the_other_bus_is_ignored(self):
    other = 2 - self.ACC_BUS
    self._rx(self._cruise_state_msg(3, other))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self._rx(self._cruise_state_msg(0, other))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_vehicle_speed_measurements(self):
    # twelve bits end earlier than the shared test does
    top = min(70, int(4095 * self.WHEELSPEED_TO_KPH / 3.6))
    self._common_measurement_test(self._speed_msg, 0, top, 1, self.safety.get_vehicle_speed_min, self.safety.get_vehicle_speed_max)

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

  def _set_wheels(self, raw):
    for _ in range(common.MAX_SAMPLE_VALS):
      self.assertTrue(self._rx(self._wheels_msg(*[raw] * 4)))

  def test_lateral_accel_limit(self):
    for speed in np.linspace(1, 40, 100):
      raw = away_round((speed + 1) * 3.6 / self.WHEELSPEED_TO_KPH)  # the safety code takes 1 m/s off
      limit = test_byd.safety_max_can(get_max_angle_vm(self._seen_speed(raw) - 1, self.VM, CarControllerParams))
      limit = min(limit, round(self.STEER_ANGLE_MAX * self.DEG_TO_CAN))
      for sign in (-1, 1):
        for over in (0, 1):
          with self.subTest(speed=speed, sign=sign, over=over):
            self.safety.set_controls_allowed(True)
            self._set_wheels(raw)
            self._reset_angle_measurement(sign * limit / self.DEG_TO_CAN)
            self.safety.set_desired_angle_last(sign * limit)
            self.assertEqual(not over, self._tx(self._angle_cmd_msg(sign * (limit + over) / self.DEG_TO_CAN, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(1, 40, 100):
      raw = away_round((speed + 1) * 3.6 / self.WHEELSPEED_TO_KPH)
      step = test_byd.safety_max_can(get_max_angle_delta_vm(self._seen_speed(raw) - 1, self.VM, CarControllerParams))
      # at low speed the vehicle model would allow any angle at once
      step = min(step, MAX_ANGLE_STEP * self.DEG_TO_CAN)
      limit = test_byd.safety_max_can(get_max_angle_vm(self._seen_speed(raw) - 1, self.VM, CarControllerParams))
      limit = min(limit, round(self.STEER_ANGLE_MAX * self.DEG_TO_CAN))
      for start, sign, over in itertools.product((-200, 0, 200), (-1, 1), (0, 1)):
        if abs(start) + step + 1 > limit:
          continue
        with self.subTest(speed=speed, start=start, sign=sign, over=over):
          self.safety.set_controls_allowed(True)
          self._set_wheels(raw)
          self._reset_angle_measurement(start / self.DEG_TO_CAN)
          self.safety.set_desired_angle_last(start)
          self.assertEqual(not over, self._tx(self._angle_cmd_msg((start + sign * (step + over)) / self.DEG_TO_CAN, True)))

  def test_angle_cmd_when_disabled(self):
    # The shared test goes to 90 degrees, whatever the maximum is. Without STEER_REQ only the wheel's angle may be sent,
    # and the maximum if the wheel is further away.
    angles = [round(share * self.STEER_ANGLE_MAX, 1) for share in (-1.5, -1, -0.9, -0.5, -0.1, 0, 0.1, 0.5, 0.9, 1, 1.5)]
    for controls_allowed, wheel, angle in itertools.product((True, False), angles, angles):
      self.safety.set_controls_allowed(controls_allowed)
      self._reset_angle_measurement(wheel)
      self._set_prev_desired_angle(angle)
      expected = min(max(wheel, -self.STEER_ANGLE_MAX), self.STEER_ANGLE_MAX)
      self.assertEqual(angle == expected, self._tx(self._angle_cmd_msg(angle, False)), (wheel, angle))
      if not controls_allowed:
        self.assertFalse(self._tx(self._angle_cmd_msg(angle, True)))

  def test_standstill(self):
    # the vehicle model alone accepts 200 degrees in one frame here
    for sign in (-1, 1):
      self._start_steering()
      for angle in np.arange(MAX_ANGLE_STEP, self.STEER_ANGLE_MAX + 0.1, MAX_ANGLE_STEP):
        self.assertTrue(self._tx(self._angle_cmd_msg(sign * angle, True)))
      self._start_steering()
      self.assertFalse(self._tx(self._angle_cmd_msg(sign * (MAX_ANGLE_STEP + 0.1), True)))
      self._start_steering(sign * self.STEER_ANGLE_MAX)
      self.assertFalse(self._tx(self._angle_cmd_msg(sign * (self.STEER_ANGLE_MAX + 0.1), True)))

  def test_refused_angle_stays_refused(self):
    # the vehicle model accepts these at standstill. If they counted as the last command, they would pass the second time
    turned = min(20, self.STEER_ANGLE_MAX - MAX_ANGLE_STEP)
    for wheel, sign in itertools.product((-turned, 0, turned), (-1, 1)):
      for angle in (MAX_ANGLE_STEP + 0.1, (MAX_ANGLE_STEP + self.STEER_ANGLE_MAX) / 2, self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX + 0.1):
        with self.subTest(wheel=wheel, angle=sign * angle):
          self._start_steering(wheel)
          for _ in range(5):
            self.assertFalse(self._tx(self._angle_cmd_msg(wheel + sign * angle, True)))
          self.assertEqual(wheel * self.DEG_TO_CAN, self.safety.get_desired_angle_last())
          self.assertTrue(self._tx(self._angle_cmd_msg(wheel + sign * MAX_ANGLE_STEP, True)))

    # nor may it drag the reference past the limit, when the wheel is there
    for sign in (-1, 1):
      self._start_steering(sign * (self.STEER_ANGLE_MAX - 1))
      self._reset_angle_measurement(sign * (self.STEER_ANGLE_MAX + 50))
      self.assertFalse(self._tx(self._angle_cmd_msg(sign * (self.STEER_ANGLE_MAX + 1), True)))
      self.assertEqual(sign * self.STEER_ANGLE_MAX * self.DEG_TO_CAN, self.safety.get_desired_angle_last())

  def test_starts_where_the_wheel_is(self):
    # whatever the last command was
    turned = min(50, self.STEER_ANGLE_MAX - MAX_ANGLE_STEP - 0.1)
    for wheel, sign, over in itertools.product((-turned, 0, turned), (-1, 1), (0, 0.1)):
      with self.subTest(wheel=wheel, sign=sign, over=over):
        self._start_steering()
        self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))  # the end of it
        start = wheel + sign * (MAX_ANGLE_STEP + over)
        self._reset_angle_measurement(wheel)
        self.safety.set_desired_angle_last(round(start * self.DEG_TO_CAN))
        self.assertEqual(not over, self._tx(self._angle_cmd_msg(start, True)))

    # a moving wheel has been at all of these in the last 60 ms
    angles = (-2.5, -1.5, -0.5, 0.5, 1.5, 2.5)
    for direction, start in itertools.product((1, -1), (-7.6, -7.5, 7.5, 7.6)):
      with self.subTest(direction=direction, start=start):
        self._start_steering()
        self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
        for angle in angles[::direction]:
          self.assertTrue(self._rx(self._angle_meas_msg(angle)))
        self.safety.set_desired_angle_last(round(start * self.DEG_TO_CAN))
        self.assertEqual(abs(start) <= 2.5 + MAX_ANGLE_STEP, self._tx(self._angle_cmd_msg(start, True)))

  def test_starts_only_with_a_fresh_wheel_angle(self):
    steer, idle = (self._angle_cmd_msg(0, steer) for steer in (True, False))
    now = 0

    def wheel_after(us):
      nonlocal now
      now += us
      self.safety.set_timer(now)
      self.assertTrue(self._rx(self._angle_meas_msg(0)))

    def everything_else_after(us):
      self.safety.set_timer(now + us)
      for msg in (self._speed_msg(0), self._driver_torque_msg(0), self._pedal_msg(), self._brake_switch_msg(False), self._cruise_state_msg(3),
                  self._lkas_hud_msg(1)):
        self.assertTrue(self._rx(msg))

    # The whole test stays below the number of messages that the shared checks allow in 250 ms, or they would refuse the rest.
    for silence, fresh in ((60000, True), (60001, False)):
      with self.subTest(silence=silence):
        self._reset_safety_hooks()
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(0)
        now = 1000000

        # not before the wheel has been seen six times: angle_meas starts with zeros
        self.safety.set_timer(now)
        self.assertFalse(self._tx(steer))
        for _ in range(common.MAX_SAMPLE_VALS - 1):
          wheel_after(10000)
        self.assertFalse(self._tx(steer))
        wheel_after(10000)
        self.assertTrue(self._tx(steer))

        # not with an old angle. That only counts for the start: for the rest there are the shared checks of all messages.
        everything_else_after(silence)
        self.assertTrue(self._tx(steer))
        self.assertTrue(self._tx(idle))
        self.assertEqual(fresh, self._tx(steer))

        # and after such a break the angles from before it don't count
        self.assertTrue(self._tx(idle))
        wheel_after(silence)
        for _ in range(common.MAX_SAMPLE_VALS - 2):
          wheel_after(10000)
        self.assertEqual(fresh, self._tx(steer))
        self.assertTrue(self._tx(idle))
        wheel_after(10000)
        self.assertTrue(self._tx(steer))

  def test_silence_ends_steering(self):
    # the car doesn't follow here. While openpilot steers, that is none of the panda's business
    for silence, should_tx in ((20000, True), (STEER_TIMEOUT_US, True), (STEER_TIMEOUT_US + 1, False), (60000000, False)):
      with self.subTest(silence=silence):
        self._start_steering()
        away = min(55, self.STEER_ANGLE_MAX)
        for angle in (*np.arange(0, away, MAX_ANGLE_STEP), away):
          self.assertTrue(self._tx(self._angle_cmd_msg(angle, True)))
        msg = self._angle_cmd_msg(away, True, increment_timer=False)
        self.safety.set_timer((self.__class__.cnt_angle_cmd - 1) * int(1e6 / self.LATERAL_FREQUENCY) + silence)
        self.assertEqual(should_tx, self._tx(msg))

  def test_wheel_turned_further_than_openpilot_may(self):
    # the driver can do that. The idle message stays at the limit then, and steering from there would pull the wheel back at once
    for sign in (-1, 1):
      limit = sign * self.STEER_ANGLE_MAX
      self._start_steering()
      for beyond, should_tx in ((200, False), (MAX_ANGLE_STEP + 0.1, False), (MAX_ANGLE_STEP, True)):
        with self.subTest(sign=sign, beyond=beyond):
          self._reset_angle_measurement(limit + sign * beyond)
          self.assertTrue(self._tx(self._angle_cmd_msg(limit, False)))
          self.assertFalse(self._tx(self._angle_cmd_msg(limit + sign * beyond, True)))
          for _ in range(3):
            self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(limit, True)))


class TestBydDolphinSmallAngleSafety(TestBydDolphinSafety):
  """The first tests on the road begin with a limit like this one."""
  STEER_ANGLE_MAX = 8


class TestBydDolphinLargeAngleSafety(TestBydDolphinSafety):
  STEER_ANGLE_MAX = 300


class TestBydDolphinAccOnCarBusSafety(TestBydDolphinSafety):
  """The same if the cruise messages come from the car, as on the Seal."""
  SAFETY_PARAM = DOLPHIN_PARAM | BydSafetyFlags.ACC_ON_CAR_BUS
  ACC_BUS = 0


@unittest.skipUnless(VALUES_KNOWN, "the Dolphin hasn't been measured yet")
class TestBydDolphinMeasuredSafety(TestBydDolphinSafety):
  """And once more with what is really in byd.h. What it should be comes from values.py."""
  SAFETY_PARAM = DOLPHIN_PARAM | (int(BydSafetyFlags.ACC_ON_CAR_BUS) if DOLPHIN.acc_bus == 0 else 0)
  ACC_BUS = DOLPHIN.acc_bus
  STEER_RATIO = DOLPHIN.steer_ratio
  TIRE_STIFFNESS_FACTOR = DOLPHIN.tire_stiffness_factor
  WHEELSPEED_TO_KPH = DOLPHIN.wheelspeed_to_kph
  STEER_ANGLE_MAX = DOLPHIN.steer_angle_max
  STEER_DRIVER_DISENGAGE = DOLPHIN.steer_driver_disengage

  def _set_constants(self):
    pass


class TestBydAtto3IgnoresDolphinFlags(unittest.TestCase):
  def test_acc_bus(self):
    safety = libsafety_py.libsafety
    param = SAFETY_PLATFORM_PARAMS["BYD_ATTO_3"].safety_param | BydSafetyFlags.LKS_ON | BydSafetyFlags.ACC_ON_CAR_BUS
    self.assertEqual(0, safety.set_safety_hooks(CarParams.SafetyModel.byd, param))
    self.assertFalse(safety.safety_a.setup.byd_acc_on_car_bus)
    self.assertFalse(safety.safety_a.setup.byd_dolphin)


if __name__ == "__main__":
  unittest.main()
