#!/usr/bin/env python3
import unittest

from opendbc.safety.tests.common import make_msg
from opendbc.safety.tests.libsafety import libsafety_py


class TestDolphinRecordIgnition(unittest.TestCase):
  """On the recording branch, BYD's steering angle message counts as ignition on."""

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()

  def _ignition(self, msg) -> tuple[bool, bool]:
    self.safety.ignition_can_cnt = 1234
    self.safety.ignition_can_hook(msg)
    return self.safety.get_ignition_can(), self.safety.ignition_can_cnt == 0

  def test_steering_angle_is_ignition(self):
    self.assertFalse(self.safety.get_ignition_can())
    self.assertEqual((True, True), self._ignition(make_msg(0, 0x11F, 5)))

  def test_other_messages_are_ignored(self):
    for bus, addr, length in ((0, 0x11F, 8), (0, 0x11F, 4), (1, 0x11F, 5), (2, 0x11F, 5), (0, 0x11E, 5), (0, 0x120, 5), (0, 0x1E2, 8)):
      with self.subTest(bus=bus, addr=hex(addr), length=length):
        self.assertEqual((False, False), self._ignition(make_msg(bus, addr, length)))


if __name__ == "__main__":
  unittest.main()
