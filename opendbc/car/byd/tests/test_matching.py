#!/usr/bin/env python3
import unittest

from opendbc.car import structs
from opendbc.car.byd.fingerprints import FW_VERSIONS
from opendbc.car.byd.interface import CarInterface
from opendbc.car.byd.values import CAR
from opendbc.car.fw_versions import match_fw_to_car

FINGERPRINT = {0: {}, 1: {}, 2: {}}
UNKNOWN = b"\x9c\x01\x19\x01\x01\x01"  # right format, not in any list


def car_fw(units, version=None):
  """What these control units answer: a given version, or the first one listed for the Atto 3."""
  known = FW_VERSIONS[CAR.BYD_ATTO_3]
  return [structs.CarParams.CarFw(ecu=ecu, address=addr, subAddress=sub_addr or 0, brand="byd",
                                  fwVersion=version or known[ecu, addr, sub_addr][0]) for ecu, addr, sub_addr in units]


def get_params(fw, docs=False):
  return CarInterface.get_params(CAR.BYD_ATTO_3, FINGERPRINT, fw, False, False, docs)


class TestBydMatching(unittest.TestCase):
  """A BYD may only be controlled if its exact firmware is in the list."""

  def test_vin_is_not_enough(self):
    # model code CE4CB is an Atto 3 as well as a Dolphin, and the fourth VIN is a Dolphin's
    for vin in ("LGXCE4CB0S0000000", "LGXCF4CD0S0000000", "LGXXXXXX0S0000000", "LC0CE4CB0S0000000", "0" * 17):
      for fw in ([], car_fw(FW_VERSIONS[CAR.BYD_ATTO_3], UNKNOWN)):
        with self.subTest(vin=vin, fw=len(fw)):
          self.assertEqual(set(), match_fw_to_car(fw, vin)[1])

  def test_shared_control_units_are_not_enough(self):
    # another model with two units of the Atto 3: the shared code calls it an Atto 3, so it must not be controlled
    units = list(FW_VERSIONS[CAR.BYD_ATTO_3])
    fuzzy = 0
    for i, first in enumerate(units):
      for second in units[i + 1:]:
        fw = car_fw([first, second]) + car_fw([u for u in units if u not in (first, second)], UNKNOWN)
        exact, matches = match_fw_to_car(fw, "LGXCE4CB0S0000000")
        with self.subTest(first=first, second=second):
          self.assertTrue(not matches or not exact)
          self.assertTrue(get_params(fw).dashcamOnly)
        fuzzy += bool(matches)
    self.assertGreater(fuzzy, 0)

  def test_exact_firmware(self):
    fw = car_fw(FW_VERSIONS[CAR.BYD_ATTO_3])
    self.assertEqual((True, {CAR.BYD_ATTO_3}), match_fw_to_car(fw, "0" * 17))
    self.assertFalse(get_params(fw).dashcamOnly)

  def test_every_unit_has_to_answer(self):
    # the shared code lets an Atto 3 pass without its camera, and any car without its airbag unit
    units = list(FW_VERSIONS[CAR.BYD_ATTO_3])
    for unit in units:
      with self.subTest(unit=unit):
        self.assertTrue(get_params(car_fw([u for u in units if u != unit])).dashcamOnly)

  def test_every_answer_has_to_be_listed(self):
    units = list(FW_VERSIONS[CAR.BYD_ATTO_3])
    another = [(units[0][0], 0x799, None)]  # a unit that the Atto 3 doesn't have
    for fw in (car_fw(another, UNKNOWN), *(car_fw([unit], UNKNOWN) for unit in units)):
      with self.subTest(address=hex(fw[0].address)):
        self.assertTrue(get_params(car_fw(units) + fw).dashcamOnly)
        # other brands' queries, and those that are only logged, don't count
        for other in (dict(brand="toyota"), dict(brand="byd", logging=True)):
          for unit in fw:
            for name, value in other.items():
              setattr(unit, name, value)
          self.assertFalse(get_params(car_fw(units) + fw).dashcamOnly)

  def test_every_listed_version(self):
    listed = FW_VERSIONS[CAR.BYD_ATTO_3]
    for unit, versions in listed.items():
      for version in versions:
        fw = car_fw([u for u in listed if u != unit]) + car_fw([unit], version)
        self.assertFalse(get_params(fw).dashcamOnly)

  def test_forced_fingerprint(self):
    # FINGERPRINT=BYD_ATTO_3 skips the firmware queries
    self.assertTrue(get_params([]).dashcamOnly)

  def test_docs(self):
    self.assertFalse(get_params([], docs=True).dashcamOnly)


if __name__ == "__main__":
  unittest.main()
