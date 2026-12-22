import unittest
from unittest.mock import patch

from opendbc.car import uds
from opendbc.car.byd import record
from opendbc.car.byd.values import CAR
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.fw_versions import build_fw_dict, match_fw_to_car
from opendbc.car.mock.values import CAR as MOCK
from opendbc.car.structs import CarParams
from opendbc.car.vin import get_vin

F195 = bytes.fromhex("22f195")

# What an Atto 3 answered to 0xF195, from the public route in commaai/opendbc#3880
ATTO_3_FW = {
  0x704: b'\x9c\xad\x19\x06\x04\x00',
  0x782: b'\x9cP\x17\x0c\x1b\x01',
  0x783: b'\x9cI\x17\x06\x1e\x00',
  0x7e0: b'uS\x18\x04\x14#',
  0x7f1: b'\x9cE\x18\x01\x1a\x01',
  0x7f2: b'\x9c\xa4\x16\x02\x19\x01',
}

# WMI + model descriptor + check digit + model year + plant + a made up serial number
ATTO_3_VIN = "LGXCE4CB7S0000000"
OTHER_BYD_VIN = "LC0CE4CB7S0000000"

# Services that only read. Anything else (session control 0x10, reset 0x11, security 0x27, write 0x2E, routine 0x31, ...) must never be sent.
READ_ONLY_SERVICES = {
  uds.SERVICE_TYPE.TESTER_PRESENT,
  uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER,
  0x09,  # OBD vehicle information (VIN)
  0x1A,  # KWP ReadEcuIdentification, GM VIN
  0x21,  # KWP ReadDataByLocalIdentifier, Nissan VIN
}


class FakeByd:
  """A car that broadcasts messages and answers UDS reads on one bus"""

  def __init__(self, vin=ATTO_3_VIN, dids=None, bus=0, pending=()):
    self.dids = {addr: {F195: fw} for addr, fw in (ATTO_3_FW if dids is None else dids).items()}
    if vin is not None:
      self.dids.setdefault(0x7e0, {})[b"\x22\xf1\x90"] = vin.encode()
    self.bus = bus
    self.pending = set(pending)
    self.sent: list[CanData] = []
    self.rx: list[CanData] = []
    self.partial: dict[int, bytes] = {}

  def reply(self, addr: int, dat: bytes):
    self.rx.append(CanData(addr + 8, dat.ljust(8, b"\x00"), self.bus))

  def respond(self, addr: int, request: bytes):
    if request[0] == uds.SERVICE_TYPE.TESTER_PRESENT:
      self.reply(addr, b"\x02\x7e\x00")
    elif addr in self.pending:
      self.reply(addr, bytes([0x03, 0x7f, request[0], 0x78]))
    elif request in self.dids[addr]:
      dat = bytes([request[0] + 0x40]) + request[1:] + self.dids[addr][request]
      if len(dat) <= 7:
        self.reply(addr, bytes([len(dat)]) + dat)
      else:
        self.partial[addr] = dat[6:]
        self.reply(addr, bytes([0x10 | len(dat) >> 8, len(dat) & 0xff]) + dat[:6])
    else:
      self.reply(addr, bytes([0x03, 0x7f, request[0], 0x31]))  # request out of range

  def can_send(self, msgs: list[CanData]):
    self.sent += msgs
    for addr, dat, bus in msgs:
      if bus != self.bus:
        continue
      if dat[0] >> 4 == 0:  # single frame
        targets = list(self.dids) if addr == 0x7df else [addr] if addr in self.dids else []
        for target in targets:
          self.respond(target, dat[1:1 + dat[0]])
      elif dat[0] >> 4 == 3 and addr in self.partial:  # flow control
        rest = self.partial.pop(addr)
        for i in range(0, len(rest), 7):
          self.reply(addr, bytes([0x20 | (i // 7 + 1) & 0xf]) + rest[i:i + 7])

  def can_recv(self, wait_for_one: bool = False) -> list[list[CanData]]:
    rx, self.rx = self.rx, []
    # the steering command, eps state and wheel speeds, seen on both sides of the closed relay
    traffic = [CanData(addr, b"\x00" * 8, bus) for addr in (0x1e2, 0x1fc, 0x1f0) for bus in (0, 2)]
    return [traffic + rx]


class TestDolphinRecord(unittest.TestCase):
  def get_car(self, car: FakeByd, **kwargs):
    # everything answers instantly, so don't wait long for ECUs that never will
    with patch.object(record.scan_ecus, "__defaults__", (0.02,)), patch.object(record.read_fw, "__defaults__", (0.01,)), \
         patch.object(get_vin, "__defaults__", (0.01, 2)):
      return get_car(car.can_recv, car.can_send, lambda obd: None, alpha_long_allowed=True, is_release=False, **kwargs)

  def assert_records_only(self, CP):
    assert CP.carFingerprint == MOCK.MOCK
    assert CP.brand == "mock"
    assert CP.dashcamOnly
    assert not CP.openpilotLongitudinalControl

  def assert_only_reads(self, car: FakeByd):
    assert len(car.sent)
    for addr, dat, _ in car.sent:
      # GM camera VIN request is the only one outside the diagnostic range. No BYD uses 0x24b.
      assert 0x700 <= addr <= 0x7ff or addr == 0x24b or addr >= 0x18da0000, hex(addr)
      assert len(dat) == 8
      frame_type = dat[0] >> 4
      assert frame_type in (uds.ISOTP_FRAME_TYPE.SINGLE, uds.ISOTP_FRAME_TYPE.FLOW), dat.hex()
      if frame_type == uds.ISOTP_FRAME_TYPE.SINGLE:
        assert dat[1] in READ_ONLY_SERVICES, f"{addr=:#x} {dat.hex()}"

  def test_atto_3_is_only_recorded(self):
    # the car most likely to be confused with a Dolphin: same firmware and VIN as an Atto 3
    car = FakeByd()
    CP = self.get_car(car).CP
    self.assert_records_only(CP)
    self.assert_only_reads(car)
    assert CP.carVin == ATTO_3_VIN

  def test_all_firmware_recorded(self):
    # includes an ECU nobody has listed yet, and several answers from one ECU
    car = FakeByd(vin=OTHER_BYD_VIN, dids=ATTO_3_FW | {0x745: b'new ecu version'})
    car.dids[0x783][bytes.fromhex("22f187")] = b"part number"
    CP = self.get_car(car).CP
    self.assert_records_only(CP)
    assert CP.carVin == OTHER_BYD_VIN

    recorded = {(fw.address, bytes(fw.request[0])): fw.fwVersion for fw in CP.carFw}
    expected = {(addr, F195): fw for addr, fw in ATTO_3_FW.items()} | {(0x745, F195): b'new ecu version', (0x783, b"\x22\xf1\x87"): b"part number"}
    assert recorded == expected
    assert all(fw.brand == "byd" and fw.logging and fw.bus == 0 and fw.responseAddress == fw.address + 8 for fw in CP.carFw)

  def test_firmware_is_never_used_to_match(self):
    CP = self.get_car(FakeByd()).CP
    assert build_fw_dict(CP.carFw) == {}
    for vin in (ATTO_3_VIN, OTHER_BYD_VIN):
      assert match_fw_to_car(CP.carFw, vin, log=False) == (True, set())

  def test_driveable_matches_are_ignored(self):
    # even if fingerprinting identified a supported car, this branch must not control it
    driveable = [c for c in interfaces if c not in (MOCK.MOCK, CAR.BYD_ATTO_3)][::25] + [CAR.BYD_ATTO_3]
    for candidate in driveable:
      with self.subTest(candidate=candidate):
        result = (candidate, {i: {} for i in range(8)}, ATTO_3_VIN, [], CarParams.FingerprintSource.fw, True)
        with patch("opendbc.car.car_helpers.fingerprint", return_value=result):
          self.assert_records_only(self.get_car(FakeByd()).CP)
      with self.subTest(candidate=candidate, source="env"), patch.dict("os.environ", {"FINGERPRINT": str(candidate), "SKIP_FW_QUERY": "1"}):
        self.assert_records_only(self.get_car(FakeByd()).CP)

  def test_cached_params_are_not_trusted(self):
    cached = CarParams(brand="byd", carFingerprint=CAR.BYD_ATTO_3, carVin=ATTO_3_VIN, carFw=[CarParams.CarFw(address=0x7e0, brand="byd")])
    self.assert_records_only(self.get_car(FakeByd(), cached_params=cached).CP)

  def test_silent_car(self):
    # nothing answers on either bus. still has to start, and still only sends reads
    car = FakeByd(vin=None, dids={})
    CP = self.get_car(car).CP
    self.assert_records_only(CP)
    self.assert_only_reads(car)
    assert len(CP.carFw) == 0
    assert {bus for addr, _, bus in car.sent if addr == 0x704} == {0, 1}

  def test_second_bus_only_used_as_fallback(self):
    car = FakeByd()
    record.get_byd_diagnostics(car.can_recv, car.can_send)
    assert {bus for _, _, bus in car.sent} == {0}

    car = FakeByd(bus=1)
    _, car_fw = record.get_byd_diagnostics(car.can_recv, car.can_send)
    assert {fw.address: fw.fwVersion for fw in car_fw} == ATTO_3_FW
    assert all(fw.bus == 1 for fw in car_fw)

  def test_ecu_that_never_finishes(self):
    # an ECU that keeps answering "response pending" must not hold up the others for long
    car = FakeByd(pending=(0x783,))
    with patch.object(record, "RECORD_DIDS", record.RECORD_DIDS[:1]):
      car_fw = record.read_fw(car.can_recv, car.can_send, 0, sorted(ATTO_3_FW), timeout=0.01)
    assert {fw.address for fw in car_fw} == set(ATTO_3_FW) - {0x783}

  def test_scan_addresses(self):
    assert set(record.KNOWN_ECUS) <= set(record.SCAN_ADDRS)
    assert not set(record.SCAN_ADDRS) & {addr + record.RX_OFFSET for addr in record.SCAN_ADDRS}
    assert not set(record.SCAN_ADDRS) & set(uds.FUNCTIONAL_ADDRS)


if __name__ == "__main__":
  unittest.main()
