"""Read-only diagnostics for the dolphin-record branch.

Finds out which ECUs answer and which firmware they run, so the first recorded drive holds what a port needs.
Only two services are used, both in the ECU's default session: TesterPresent (0x3E) and ReadDataByIdentifier (0x22).
No session changes, security access, writes, resets or routines.
"""
import struct

from opendbc.car import uds
from opendbc.car.can_definitions import CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.ecu_addrs import get_ecu_addrs
from opendbc.car.fw_query_definitions import EcuAddrBusType
from opendbc.car.isotp_parallel_query import IsoTpParallelQuery
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu
DID = uds.DATA_IDENTIFIER_TYPE

RX_OFFSET = 0x8

# These answered on an Atto 3 (commaai/opendbc#3677 and #3880), always ask them even if the scan misses one
KNOWN_ECUS = {
  0x704: Ecu.fwdCamera,
  0x782: Ecu.abs,
  0x783: Ecu.eps,
  0x7b3: Ecu.hvac,
  0x7e0: Ecu.engine,
  0x7e7: Ecu.unknown,  # battery management
  0x7f1: Ecu.srs,
  0x7f2: Ecu.fwdRadar,
}

# Requests are on 0x7X0-0x7X7 and replies 8 above, so never send on an address an ECU could be replying on
SCAN_ADDRS = [addr for addr in range(0x700, 0x800) if addr & 0xF < RX_OFFSET]

# The ECU serial number (0xF18C) is left out on purpose, it identifies the owner's car and is no use for a port
RECORD_DIDS = [
  DID.SYSTEM_SUPPLIER_ECU_SOFTWARE_VERSION_NUMBER,  # 0xF195, used to fingerprint the Atto 3 in #3880
  DID.SYSTEM_SUPPLIER_ECU_SOFTWARE_NUMBER,          # 0xF194, answered in #3677
  DID.SYSTEM_SUPPLIER_ECU_HARDWARE_VERSION_NUMBER,
  DID.SYSTEM_SUPPLIER_ECU_HARDWARE_NUMBER,
  DID.SYSTEM_SUPPLIER_IDENTIFIER,
  DID.VEHICLE_MANUFACTURER_ECU_HARDWARE_NUMBER,
  DID.VEHICLE_MANUFACTURER_ECU_SOFTWARE_VERSION_NUMBER,
  DID.VEHICLE_MANUFACTURER_ECU_SOFTWARE_NUMBER,
  DID.VEHICLE_MANUFACTURER_SPARE_PART_NUMBER,
  DID.APPLICATION_SOFTWARE_IDENTIFICATION,
  DID.BOOT_SOFTWARE_IDENTIFICATION,
  DID.SYSTEM_NAME_OR_ENGINE_TYPE,
]


def scan_ecus(can_recv: CanRecvCallable, can_send: CanSendCallable, bus: int, timeout: float = 1.) -> set[EcuAddrBusType]:
  """Returns the (response address, sub-address, bus) of every ECU that answers TesterPresent"""
  queries: set[EcuAddrBusType] = {(addr, None, bus) for addr in SCAN_ADDRS}
  responses: set[EcuAddrBusType] = {(addr + RX_OFFSET, None, bus) for addr in SCAN_ADDRS}
  return get_ecu_addrs(can_recv, can_send, queries, responses, timeout=timeout)


def read_fw(can_recv: CanRecvCallable, can_send: CanSendCallable, bus: int, addrs: list[int], timeout: float = 0.15) -> list[CarParams.CarFw]:
  car_fw = []
  for did in RECORD_DIDS:
    request = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + struct.pack("!H", did)
    response = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + struct.pack("!H", did)
    try:
      query = IsoTpParallelQuery(can_send, can_recv, bus, addrs, [request], [response], RX_OFFSET, response_pending_timeout=1.)
      for (addr, _), version in query.get_data(timeout, total_timeout=3.).items():
        car_fw.append(CarParams.CarFw(
          ecu=KNOWN_ECUS.get(addr, Ecu.unknown),
          fwVersion=version,
          address=addr,
          responseAddress=addr + RX_OFFSET,
          request=[request],
          brand="byd",
          bus=bus,
          logging=True,  # recorded only, fingerprinting ignores these
        ))
    except Exception:
      carlog.exception(f"BYD FW query exception: {did=:#x}")
  return car_fw


def get_byd_diagnostics(can_recv: CanRecvCallable, can_send: CanSendCallable) -> tuple[set[EcuAddrBusType], list[CarParams.CarFw]]:
  ecu_rx_addrs: set[EcuAddrBusType] = set()
  car_fw: list[CarParams.CarFw] = []

  # ECUs answered on the camera's bus (0) on the Atto 3, only try the other pair (1) if nothing does here
  for bus in (0, 1):
    ecu_rx_addrs = scan_ecus(can_recv, can_send, bus)
    addrs = sorted({addr - RX_OFFSET for addr, _, _ in ecu_rx_addrs} | set(KNOWN_ECUS))
    car_fw = read_fw(can_recv, can_send, bus, addrs)
    if ecu_rx_addrs or car_fw:
      break

  carlog.warning(f"BYD diagnostics: {len(ecu_rx_addrs)} ECUs answered, {len(car_fw)} versions read")
  return ecu_rx_addrs, car_fw
