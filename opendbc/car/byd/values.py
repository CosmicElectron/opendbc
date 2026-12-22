import math
from dataclasses import astuple, dataclass, field, replace
from enum import IntFlag

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, structs
from opendbc.car.lateral import AngleSteeringLimitsVM, ISO_LATERAL_ACCEL
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries

Ecu = structs.CarParams.Ecu


# Add extra tolerance for average banked road since safety doesn't have the roll
AVERAGE_ROAD_ROLL = 0.06  # ~3.4 degrees, 6% superelevation. higher actual roll lowers lateral acceleration


class BydFlags(IntFlag):
  ANGLE_CONTROL = 1
  EPS_ACK = 2            # standby needs REQ=0 / ACTIVE_LOW=0 ack
  LKS_HUD_CONTROL = 4    # bus-2 camera LKS toggle + 0x316 HUD hold
  DOLPHIN = 8            # four wheel speeds in 0x1F0, engages with the car's cruise alone


class CarControllerParams:
  # Mirrored in safety/modes/byd.h; class-level for safety tests
  STEER_STEP = 2  # 50 Hz angle command

  # LKS_PREPARED=1 when EPS idle; MAIN_TORQUE saturates near hard angle stops
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    390,  # deg
    MAX_LATERAL_ACCEL=ISO_LATERAL_ACCEL + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL),  # ~3.6 m/s^2
    MAX_LATERAL_JERK=3.0 + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL),  # ~3.6 m/s^3
    MAX_ANGLE_RATE=5,  # deg/20ms frame
  )

  ACCEL_MIN = -3.5                    # m/s^2
  ACCEL_MAX = 2.0                     # m/s^2
  GAS_RESUME_HARD = -1.0              # m/s^2, faster step at or below this
  GAS_RESUME_STEP = 0.05              # m/s^2 per 50 Hz slot
  GAS_RESUME_STEP_HARD = 0.10

  # Column torque; EPS DRIVER_EPS_TORQUE is attenuated ~12x and unusable for override
  STEER_DRIVER_OVERRIDE = 22          # Nm soft override
  STEER_DRIVER_DISENGAGE = 100        # Nm hard disengage
  STEER_DRIVER_DISENGAGE_FRAMES = 5   # 100 ms, mirrored in byd.h
  WHEELSPEED_TO_KPH = 0.072           # 0.02 m/s/LSB, mirrored in byd.h

  def __init__(self, CP):
    self.ANGLE_LIMITS = replace(self.ANGLE_LIMITS, STEER_ANGLE_MAX=SAFETY_PLATFORM_PARAMS[CP.carFingerprint].steer_angle_max)

    self.LOW_SPEED_RATE_BP = [0., 2.78, 5.56, 8.33]   # 0, 10, 20, 30 kph
    self.LOW_SPEED_RATE_V = [2., 2., 3., 5.]          # deg/20ms frame
    self.LOW_SPEED_TAU_BP = [0., 2.78, 5.56, 8.33]    # 0, 10, 20, 30 kph
    self.LOW_SPEED_TAU_V = [0.3, 0.3, 0.15, 0.]       # s

    self.STEER_NOT_ACCEPTED_FRAMES = 10      # 200 ms of 50 Hz STEER_REQ
    self.EPB_DEBOUNCE_FRAMES = 8             # ~70 ms at 120 Hz

    self.STEER_WARM_UP_FRAMES = 2            # 50 Hz; REQ=0 before first REQ=1
    self.STEER_YIELD_HOLD_SLOTS = 25         # 50 Hz, 0.5 s after driver torque

    self.STOCK_AEB_ACCEL = -1.5              # m/s^2
    self.STANDSTILL_RESUME_CLEAR_SPEED = 2.0 # m/s; stock clears RESUME here

    if CP.flags & BydFlags.EPS_ACK:
      self.STEER_ACK_PERIOD = 10               # 50 Hz between ack pairs
      self.STEER_ACK_ATTEMPTS = 3
      self.STEER_ACK_RETRY_PERIOD = 50         # 50 Hz, 1 s slow retry

    if CP.flags & BydFlags.LKS_HUD_CONTROL:
      self.LKS_PULSE_TICKS = 1                 # LKAS_ON_BTN frames per pulse
      self.LKS_PULSE_PERIOD = 5                # fallback if no fresh 0x3B0
      self.LKS_CONFIRM_FRAMES = 40             # 400 ms before one retry
      self.LKS_LOCKOUT_FRAMES = 50             # 500 ms after bus-0 press
      self.LKS_HUD_QUIET_FRAMES = 200          # 2 s, matches BYD_OP_HUD_TIMEOUT_US
      self.LKS_CAM_DEBOUNCE_FRAMES = 20        # 200 ms; treat state 4 as on
      self.LKS_EPS_IDLE_FRAMES = 20            # 200 ms PREP=1 CRUISE=0 before restore
      self.LKS_RECOVER_FRAMES = 200            # 2 s; retry failed want-off
      self.LKS_OFF_ALERT_FRAMES = 300          # 100 Hz, 3 s after SET/RES with LKS off


class BydSafetyFlags(IntFlag):
  LKS_ON = 2
  LONG_CONTROL = 4
  ACC_ON_CAR_BUS = 8  # Dolphin only: 0x32D comes from the car instead of the camera


@dataclass
class BydCarDocs(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


@dataclass
class BydPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'byd_atto3',
    Bus.radar: 'byd_radar_fd',
  })

  def init(self):
    self.flags |= BydFlags.ANGLE_CONTROL


DOLPHIN_WHEELS = ("WHEELSPEED_FL", "WHEELSPEED_FR", "WHEELSPEED_BL", "WHEELSPEED_BR")

# Stands for a value that nobody has measured on this car yet.
# TODO(from-drive-log): replace every NOT_MEASURED below with a value from the first recorded drive.
NOT_MEASURED = math.nan


@dataclass(frozen=True)
class SafetyPlatformParams:
  # Mirrored in safety/modes/byd.h, selected by the safetyParam platform bit.
  # STEER_ANGLE_MAX is the EPS fault limit. ACCEL bounds feed byd_tx_hook.
  wheelbase: float
  steer_ratio: float
  steer_angle_max: float  # deg
  accel_min: float  # m/s^2
  accel_max: float  # m/s^2
  safety_param: int  # high-byte platform bit, BYD_PARAM_PLATFORM_*
  wheelspeed_to_kph: float
  acc_bus: float = 2  # where 0x32D arrives while the relay is open: 2 from the camera, 0 from the car
  steer_driver_override: float = CarControllerParams.STEER_DRIVER_OVERRIDE  # only the controller uses it
  steer_driver_disengage: float = CarControllerParams.STEER_DRIVER_DISENGAGE
  steer_set_me_ff: float = 0xFF  # byte 5 of the steering command, only the controller uses it

  @property
  def measured(self) -> bool:
    """Only a car whose values are all known may be controlled."""
    return not any(math.isnan(value) for value in astuple(self))


SAFETY_PLATFORM_PARAMS: dict[str, SafetyPlatformParams] = {
  "BYD_ATTO_3": SafetyPlatformParams(
    wheelbase=2.72,
    steer_ratio=17.5,
    steer_angle_max=390.,  # deg, EPS fault limit
    accel_min=-3.5,
    accel_max=2.0,
    safety_param=0x100,  # BYD_PARAM_PLATFORM_ATTO3, 1U << 8
    wheelspeed_to_kph=CarControllerParams.WHEELSPEED_TO_KPH,
  ),
  # WIP: while one value is missing here, the car stays in dashcam mode and the controller sends nothing.
  # The panda has its own copy in byd.h and refuses everything until that one is filled in too.
  "BYD_DOLPHIN": SafetyPlatformParams(
    wheelbase=2.70,
    steer_ratio=NOT_MEASURED,  # TODO(from-drive-log)
    steer_angle_max=NOT_MEASURED,  # TODO(from-drive-log): deg, begin with the largest angle its own camera asks for
    accel_min=0.,
    accel_max=0.,  # the car's own cruise control keeps the speed
    safety_param=0x200,  # BYD_PARAM_PLATFORM_DOLPHIN, 1U << 9
    wheelspeed_to_kph=NOT_MEASURED,  # TODO(from-drive-log)
    acc_bus=NOT_MEASURED,  # TODO(from-drive-log)
    # TODO(from-drive-log): the Atto 3's 22 and 100 are about 2.4 and 11 Nm, if the Dolphin's 0x1FC has the same unit
    steer_driver_override=NOT_MEASURED,
    steer_driver_disengage=NOT_MEASURED,
    # TODO(from-drive-log): 0x64 in the only public frames of a Dolphin. They also differ from create_steering_control
    # while nobody steers: STEER_REQ_ACTIVE_LOW is 0 and the rate limits stay at +/-300.
    steer_set_me_ff=NOT_MEASURED,
  ),
}


class CAR(Platforms):
  BYD_ATTO_3 = BydPlatformConfig(
    [BydCarDocs("BYD Atto 3 2022-25")],
    CarSpecs(wheelbase=2.72, steerRatio=17.5),
    flags=BydFlags.EPS_ACK | BydFlags.LKS_HUD_CONTROL,
  )
  # TODO(from-drive-log): there is no entry in fingerprints.py yet, so no car can be recognized as this one.
  BYD_DOLPHIN = BydPlatformConfig(
    [BydCarDocs("BYD Dolphin Premium 2025")],
    CarSpecs(wheelbase=SAFETY_PLATFORM_PARAMS["BYD_DOLPHIN"].wheelbase, steerRatio=SAFETY_PLATFORM_PARAMS["BYD_DOLPHIN"].steer_ratio),
    dbc_dict={Bus.pt: 'byd_dolphin'},  # TODO(from-drive-log): does it have radar tracks on bus 1?
    flags=BydFlags.DOLPHIN,  # TODO(from-drive-log): EPS_ACK as well, if 0x1FC shows the same standby as on the Atto 3
  )


# There is no matching by VIN: BYD uses the same model code (CE4CB) for the Atto 3, the Dolphin and the Yuan Up.
FW_QUERY_CONFIG = FwQueryConfig(
  requests=[
    # BYD rejects MANUFACTURER_SOFTWARE_VERSION (0xF188). F195 is 6 raw bytes.
    Request(
      [StdQueries.SUPPLIER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.SUPPLIER_SOFTWARE_VERSION_RESPONSE],
      bus=0,
    ),
  ],
  non_essential_ecus={Ecu.fwdCamera: [CAR.BYD_ATTO_3]},
  fw_version_regex=rb"[\x00-\xff]{6}",
)


DBC = CAR.create_dbc_map()
