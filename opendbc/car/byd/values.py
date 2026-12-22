import math
from dataclasses import asdict, dataclass, field, replace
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
  DOLPHIN = 16           # four wheel speeds in 0x1F0, engages with the car's cruise alone. 8 is taken in sunnypilot's port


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


def known_or(value: float, placeholder: float) -> float:
  return placeholder if math.isnan(value) else value


@dataclass(frozen=True)
class SafetyPlatformParams:
  # Mirrored in safety/modes/byd.h, selected by the safetyParam platform bit.
  # Nothing has a default: a line that gets lost must not become another car's value.
  wheelbase: float
  steer_ratio: float
  tire_stiffness_factor: float
  steer_angle_max: float  # deg. The Atto 3's EPS faults beyond it, for the Dolphin it is as far as openpilot may turn.
  accel_min: float  # m/s^2
  accel_max: float  # m/s^2
  safety_param: int  # high-byte platform bit, BYD_PARAM_PLATFORM_*
  wheelspeed_to_kph: float
  acc_bus: float  # where 0x32D arrives while the relay is open: 2 from the camera, 0 from the car
  steer_driver_override: float  # DRIVER_TORQUE where openpilot lets go of the wheel, only the controller uses it
  steer_driver_disengage: float  # DRIVER_TORQUE where openpilot turns off
  steer_set_me_ff: float  # byte 5 of the steering command, only the controller uses it
  unconfirmed: tuple[str, ...]  # what else has to be looked at first

  @property
  def missing(self) -> list[str]:
    """What is still unknown about this car."""
    values = asdict(self)
    unconfirmed = values.pop("unconfirmed")
    return [name for name, value in values.items() if math.isnan(value)] + list(unconfirmed)

  @property
  def measured(self) -> bool:
    """Only a car about which everything is known may be controlled."""
    return not self.missing


# TODO(from-drive-log): what the Dolphin takes over from the Atto 3 without anybody having looked. Delete a line once the
# drive shows the same, or change the code first. openpilot doesn't control the car while one is left.
DOLPHIN_UNCONFIRMED = (
  # With a wrong sign openpilot steers the wrong way, and the panda can't tell.
  "0x11F STEER_ANGLE_2 grows to the left, and STEER_ANGLE in the camera's 0x1E2 has the same sign",
  # create_steering_control: 1 and 0 as on the Atto 3. The only public frames of a Dolphin have 0 and +/-300.
  "0x1E2 while nobody steers: STEER_REQ_ACTIVE_LOW and the two rate limits",
  "0x1E2 while the camera steers: the same bits, and rate limits of up to +/-299",
  # The controller only notices by this that the car doesn't take its commands. EPS_ACK is for the Atto 3's standby.
  "0x1FC LKS_PREPARED is 0 exactly while the EPS follows, and whether there is a standby",
  "0x342 BRAKE_PEDAL and 0x242 BRAKE_PRESSED are 0 while the foot is off, also when the car brakes by itself",
  "0x32D ACC_STATE is 3 or 5 exactly while the cruise is active (another port reads the Seal's from byte 5)",
  "0x32E and 0x32F come from the same side of the harness as 0x32D",
  "0x3B0 ACC_ON_BTN switches the cruise off, and the message looks the same while nothing is pressed",
  "0x316 LKAS_STATE, LKS_MODE and STEER_TAKEOVER show the same in the instrument cluster",
  "gear, doors, driver's belt and parking brake: each one keeps openpilot from engaging, or wrongly doesn't",
  "every message that carstate.py reads arrives, with the length, rate, checksum and counter that byd.h expects",
  # Its 0x1E2 passes again 0.2 s after openpilot's last one. The Atto 3's camera is switched off by button meanwhile.
  "what the car's own lane keeping does when openpilot starts, and right after the driver has switched it off",
  # The Seal's camera ends cruise, lane keeping and AEB if 0x1FC doesn't follow the camera's own commands.
  "whether the camera needs a changed copy of 0x1FC while openpilot steers",
  # dolphin-record also goes by 0x11F, safety/ignition.h only by 0x055. The Seal doesn't have that message.
  "the device notices that the car is on: by the harness's wire, or by 0x055, whose byte 4 is 0x82 then",
  # interface.py has the Atto 3's. openpilot begins with it, then it measures the delay by itself.
  "steerActuatorDelay: how much later the wheel follows a command",
)


SAFETY_PLATFORM_PARAMS: dict[str, SafetyPlatformParams] = {
  "BYD_ATTO_3": SafetyPlatformParams(
    wheelbase=2.72,
    steer_ratio=17.5,
    tire_stiffness_factor=1.,
    steer_angle_max=390.,  # deg, EPS fault limit
    accel_min=-3.5,
    accel_max=2.0,
    safety_param=0x100,  # BYD_PARAM_PLATFORM_ATTO3, 1U << 8
    wheelspeed_to_kph=CarControllerParams.WHEELSPEED_TO_KPH,
    acc_bus=2,
    steer_driver_override=CarControllerParams.STEER_DRIVER_OVERRIDE,
    steer_driver_disengage=CarControllerParams.STEER_DRIVER_DISENGAGE,
    steer_set_me_ff=0xFF,
    unconfirmed=(),
  ),
  # WIP: while something is missing here, the car stays in dashcam mode and the controller sends nothing.
  # The panda has its own copy in byd.h and refuses everything until that one is filled in too.
  "BYD_DOLPHIN": SafetyPlatformParams(
    wheelbase=2.70,  # of the 2025 Premium. Its kerb weight of 1658 kg isn't needed: opendbc takes the tyre stiffness per kg.
    # TODO(from-drive-log): these two belong together, take both from the same line of the report
    steer_ratio=NOT_MEASURED,
    tire_stiffness_factor=NOT_MEASURED,
    # TODO(from-drive-log): begin with the largest angle its own camera asks for. openpilot doesn't start to steer while
    # the wheel is turned further than this.
    steer_angle_max=NOT_MEASURED,
    accel_min=0.,
    accel_max=0.,  # the car's own cruise control keeps the speed
    safety_param=0x200,  # BYD_PARAM_PLATFORM_DOLPHIN, 1U << 9
    wheelspeed_to_kph=NOT_MEASURED,  # TODO(from-drive-log)
    acc_bus=NOT_MEASURED,  # TODO(from-drive-log)
    # TODO(from-drive-log): in the unit of the DBC, which isn't Nm in spite of its name. The Atto 3's 22 and 100 are
    # about 2.4 and 11 Nm, if the Dolphin's 0x1FC has the same scale.
    steer_driver_override=NOT_MEASURED,
    steer_driver_disengage=NOT_MEASURED,
    steer_set_me_ff=NOT_MEASURED,  # TODO(from-drive-log): 0x64 in the only public frames of a Dolphin
    unconfirmed=DOLPHIN_UNCONFIRMED,
  ),
}
DOLPHIN = SAFETY_PLATFORM_PARAMS["BYD_DOLPHIN"]


class CAR(Platforms):
  BYD_ATTO_3 = BydPlatformConfig(
    [BydCarDocs("BYD Atto 3 2022-25")],
    CarSpecs(wheelbase=2.72, steerRatio=17.5),
    flags=BydFlags.EPS_ACK | BydFlags.LKS_HUD_CONTROL,
  )
  # TODO(from-drive-log): there is no entry in fingerprints.py yet, so no car can be recognized as this one. Enter every
  # control unit that answered in the first drive, not only some of them: see has_exact_firmware. The branch for that drive,
  # dolphin-record, asks at all addresses from 0x700 to 0x7F7. This one only asks at those that are entered.
  # The CAN fingerprint stays out: the messages of related BYDs are too much alike, and updates over the air change them.
  BYD_DOLPHIN = BydPlatformConfig(
    [BydCarDocs("BYD Dolphin Premium 2025")],
    # The placeholders are those of a car that opendbc doesn't know (mock/values.py). openpilot calculates with them even
    # in dashcam mode, and NaN would spread to its screen.
    CarSpecs(wheelbase=DOLPHIN.wheelbase, steerRatio=known_or(DOLPHIN.steer_ratio, 13.),
             tireStiffnessFactor=known_or(DOLPHIN.tire_stiffness_factor, 1.)),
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
