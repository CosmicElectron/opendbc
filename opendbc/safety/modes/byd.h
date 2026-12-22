#ifndef SAFETY_MODES_BYD_H
#define SAFETY_MODES_BYD_H

#include "opendbc/safety/declarations.h"

// Hard override thresholds, mirrored in carstate.py: 100.0 Nm of column torque for 100 ms
#define BYD_DRIVER_TORQUE_DISENGAGE 1000
#define BYD_DRIVER_TORQUE_FRAMES 5
#define BYD_WHEELSPEED_TO_KPH 0.072f  // 0.02 m/s/LSB, mirrored in values.py
#define BYD_CAM_ACC_CMD_HIST 3U
// Platform bit (high byte). Sync with SAFETY_PLATFORM_PARAMS in car/byd/values.py.
#define BYD_PARAM_PLATFORM_ATTO3 0x0100U
#define BYD_PARAM_PLATFORM_DOLPHIN 0x0200U

// WIP Dolphin. TODO(from-drive-log): 0 stands for a value that nobody has measured on this car yet. The panda refuses
// every message until all of them are filled in. Begin with values.py: test_same_as_in_python then says what belongs here.
#define BYD_DOLPHIN_STEER_RATIO 0.0f        // steer_ratio
#define BYD_DOLPHIN_SLIP_FACTOR 0.0f        // calc_slip_factor(VM), from the wheelbase and tire_stiffness_factor
#define BYD_DOLPHIN_WHEELSPEED_TO_KPH 0.0f  // wheelspeed_to_kph
#define BYD_DOLPHIN_MAX_ANGLE 0             // steer_angle_max * 10
#define BYD_DOLPHIN_MAX_DRIVER_TORQUE 0     // steer_driver_disengage * 10

// 5 deg per message, mirrored in values.py as MAX_ANGLE_RATE. How many messages may come is up to the shared check,
// so what a burst of them can reach is limited by BYD_DOLPHIN_MAX_ANGLE.
#define BYD_DOLPHIN_MAX_ANGLE_STEP 50
#define BYD_DOLPHIN_ANGLE_TIMEOUT_US 60000U  // of 0x11F, which comes every 10 ms

#define BYD_OP_STEER_TIMEOUT_US 200000U
#define BYD_OP_HUD_TIMEOUT_US 2000000U
#define BYD_OP_HUD_CEILING_US 2700000U

static bool byd_dolphin_measured(const SafetySetup *setup) {
  return (setup->byd_steer_params->steer_ratio > 0.0f) && (setup->byd_steer_params->slip_factor < 0.0f) &&
         (setup->byd_wheelspeed_to_kph > 0.0f) && (setup->byd_steer_limits->max_angle != 0) && (setup->byd_max_driver_torque != 0);
}

// Stock LKS reclaims EPS after OP stops sending 0x1E2 (including STEER_REQ=0).
static bool byd_stock_lat_allowed(void) {
  return !safety.byd_op_steer_sent || (safety_get_ts_elapsed(safety_ts, safety.byd_op_steer_ts) > BYD_OP_STEER_TIMEOUT_US);
}

static bool byd_cam_hud_ok(void) {
  return (safety.byd_cam_lkas_state == 1U) || (safety.byd_cam_lkas_state == 2U);
}

// Block camera 0x316 for 2s after OP 0x1E2/0x316, then until cam LKAS_STATE is
// 1/2 or the 2.7s ceiling.
static bool byd_stock_hud_allowed(void) {
  bool allowed = false;
  const uint32_t age_steer = safety.byd_op_steer_sent ? safety_get_ts_elapsed(safety_ts, safety.byd_op_steer_ts) : 0xFFFFFFFFU;
  const uint32_t age_hud = safety.byd_op_hud_sent ? safety_get_ts_elapsed(safety_ts, safety.byd_op_hud_ts) : 0xFFFFFFFFU;
  const uint32_t since_op = (age_steer < age_hud) ? age_steer : age_hud;

  if (since_op == 0xFFFFFFFFU) {
    allowed = true;
  } else if (since_op < BYD_OP_HUD_TIMEOUT_US) {
    allowed = false;
  } else if (byd_cam_hud_ok()) {
    allowed = true;
  } else {
    allowed = since_op >= BYD_OP_HUD_CEILING_US;
  }
  return allowed;
}

// SET/RES/DEC/INC/ACC_ON. LKAS_ON_BTN omitted so bus 2 may still pulse it.
static uint8_t byd_button_mask(const CANPacket_t *msg) {
  uint8_t mask = 0;
  if (GET_BIT(msg, 3U)) { mask |= 0x01U; }   // SET
  if (GET_BIT(msg, 4U)) { mask |= 0x02U; }   // RES
  if (GET_BIT(msg, 15U)) { mask |= 0x04U; }  // DEC
  if (GET_BIT(msg, 16U)) { mask |= 0x08U; }  // INC
  if (GET_BIT(msg, 19U)) { mask |= 0x10U; }  // ACC_ON
  return mask;
}

static void byd_cam_acc_cmd_push(const CANPacket_t *msg) {
  for (int i = 0; i < 6; i++) {
    safety.byd_cam_acc_cmd[safety.byd_cam_acc_cmd_idx][i] = msg->data[i];
  }
  safety.byd_cam_acc_cmd_idx = (safety.byd_cam_acc_cmd_idx + 1U) % BYD_CAM_ACC_CMD_HIST;
  if (safety.byd_cam_acc_cmd_count < BYD_CAM_ACC_CMD_HIST) {
    safety.byd_cam_acc_cmd_count += 1U;
  }
}

static bool byd_cam_acc_cmd_match(const CANPacket_t *msg) {
  bool matched = false;
  for (uint8_t h = 0U; h < safety.byd_cam_acc_cmd_count; h++) {
    bool same = true;
    for (int i = 0; i < 6; i++) {
      same = same && (msg->data[i] == safety.byd_cam_acc_cmd[h][i]);
    }
    matched = matched || same;
  }
  return matched;
}

static uint8_t byd_get_counter(const CANPacket_t *msg) {
  uint8_t counter;
  if (msg->addr == 0x11FU) {
    counter = msg->data[4] & 0xFU;
  } else if ((msg->addr == 0x32DU) || (msg->addr == 0x32EU)) {
    counter = msg->data[6] & 0xFU;
  } else {
    counter = msg->data[6] >> 4;
  }
  return counter;
}

static uint32_t byd_get_checksum(const CANPacket_t *msg) {
  int len = GET_LEN(msg);
  uint32_t checksum = msg->data[len - 1];
  if (msg->addr == 0x11FU) {
    checksum >>= 4;
  }
  return checksum;
}

static uint32_t byd_compute_checksum(const CANPacket_t *msg) {
  uint32_t ret;
  if (msg->addr == 0x11FU) {
    // The steering angle has a 4-bit checksum: all nibbles of the message XORed together give 0.
    const uint8_t xor = msg->data[0] ^ msg->data[1] ^ msg->data[2] ^ msg->data[3] ^ (msg->data[4] & 0xFU);
    ret = ((uint32_t)xor >> 4) ^ ((uint32_t)xor & 0xFU);
  } else {
    uint8_t checksum = 0;
    int len = GET_LEN(msg);
    for (int i = 0; i < (len - 1); i++) {
      checksum += msg->data[i];
    }
    ret = 0xFFU - (uint32_t)checksum;
  }
  return ret;
}

static void byd_rx_hook(const CANPacket_t *msg) {
  // Steering angle: 0.1 deg/LSB, signed
  if (msg_matches(msg, 0x11FU, 0U)) {
    int angle_meas_new = to_signed(GET_BYTES_LE(msg, 0, 2), 16);  // STEER_ANGLE_2
    update_sample(&safety.angle_meas, angle_meas_new);

    if (safety_get_ts_elapsed(safety_ts, safety.byd_angle_ts) > BYD_DOLPHIN_ANGLE_TIMEOUT_US) {
      safety.byd_angle_frames = 0U;
    }
    safety.byd_angle_frames += 1U;
    safety.byd_angle_ts = safety_ts;
  }

  // Column torque 0.1 Nm/LSB; 0x11F EPS torque is too attenuated for override.
  if (msg_matches(msg, 0x1FCU, 0U)) {
    // DRIVER_TORQUE is 12-bit: data[0] high nibble + data[1]
    const uint32_t torque_u = (((uint32_t)msg->data[1] << 4) | ((uint32_t)msg->data[0] >> 4)) & 0xFFFU;
    const int driver_torque = to_signed(torque_u, 12);

    if (safety_max_limit_check(driver_torque, safety_setup.byd_max_driver_torque, -safety_setup.byd_max_driver_torque)) {
      safety.byd_driver_torque_frames += 1;
    } else {
      safety.byd_driver_torque_frames = 0;
    }
    safety.steering_disengage = safety.byd_driver_torque_frames >= BYD_DRIVER_TORQUE_FRAMES;
  }

  if (msg_matches(msg, 0x1F0U, 0U)) {
    uint32_t speed = GET_BYTES_LE(msg, 0, 2);  // WHEELSPEED_CLEAN
    float wheels = 1.0f;
    if (safety_setup.byd_dolphin) {
      // four 12-bit wheel speeds: FL, FR, BL, BR
      speed = (GET_BYTES_LE(msg, 0, 2) & 0xFFFU) + (GET_BYTES_LE(msg, 2, 2) & 0xFFFU) +
              (GET_BYTES_LE(msg, 3, 2) >> 4) + (GET_BYTES_LE(msg, 5, 2) & 0xFFFU);
      wheels = 4.0f;
    }
    safety.vehicle_moving = speed > 0U;
    UPDATE_VEHICLE_SPEED((float)speed / wheels * safety_setup.byd_wheelspeed_to_kph * KPH_TO_MS);
  }

  // Brake from DRIVE_STATE. Gas is PEDAL; RAW_THROTTLE stays high under ACC.
  if (msg_matches(msg, 0x242U, 0U)) {
    safety.byd_brake_switch = GET_BIT(msg, 37U);   // BRAKE_PRESSED
  }
  if (msg_matches(msg, 0x342U, 0U)) {
    safety.gas_pressed = msg->data[0] > 0U;              // GAS_PEDAL
    // BRAKE_PEDAL. On two Atto 3s it moves about half a second before BRAKE_PRESSED, which a light touch never sets.
    safety.byd_brake_pedal = safety_setup.byd_dolphin && (msg->data[1] > 0U);
  }
  safety.brake_pressed = safety.byd_brake_switch || safety.byd_brake_pedal;

  // Driver LKS button on bus 0 only (not camera LKAS_STATE; ignore bus 2 spoofs).
  if (msg_matches(msg, 0x3B0U, 0U)) {
    safety.byd_stock_btns_prev = safety.byd_stock_btns;
    safety.byd_stock_btns = byd_button_mask(msg);
    const bool btn = GET_BIT(msg, 6U);
    if (btn && (!safety.byd_lks_btn_last)) {
      safety.byd_lks_on = !safety.byd_lks_on;
      if (!safety_setup.byd_longitudinal) {
        pcm_cruise_check(safety.byd_acc_on && safety.byd_lks_on);
      }
    }
    safety.byd_lks_btn_last = btn;

    // Long: falling SET/RES engages with LKS latch + ACC main; ACC_ON cancels.
    if (safety_setup.byd_longitudinal) {
      const bool set_res = (safety.byd_stock_btns & 0x03U) != 0U;
      if (!set_res && safety.byd_set_res_last && safety.byd_lks_on && safety.byd_acc_main) {
        enter_controls();
      }
      if (!safety.byd_lks_on || ((safety.byd_stock_btns & 0x10U) != 0U)) {
        exit_controls();
      }
      safety.byd_set_res_last = set_res;
    }
  }

  const uint32_t acc_bus = safety_setup.byd_acc_on_car_bus ? 0U : 2U;
  if (msg_matches(msg, 0x32DU, acc_bus)) {
    // ACC_STATE: 0=OFF, 2=ACC_ON, 3=ACC_ACTIVE, 5=FORCE_ACCEL, 7=ERROR
    // TODO(from-drive-log): confirm on the Dolphin. Another port reads the cruise state of the Seal from data[5] >> 4.
    uint8_t acc_state = (msg->data[2] >> 3) & 0x7U;
    safety.byd_acc_on = (acc_state == 3U) || (acc_state == 5U);
    safety.byd_acc_main = (acc_state == 2U) || safety.byd_acc_on;
    if (safety_setup.byd_longitudinal) {
      if (!safety.byd_acc_main) {
        exit_controls();
      }
    } else {
      pcm_cruise_check(safety.byd_acc_on && safety.byd_lks_on);
    }
  }

  if (msg_matches(msg, 0x316U, 2U)) {
    safety.byd_cam_lkas_state = (msg->data[4] >> 4) & 0xFU;
  }

  // Camera ACC_CMD history for AEB byte-exact passthrough on bus 0.
  if (safety_setup.byd_longitudinal && msg_matches(msg, 0x32EU, 2U)) {
    byd_cam_acc_cmd_push(msg);
  }

  // The timer starts over every 71.6 minutes. An old message would look new then and block the camera's for a moment.
  if (safety_get_ts_elapsed(safety_ts, safety.byd_op_steer_ts) > BYD_OP_HUD_CEILING_US) {
    safety.byd_op_steer_sent = false;
  }
  if (safety_get_ts_elapsed(safety_ts, safety.byd_op_hud_ts) > BYD_OP_HUD_CEILING_US) {
    safety.byd_op_hud_sent = false;
  }
}

// The Dolphin's own limits. The vehicle model hardly limits anything at walking pace, where the first tests take place.
static bool byd_dolphin_steer_checks(int desired_angle) {
  const int max_angle = safety_setup.byd_steer_limits->max_angle;
  const bool max_violation = safety_max_limit_check(desired_angle, max_angle, -max_angle);
  const bool step_violation = safety_max_limit_check(desired_angle, safety.desired_angle_last + BYD_DOLPHIN_MAX_ANGLE_STEP,
                                                     safety.desired_angle_last - BYD_DOLPHIN_MAX_ANGLE_STEP);

  // Steering starts where the wheel is. The last command doesn't tell that: it can be old, or cut off at the maximum.
  // Nor does an angle_meas that is old, or still has samples from before a break or from the start of the panda.
  const bool start = !safety.byd_op_steering || byd_stock_lat_allowed();
  const bool wheel_known = (safety.byd_angle_frames >= (uint32_t)MAX_SAMPLE_VALS) &&
                           (safety_get_ts_elapsed(safety_ts, safety.byd_angle_ts) <= BYD_DOLPHIN_ANGLE_TIMEOUT_US);
  const bool away_from_wheel = safety_max_limit_check(desired_angle, safety.angle_meas.max + BYD_DOLPHIN_MAX_ANGLE_STEP,
                                                      safety.angle_meas.min - BYD_DOLPHIN_MAX_ANGLE_STEP);
  return max_violation || step_violation || (start && (!wheel_known || away_from_wheel));
}

static bool byd_tx_hook(const CANPacket_t *msg) {
  // Nothing goes to a platform without limits, and the camera's messages still reach it.
  bool tx = safety_setup.byd_platform_known;

  // Steering: 0.1 deg/LSB, signed
  if (tx && (msg->addr == 0x1E2U)) {
    int desired_angle = to_signed(GET_BYTES_LE(msg, 3, 2), 16);  // STEER_ANGLE
    bool steer_req = GET_BIT(msg, 21U);  // STEER_REQ

    const bool dolphin_violation = safety_setup.byd_dolphin && steer_req && byd_dolphin_steer_checks(desired_angle);

    // Any OP 0x1E2 (incl. STEER_REQ=0) owns the EPS until timeout.
    safety.byd_op_steer_sent = true;
    safety.byd_op_steer_ts = safety_ts;

    if (steer_angle_cmd_checks_vm(desired_angle, steer_req, *safety_setup.byd_steer_limits, *safety_setup.byd_steer_params)) {
      tx = false;
    }

    if (dolphin_violation) {
      tx = false;
      // as the shared check does, or the refused angle would pass when it is sent again
      const int max_angle = safety_setup.byd_steer_limits->max_angle;
      safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -max_angle, max_angle);
    }
    safety.byd_op_steering = tx && steer_req;
  }

  if (tx && (msg->addr == 0x316U)) {
    safety.byd_op_hud_sent = true;
    safety.byd_op_hud_ts = safety_ts;
  }

  // Bus 0: cancel-only while engaged. Bus 2: subset of last two stock frames; long blocks SET/RES/DEC/INC.
  if (tx && (msg->addr == 0x3B0U)) {
    uint8_t mask = byd_button_mask(msg);
    if (msg->bus == 2U) {
      const uint8_t stock_bits = safety.byd_stock_btns | safety.byd_stock_btns_prev;
      uint8_t stock_ok = ((mask & (uint8_t)(~stock_bits)) == 0U) ? 1U : 0U;
      if (safety_setup.byd_longitudinal && ((mask & 0x0FU) != 0U)) {
        stock_ok = 0U;
      }
      tx = (stock_ok != 0U);
    } else {
      bool set_res = GET_BIT(msg, 3U) || GET_BIT(msg, 4U);
      bool lkas_on = GET_BIT(msg, 6U);
      bool distance = GET_BIT(msg, 15U) || GET_BIT(msg, 16U);
      bool cancel = GET_BIT(msg, 19U);
      tx = !set_res && !lkas_on && !distance && (!cancel || safety.cruise_engaged_prev);
    }
  }

  // 0x32E: our accel, or a recent camera frame (AEB passthrough).
  if (tx && (msg->addr == 0x32EU)) {
    int accel = ((int)msg->data[0] - 100) * 50;
    if (!byd_cam_acc_cmd_match(msg) && longitudinal_accel_checks(accel, *safety_setup.byd_long_limits)) {
      tx = false;
    }
  }

  return tx;
}

static bool byd_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  if (bus_num == 2) {
    if (addr == 0x1E2) {
      block_msg = !byd_stock_lat_allowed();
    } else if (addr == 0x316) {
      block_msg = !byd_stock_hud_allowed();
    } else {
      block_msg = false;
    }
  } else if (safety_setup.byd_longitudinal && (bus_num == 0) && (addr == 0x3B0)) {
    block_msg = true;
  } else {
    block_msg = false;
  }
  return block_msg;
}

static safety_config byd_init(uint16_t param) {
  static const AngleSteeringParams BYD_STEERING_PARAMS_ATTO3 = {
    .slip_factor = -0.0006166479109059387f,  // calc_slip_factor(VM)
    .steer_ratio = 17.5f,
    .wheelbase = 2.72f,
  };
  static const AngleSteeringLimits BYD_STEERING_LIMITS_ATTO3 = {
    .max_angle = 3900,  // 390 deg
    .angle_deg_to_can = 10.0f,
    .frequency = 50U,
  };
  static const LongitudinalLimits BYD_LONG_LIMITS_ATTO3 = {
    .max_accel = 2000,
    .min_accel = -3500,
    .inactive_accel = 0,
  };
  static const AngleSteeringParams BYD_STEERING_PARAMS_DOLPHIN = {
    .slip_factor = BYD_DOLPHIN_SLIP_FACTOR,
    .steer_ratio = BYD_DOLPHIN_STEER_RATIO,
    .wheelbase = 2.70f,
  };
  static const AngleSteeringLimits BYD_STEERING_LIMITS_DOLPHIN = {
    .max_angle = BYD_DOLPHIN_MAX_ANGLE,
    .angle_deg_to_can = 10.0f,
    .frequency = 50U,
  };
  static const LongitudinalLimits BYD_LONG_LIMITS_ZERO = { 0 };

  const uint16_t BYD_PARAM_LKS_ON = 2;
  const uint16_t BYD_PARAM_ACC_ON_CAR_BUS = 8;
  safety_setup.byd_dolphin = (param & 0xFF00U) == BYD_PARAM_PLATFORM_DOLPHIN;

  // The Dolphin engages with its cruise alone.
  safety.byd_lks_on = safety_setup.byd_dolphin || GET_FLAG(param, BYD_PARAM_LKS_ON);
  safety.byd_cam_lkas_state = 0xFFU;

  safety_setup.byd_acc_on_car_bus = safety_setup.byd_dolphin && GET_FLAG(param, BYD_PARAM_ACC_ON_CAR_BUS);
  safety_setup.byd_wheelspeed_to_kph = safety_setup.byd_dolphin ? BYD_DOLPHIN_WHEELSPEED_TO_KPH : BYD_WHEELSPEED_TO_KPH;
  safety_setup.byd_max_driver_torque = safety_setup.byd_dolphin ? BYD_DOLPHIN_MAX_DRIVER_TORQUE : BYD_DRIVER_TORQUE_DISENGAGE;

  // No platform bit -> Atto 3. Any other high byte denies steer.
  if ((param & 0xFF00U) == 0U) {
    safety_setup.byd_steer_params = &BYD_STEERING_PARAMS_ATTO3;
    safety_setup.byd_steer_limits = &BYD_STEERING_LIMITS_ATTO3;
    safety_setup.byd_long_limits = &BYD_LONG_LIMITS_ATTO3;
    safety_setup.byd_platform_known = true;
  } else if ((param & 0xFF00U) == BYD_PARAM_PLATFORM_ATTO3) {
    safety_setup.byd_steer_params = &BYD_STEERING_PARAMS_ATTO3;
    safety_setup.byd_steer_limits = &BYD_STEERING_LIMITS_ATTO3;
    safety_setup.byd_long_limits = &BYD_LONG_LIMITS_ATTO3;
    safety_setup.byd_platform_known = true;
  } else if (safety_setup.byd_dolphin) {
    safety_setup.byd_steer_params = &BYD_STEERING_PARAMS_DOLPHIN;
    safety_setup.byd_steer_limits = &BYD_STEERING_LIMITS_DOLPHIN;
    safety_setup.byd_long_limits = &BYD_LONG_LIMITS_ZERO;
    safety_setup.byd_platform_known = byd_dolphin_measured(&safety_setup);
  } else {
    static const AngleSteeringParams BYD_STEERING_PARAMS_ZERO = { 0 };
    static const AngleSteeringLimits BYD_STEERING_LIMITS_ZERO = { 0 };
    safety_setup.byd_steer_params = &BYD_STEERING_PARAMS_ZERO;
    safety_setup.byd_steer_limits = &BYD_STEERING_LIMITS_ZERO;
    safety_setup.byd_long_limits = &BYD_LONG_LIMITS_ZERO;
    safety_setup.byd_platform_known = false;
  }

#ifdef ALLOW_DEBUG
  // The Dolphin's own cruise control keeps the speed. On an unknown platform nothing would replace the camera's messages.
  const uint16_t BYD_PARAM_LONG_CONTROL = 4;
  safety_setup.byd_longitudinal = !safety_setup.byd_dolphin && safety_setup.byd_platform_known && GET_FLAG(param, BYD_PARAM_LONG_CONTROL);
#else
  safety_setup.byd_longitudinal = false;
#endif

  static const CanMsg BYD_TX_MSGS[] = {
    {0x1E2, 0, 8, .check_relay = true, .disable_static_blocking = true},   // STEERING_MODULE_ADAS
    {0x316, 0, 8, .check_relay = true, .disable_static_blocking = true},   // LKAS_HUD_ADAS
    {0x3B0, 0, 8, .check_relay = false},  // PCM_BUTTONS (cruise cancel button spoof)
    {0x3B0, 2, 8, .check_relay = false},  // PCM_BUTTONS (camera LKS neutralize / restore)
  };

  // No button presses towards the camera.
  // TODO(from-drive-log): the related Seal's camera watches whether the steering follows its own commands (0x1FC) and
  // reports lasting faults if not. If the Dolphin's does too, it needs a changed copy of 0x1FC, and that is not here yet.
  static const CanMsg BYD_DOLPHIN_TX_MSGS[] = {
    {0x1E2, 0, 8, .check_relay = true, .disable_static_blocking = true},   // STEERING_MODULE_ADAS
    {0x316, 0, 8, .check_relay = true, .disable_static_blocking = true},   // LKAS_HUD_ADAS
    {0x3B0, 0, 8, .check_relay = false},  // PCM_BUTTONS (cruise cancel button spoof)
  };

  static const CanMsg BYD_LONG_TX_MSGS[] = {
    {0x1E2, 0, 8, .check_relay = true, .disable_static_blocking = true},   // STEERING_MODULE_ADAS
    {0x316, 0, 8, .check_relay = true, .disable_static_blocking = true},   // LKAS_HUD_ADAS
    {0x32D, 0, 8, .check_relay = true},                                    // ACC_HUD_ADAS
    {0x32E, 0, 8, .check_relay = true},                                    // ACC_CMD
    {0x3B0, 0, 8, .check_relay = false},  // PCM_BUTTONS (cruise cancel button spoof)
    {0x3B0, 2, 8, .check_relay = false},  // PCM_BUTTONS (camera LKS neutralize / restore)
  };

  static const RxCheck byd_rx_checks[] = {
    {.msg = {{0x11F, 0, 5, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                              // STEER_MODULE_2
    {.msg = {{0x1FC, 0, 8,  50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},                          // STEERING_TORQUE
    {.msg = {{0x1F0, 0, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                              // WHEELSPEED_CLEAN
    {.msg = {{0x242, 0, 8,  50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},                          // DRIVE_STATE
    {.msg = {{0x342, 0, 8,  50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},                          // PEDAL
    {.msg = {{0x32D, 2, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                              // ACC_HUD_ADAS
    {.msg = {{0x316, 2, 8,  50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},                          // LKAS_HUD_ADAS
    {.msg = {{0x3B0, 0, 8,  20U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},                          // PCM_BUTTONS (LKS latch)
  };

  // Counters and checksums sit in the same place in the public drives of two Atto 3s. There is no 0x3B0 here, so the
  // Dolphin's lane keeping button changes nothing.
  // TODO(from-drive-log): confirm the counters, checksums, lengths and rates on the Dolphin.
  #define BYD_DOLPHIN_RX_CHECKS(acc_bus) \
    {.msg = {{0x11F, 0, 5, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},         /* STEER_MODULE_2 */ \
    {.msg = {{0x1FC, 0, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},         /* STEERING_TORQUE */ \
    {.msg = {{0x1F0, 0, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},         /* WHEELSPEED_CLEAN */ \
    {.msg = {{0x242, 0, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},         /* DRIVE_STATE */ \
    {.msg = {{0x342, 0, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},         /* PEDAL */ \
    {.msg = {{0x32D, (acc_bus), 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}}, /* ACC_HUD_ADAS */ \
    {.msg = {{0x316, 2, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},         /* LKAS_HUD_ADAS */ \

  static const RxCheck byd_dolphin_rx_checks[] = {
    BYD_DOLPHIN_RX_CHECKS(2)
  };

  static const RxCheck byd_dolphin_acc_on_car_bus_rx_checks[] = {
    BYD_DOLPHIN_RX_CHECKS(0)
  };

  // 0x32E RX only in long mode (lat-only must not fault on ACC_CMD dropout).
  static const RxCheck byd_long_rx_checks[] = {
    {.msg = {{0x11F, 0, 5, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x1FC, 0, 8,  50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x1F0, 0, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x242, 0, 8,  50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x342, 0, 8,  50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x32D, 2, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x32E, 2, 8,  50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},                              // ACC_CMD (AEB passthrough)
    {.msg = {{0x316, 2, 8,  50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{0x3B0, 0, 8,  20U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // cppcheck thinks byd_longitudinal is always false when run without ALLOW_DEBUG
  // cppcheck-suppress knownConditionTrueFalse
  safety_config ret;
  if (safety_setup.byd_acc_on_car_bus) {
    ret = BUILD_SAFETY_CFG(byd_dolphin_acc_on_car_bus_rx_checks, BYD_DOLPHIN_TX_MSGS);
  } else if (safety_setup.byd_dolphin) {
    ret = BUILD_SAFETY_CFG(byd_dolphin_rx_checks, BYD_DOLPHIN_TX_MSGS);
  } else if (safety_setup.byd_longitudinal) {
    ret = BUILD_SAFETY_CFG(byd_long_rx_checks, BYD_LONG_TX_MSGS);
  } else {
    ret = BUILD_SAFETY_CFG(byd_rx_checks, BYD_TX_MSGS);
  }
  return ret;
}

const safety_hooks byd_hooks = {
  .init = byd_init,
  .rx = byd_rx_hook,
  .tx = byd_tx_hook,
  .fwd = byd_fwd_hook,
  .get_counter = byd_get_counter,
  .get_checksum = byd_get_checksum,
  .compute_checksum = byd_compute_checksum,
};

#endif  // SAFETY_MODES_BYD_H
