#ifndef SAFETY_MODES_PSA_H
#define SAFETY_MODES_PSA_H

#include "opendbc/safety/declarations.h"

#define PSA_STEERING              757U  // RX from XXX, driver torque
#define PSA_STEERING_ALT          773U  // RX from EPS, steering angle
#define PSA_DRIVER                1390U // RX from XXX, gas pedal
#define PSA_DYN5_CMM               552U  // RX from engine, physical accelerator on 3008
#define PSA_DYN4_FRE              781U  // RX from CDS, wheel speeds
#define PSA_HS2_DYN_UCF_MDD_32D   813U  // RX from UC_FREIN, standstill
#define PSA_HS2_DYN_ABR_38D       909U  // RX from UC_FREIN, speed
#define PSA_NEW_MSG_42D           1069U // RX, ACC related
#define PSA_HS2_DAT_MDD_CMD_452   1106U // RX from BSI, cruise state
#define PSA_DAT_BSI               1042U // RX from BSI, brake
#define PSA_LANE_KEEP_ASSIST      1010U // TX from OP,  EPS
#define PSA_IS_DAT_DIRA           1173U // TX from OP,  hold steering wheel
#define PSA_REQ_DIAG_ARTIV        1718U // TX from OP, radar diagnostics
#define PSA_HS2_SUPV_ARTIV_796    1942U // TX from OP, radar emulation
#define PSA_HS2_DAT_ARTIV_V2_4F6  1270U // TX from OP, radar emulation
#define PSA_HS2_DYN1_MDD_ETAT_2B6 694U  // TX from OP, radar emulation
#define PSA_HS2_DYN_MDD_ETAT_2F6  758U  // TX from OP, radar emulation

// CAN bus
#define PSA_MAIN_BUS 0U
#define PSA_ADAS_BUS 1U
#define PSA_CAM_BUS  2U

#define PSA_LONG_CONTROL 1U  // safetyParam; matches opendbc/car/psa/values.py
#define PSA_ANGLE_MAIN_BUS 2U
#define PSA_ANGLE_CAM_BUS 4U

static bool psa_angle_control(void) {
  return (safety_setup.current_safety_param == PSA_ANGLE_MAIN_BUS) || (safety_setup.current_safety_param == PSA_ANGLE_CAM_BUS);
}

#define PSA_RX_CHECKS(angle_bus) \
  {.msg = {{PSA_HS2_DAT_MDD_CMD_452, PSA_ADAS_BUS, 6, 20U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* cruise state */ \
  {.msg = {{PSA_HS2_DYN_ABR_38D, PSA_MAIN_BUS, 8, 25U, .max_counter = 15U}, { 0 }, { 0 }}},  /* speed */ \
  {.msg = {{PSA_STEERING_ALT, (angle_bus), 7, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* steering angle */ \
  {.msg = {{PSA_STEERING, PSA_MAIN_BUS, 7, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* driver torque */ \
  {.msg = {{PSA_DRIVER, PSA_CAM_BUS, 6, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},  /* gas pedal, length varies by car */ \
           {PSA_DRIVER, PSA_CAM_BUS, 7, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }}}, \
  {.msg = {{PSA_DAT_BSI, PSA_CAM_BUS, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* brake */

// Shared checks; the gas source is selected separately for each profile.
#define PSA_COMMON_RX_CHECKS \
  {.msg = {{PSA_HS2_DAT_MDD_CMD_452, PSA_ADAS_BUS, 6, 20U, .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}}, \
  {.msg = {{PSA_DYN4_FRE, PSA_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}}, \
  {.msg = {{PSA_HS2_DYN_ABR_38D, PSA_MAIN_BUS, 8, 25U, .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}}, \
  {.msg = {{PSA_STEERING, PSA_MAIN_BUS, 7, 100U, .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}}, \
  {.msg = {{PSA_DAT_BSI, PSA_CAM_BUS, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
// [acc hold] - END

static uint8_t psa_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  // [steering checksum] - START
  if (msg->addr == PSA_STEERING_ALT) {
    return msg->data[4] & 0xFU;
  }
  // [steering checksum] - END
  if (msg->addr == PSA_HS2_DAT_MDD_CMD_452) {
    cnt = (msg->data[3] >> 4) & 0xFU;
  } else if (msg->addr == PSA_HS2_DYN_ABR_38D) {
    cnt = (msg->data[5] >> 4) & 0xFU;
  } else if (msg->addr == PSA_STEERING) {
    cnt = msg->data[0] & 0xFU;  // DBC: COUNTER 3|4@0+ -> low nibble of byte 0 (no >>4 here)
  } else if (msg->addr == PSA_HS2_DYN1_MDD_ETAT_2B6) {
    cnt = (msg->data[7] >> 4) & 0xFU;  // DBC: COUNTER 63|4@0+ -> high nibble of byte 7
  } else if (msg->addr == PSA_HS2_DYN_MDD_ETAT_2F6) {
    cnt = (msg->data[6] >> 4) & 0xFU;  // DBC: COUNTER 55|4@0+ -> high nibble of byte 6
  } else if (msg->addr == PSA_NEW_MSG_42D) {
    cnt = msg->data[2] & 0xFU;  // DBC: COUNTER 16|4@1+ -> low nibble of byte 2
  } else {
  }
  return cnt;
}

static uint32_t psa_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  // [steering checksum] - START
  if (msg->addr == PSA_STEERING_ALT) {
    return msg->data[4] >> 4;
  }
  // [steering checksum] - END
  if (msg->addr == PSA_HS2_DAT_MDD_CMD_452) {
    chksum = msg->data[5] & 0xFU;
  } else if (msg->addr == PSA_HS2_DYN_ABR_38D) {
    chksum = msg->data[5] & 0xFU;
  } else if (msg->addr == PSA_STEERING) {
    chksum = (msg->data[0] >> 4) & 0xFU;  // DBC: CHECKSUM 7|4@0+ -> HIGH nibble of byte 0
  } else if (msg->addr == PSA_HS2_DYN1_MDD_ETAT_2B6) {
    chksum = msg->data[7] & 0xFU;  // DBC: CHECKSUM 59|4@0+ -> low nibble of byte 7
  } else if (msg->addr == PSA_HS2_DYN_MDD_ETAT_2F6) {
    chksum = msg->data[6] & 0xFU;  // DBC: CHECKSUM 51|4@0+ -> low nibble of byte 6
  } else if (msg->addr == PSA_NEW_MSG_42D) {
    chksum = (msg->data[2] >> 4) & 0xFU;  // DBC: CHECKSUM 20|4@1+ -> high nibble of byte 2
  } else {
  }
  return chksum;
}

static uint8_t _psa_compute_checksum(const CANPacket_t *msg, uint8_t chk_ini, uint32_t chk_pos, bool chk_high_nibble) {
  uint32_t len = GET_LEN(msg);

  uint8_t sum = 0;
  for (uint32_t i = 0U; i < len; i++) {
    uint8_t b = msg->data[i];

    if (i == chk_pos) {
      b &= chk_high_nibble ? 0x0FU : 0xF0U;
    }
    sum += (b >> 4) + (b & 0xFU);
  }
  return (chk_ini - sum) & 0xFU;
}

static uint32_t psa_compute_checksum(const CANPacket_t *msg) {
  uint8_t chk = 0;
  // [steering checksum] - START
  if (msg->addr == PSA_STEERING_ALT) {
    // 3008 recorded STEERING_ALT uses XOR over bytes 0..4 only, with
    // the checksum nibble cleared. It does not use the generic PSA sum.
    for (int i = 0; i < 5; i++) {
      uint8_t b = msg->data[i];
      if (i == 4) {
        b &= 0xFU;
      }
      chk ^= (b >> 4) ^ (b & 0xFU);
    }
    return chk;
  }
  // [steering checksum] - END
  if (msg->addr == PSA_HS2_DAT_MDD_CMD_452) {
    chk = _psa_compute_checksum(msg, 0x4, 5, false);   // checksum in LOW nibble of byte 5
  } else if (msg->addr == PSA_HS2_DYN_ABR_38D) {
    chk = _psa_compute_checksum(msg, 0x7, 5, false);   // checksum in LOW nibble of byte 5
  } else if (msg->addr == PSA_STEERING) {
    chk = _psa_compute_checksum(msg, 0xB, 0, true);    // default init 0xB, checksum in HIGH nibble of byte 0
  } else if (msg->addr == PSA_HS2_DYN1_MDD_ETAT_2B6) {
    chk = _psa_compute_checksum(msg, 0xC, 7, false);   // checksum in LOW nibble of byte 7
  } else if (msg->addr == PSA_HS2_DYN_MDD_ETAT_2F6) {
    chk = _psa_compute_checksum(msg, 0x8, 6, false);   // checksum in LOW nibble of byte 6
  } else if (msg->addr == PSA_NEW_MSG_42D) {
    chk = _psa_compute_checksum(msg, 0xC, 2, true);    // checksum in HIGH nibble of byte 2
  } else {
  }
  return chk;
}

static bool psa_get_quality_flag_valid(const CANPacket_t *msg) {
  // Only PSA_HS2_DYN_ABR_38D has quality flag checks enabled.
  return GET_BYTES_BE(msg, 0, 2) != 0xFFFFU;  // VITESSE_VEHICULE_ROUES != Invalid
}

static void psa_rx_hook(const CANPacket_t *msg) {
  if (psa_angle_control() && msg_matches(msg, PSA_HS2_DYN_ABR_38D, PSA_MAIN_BUS)) {
    uint32_t speed = GET_BYTES_BE(msg, 0, 2);
    safety.vehicle_moving = speed > 0U;
    UPDATE_VEHICLE_SPEED((float)speed * 0.01f * KPH_TO_MS);
  }

  if (msg->bus == PSA_MAIN_BUS) {
    if (safety_setup.psa_long_control && (msg->addr == PSA_DYN5_CMM)) {
      safety.gas_pressed = msg->data[2] > 0U; // P334_ACCPed_Position, same source as carstate.py
    }
    // Wheel speeds from Dyn4_FRE - calculate average like carstate.py parse_wheel_speeds
    if (!psa_angle_control() && (msg->addr == PSA_DYN4_FRE)) {
      int fl = (msg->data[0] << 8) | msg->data[1];  // P263_VehV_VPsvValWhlFrtL
      int fr = (msg->data[2] << 8) | msg->data[3];  // P264_VehV_VPsvValWhlFrtR
      int rl = (msg->data[4] << 8) | msg->data[5];  // P265_VehV_VPsvValWhlBckL
      int rr = (msg->data[6] << 8) | msg->data[7];  // P266_VehV_VPsvValWhlBckR
      // Average of 4 wheel speeds, scale 0.01 km/h, convert to m/s (use float division)
      float speed_ms = (fl + fr + rl + rr) * 0.0025 * KPH_TO_MS;
      safety.vehicle_moving = speed_ms > 0.1 * KPH_TO_MS;
      UPDATE_VEHICLE_SPEED(speed_ms);

    }
  }

  if (msg->bus == PSA_ADAS_BUS) {
    if (msg->addr == PSA_HS2_DAT_MDD_CMD_452) {
      // LONGITUDINAL_REGULATION_TYPE: 0 off, 1 RVV, 2 limiter, 3 ACC.
      const unsigned int regulation_type = msg->data[0] & 3U;
      safety.acc_main_on = (regulation_type == 1U) || (regulation_type == 3U);
      pcm_cruise_check((msg->data[2U] >> 7U) & 1U); // RVV_ACC_ACTIVATION_REQ
    }
  }


  if (msg->bus == PSA_CAM_BUS) {
    // [acc hold] - START
    if (!safety_setup.psa_long_control && (msg->addr == PSA_DRIVER)) {
      safety.gas_pressed = msg->data[3] > 0U; // GAS_PEDAL
    }
    // [acc hold] - END
    if (msg->addr == PSA_DAT_BSI) {
      safety.brake_pressed = (msg->data[0U] >> 5U) & 1U; // P013_MainBrake
    }
  }

  // CAN0 or CAN2
  if (msg->addr == PSA_STEERING_ALT) {
    int angle_meas_new = to_signed((msg->data[0] << 8) | msg->data[1], 16); // ANGLE
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  if ((msg->bus == PSA_MAIN_BUS) && (msg->addr == PSA_STEERING)) {
    int driver_torque = to_signed(msg->data[1], 8);
    update_sample(&safety.torque_driver, driver_torque);
  }
}

static bool psa_angle_tx_hook(const CANPacket_t *msg) {
  static const AngleSteeringLimits PSA_STEERING_LIMITS = {
    .max_angle = 3900,
    .angle_deg_to_can = 10.0f,
    .frequency = 20U,
  };

  // NOTE: based off PSA_PEUGEOT_208 to match openpilot
  static const AngleSteeringParams PSA_STEERING_PARAMS = {
    .slip_factor = -0.0006603473577153204f,  // calc_slip_factor(VM)
    .steer_ratio = 17.6f,
    .wheelbase = 2.54f,
  };

  // The TX list dispatches only PSA_LANE_KEEP_ASSIST on PSA_MAIN_BUS to this hook.
  // Require DRIVE and LXA_ACTIVATION even at zero angle, so a torque release
  // cannot be reinterpreted as an active angle request.
  if (!GET_BIT(msg, 6U) || !GET_BIT(msg, 40U) || ((GET_BYTES_BE(msg, 3, 2) >> 5) != 0U)) {
    return false;
  }
  // SET_ANGLE
  int desired_angle = to_signed(GET_BYTES_BE(msg, 6, 2) >> 2, 14);
  // TORQUE_FACTOR
  bool lka_active = (msg->data[5] >> 1) != 0U;

  return !steer_angle_cmd_checks_vm(desired_angle, lka_active, PSA_STEERING_LIMITS, PSA_STEERING_PARAMS);
}

static bool psa_tx_hook(const CANPacket_t *msg) {
  if (psa_angle_control()) {
    return psa_angle_tx_hook(msg);
  }
  if (safety_setup.current_safety_param > PSA_LONG_CONTROL) {
    return false;  // Unknown or mixed profiles must not dispatch to torque control.
  }
  bool tx = true;
  static const TorqueSteeringLimits PSA_STEERING_LIMITS = {
    .max_torque = 150,
    .max_rate_up = 8,
    .max_rate_down = 38,
    .driver_torque_allowance = 17,  // raw STEERING.DRIVER_TORQUE, as CarControllerParams
    .driver_torque_multiplier = 3,
    .max_rt_delta = 150,
    .type = TorqueDriverLimited,
  };

  // [psa longitudinal] - START
  const bool longitudinal_allowed = safety_setup.psa_long_control && get_longitudinal_allowed() && !safety.brake_pressed_prev;
  if (msg->addr == PSA_HS2_DYN1_MDD_ETAT_2B6) {
    const unsigned int accel = msg->data[0];                       // raw * 0.05 - 10.65 m/s^2
    const unsigned int potential_req = msg->data[1] & 3U;
    const unsigned int min_time = msg->data[1] >> 2;
    const unsigned int potential = (msg->data[2] << 4) | (msg->data[3] >> 4); // raw * 4 - 4000 Nm
    const unsigned int status = msg->data[3] & 15U;
    const unsigned int wheel = (msg->data[4] << 6) | (msg->data[5] >> 2);     // raw - 4000 Nm
    const unsigned int wheel_req = msg->data[5] & 3U;
    const unsigned int auto_braking_status = msg->data[6] & 7U;
    const unsigned int decel_type = (msg->data[6] >> 3) & 3U;
    const bool decel_req = (msg->data[6] & 0x20U) != 0U;
    const unsigned int gear_type = (msg->data[6] >> 6) & 1U;
    const bool prefill = (msg->data[6] & 0x80U) != 0U;

    const bool no_torque = (potential == 0U) && (wheel == 0U) && (wheel_req == 0U);
    const bool no_decel = (accel == 254U) && (decel_type == 0U) && !decel_req;
    // Suspended carries no actuation, including across pedal release/disengagement.
    const bool inactive = no_torque && no_decel && (potential_req == 0U) &&
                          (min_time == 0U) && ((status == 2U) || (status == 3U) || (safety_setup.psa_long_control && (status == 5U)));
    // Stock GMP pair by GEAR_TYPE: odd 6.2 s; even 1.5 s (3008) or 3.6 s (C4 SpaceTourer).
    bool gmp_min_time = false;
    if (gear_type == 1U) {
      gmp_min_time = (min_time == 62U);
    } else {
      gmp_min_time = (min_time == 15U) || (min_time == 36U);
    }
    // Bounds of the offline Elkoled-derived prototype, not calibrated vehicle limits.
    const bool gmp = (potential_req == 1U) && (wheel_req == 1U) && no_decel &&
                     (potential >= 900U) && (potential <= 1250U) &&
                     (wheel >= 3600U) && (wheel <= 5000U) && gmp_min_time;
    // -2 .. 0 m/s^2, including light braking/speed holding. Provisional service-brake
    // limit, matching LongitudinalParams.BRAKE_MIN_ACCEL; all actuation gates apply.
    const bool braking = (potential_req == 2U) && no_torque && (min_time == 0U) &&
                         (decel_type == 1U) && decel_req && (accel >= 173U) && (accel <= 213U);
    tx = !prefill && (auto_braking_status == 3U) && (gear_type == (psa_get_counter(msg) & 1U)) &&
         (psa_get_checksum(msg) == psa_compute_checksum(msg)) &&
         (inactive || (longitudinal_allowed && (status == 4U) && (gmp || braking)));
  }

  if (msg->addr == PSA_HS2_DYN_MDD_ETAT_2F6) {
    const unsigned int takeover = (msg->data[0] >> 1) & 3U;
    const bool aeb_or_auto_braking = (msg->data[2] & 0x30U) != 0U;
    const bool drive_away = (msg->data[4] & 2U) != 0U;
    const bool decel_req = (msg->data[5] & 4U) != 0U;
    tx = (takeover <= 2U) && !aeb_or_auto_braking && !drive_away &&
         (!decel_req || longitudinal_allowed) && (psa_get_checksum(msg) == psa_compute_checksum(msg));
  }

  // The ARTIV supervision heartbeat overlaps the ELM327 diagnostic range.
  if (msg->addr == PSA_HS2_SUPV_ARTIV_796) {
    tx = (GET_BYTES_LE(msg, 0, 4) == 0U) && (GET_BYTES_LE(msg, 4, 4) == 0U);
  }

  if (msg->addr == PSA_LANE_KEEP_ASSIST) {
    // TORQUE: 31|11@0-
    int desired_torque = (msg->data[3] << 3) | (msg->data[4] >> 5);
    desired_torque = to_signed(desired_torque, 11);

    // TORQUE_FACTOR: 47|7@0+
    uint8_t torque_factor = (msg->data[5] & 0xFEU) >> 1;
    bool lka_active = torque_factor != 0U;

    // The legacy controller limits effective torque, then divides by factor.
    // E.g. raw 448 at factor 25 is effective 112, a valid release from 150.
    int product = desired_torque * torque_factor;
    int effective_torque = (((product < 0) ? -product : product) + 50) / 100;
    if (product < 0) {
      effective_torque = -effective_torque;
    }
    bool shape_valid = ((msg->data[0] & 0x40U) == 0U) && ((msg->data[5] & 1U) == 0U) &&
                       (msg->data[6] == 0U) && ((msg->data[7] & 0xFCU) == 0U) &&
                       (torque_factor <= 100U) && (lka_active || (desired_torque == 0));
    // Zero torque is an immediate release (driver override, rearm, disengage).
    if (shape_valid && (desired_torque == 0)) {
      safety.desired_torque_last = 0;
      safety.rt_torque_last = 0;
      safety.ts_torque_check_last = safety_ts;
    }
    // The generic driver check permits faster decreases absent opposition;
    // also enforce the controller's normal 8/38 envelope in effective units.
    int highest = safety.desired_torque_last > 0 ? safety.desired_torque_last + PSA_STEERING_LIMITS.max_rate_up :
                  safety_min_int(safety.desired_torque_last + PSA_STEERING_LIMITS.max_rate_down, PSA_STEERING_LIMITS.max_rate_up);
    int lowest = safety.desired_torque_last > 0 ?
                 safety_max_int(safety.desired_torque_last - PSA_STEERING_LIMITS.max_rate_down, -PSA_STEERING_LIMITS.max_rate_up) :
                 safety.desired_torque_last - PSA_STEERING_LIMITS.max_rate_up;
    bool violation = safety_max_limit_check(effective_torque, highest, lowest);
    violation |= steer_torque_cmd_checks(effective_torque, lka_active, PSA_STEERING_LIMITS);

    tx = shape_valid && !violation &&
         ((desired_torque == 0) || (safety.controls_allowed && !safety.brake_pressed_prev));
    if (!tx) {
      safety.desired_torque_last = 0;
      safety.rt_torque_last = 0;
      safety.ts_torque_check_last = safety_ts;
    }
  }

  if (msg->addr == PSA_STEERING) {
    tx = false;  // Keep physical driver feedback.
  }
  // ARTIV diagnostics: allow exact unpadded TesterPresent and programming requests.
  if (msg->addr == PSA_REQ_DIAG_ARTIV) {
    if (GET_LEN(msg) == 3) {
      bool is_tester_present = (msg->data[1] == 0x3EU) && (msg->data[2] == 0x00U);
      bool is_programming_session = (msg->data[1] == 0x10U) && (msg->data[2] == 0x02U);
      if ((msg->data[0] != 0x02U) || (!is_tester_present && !is_programming_session)) {
        tx = false;
      }
    } else if (GET_LEN(msg) == 8) {
      uint32_t first_word = GET_BYTES_LE(msg, 0, 4);
      bool zero_padding = GET_BYTES_LE(msg, 4, 4) == 0x0U;
      bool is_programming_session = first_word == 0x00021002U;       // 02 10 02 00
      bool is_tester_present = (first_word == 0x00003E02U) ||        // 02 3E 00 00
                               (first_word == 0x00803E02U);          // 02 3E 80 00

      if (!zero_padding || (!is_programming_session && !is_tester_present)) {
        tx = false;
      }
    } else {
      tx = false;
    }
  }

  return tx;
}

static safety_config psa_init(uint16_t param) {
  safety_setup.psa_long_control = param == PSA_LONG_CONTROL;
  if (psa_angle_control()) {
    static const CanMsg PSA_ANGLE_TX_MSGS[] = {
      {PSA_LANE_KEEP_ASSIST, PSA_MAIN_BUS, 8, .check_relay = true},
    };
    static const RxCheck psa_angle_main_rx_checks[] = {
      PSA_RX_CHECKS(PSA_MAIN_BUS)
    };
    static const RxCheck psa_angle_cam_rx_checks[] = {
      PSA_RX_CHECKS(PSA_CAM_BUS)
    };
    return (param == PSA_ANGLE_CAM_BUS) ? BUILD_SAFETY_CFG(psa_angle_cam_rx_checks, PSA_ANGLE_TX_MSGS) :
                                         BUILD_SAFETY_CFG(psa_angle_main_rx_checks, PSA_ANGLE_TX_MSGS);
  }
  static const CanMsg PSA_TX_MSGS[] = {
    {PSA_LANE_KEEP_ASSIST, PSA_MAIN_BUS, 8, .check_relay = true}, // EPS steering
    {PSA_IS_DAT_DIRA, PSA_CAM_BUS, 4, .check_relay = false}, // hold steering wheel
    {PSA_STEERING, PSA_MAIN_BUS, 7, .check_relay = false}, // driver torque
    {PSA_HS2_DYN_MDD_ETAT_2F6, PSA_ADAS_BUS, 8, .check_relay = false}, // request takeover
    {PSA_REQ_DIAG_ARTIV, PSA_ADAS_BUS, 8, .check_relay = false},        // radar diagnostics TODO: check if reduce to 3 is ok
    {PSA_REQ_DIAG_ARTIV, PSA_ADAS_BUS, 3, .check_relay = false},        // exact unpadded TesterPresent probe
    {PSA_HS2_DAT_MDD_CMD_452, PSA_ADAS_BUS, 6, .check_relay = false}, // resume acc
    {PSA_HS2_SUPV_ARTIV_796, PSA_ADAS_BUS, 8, .check_relay = false},    // radar emulation
    {PSA_HS2_DAT_ARTIV_V2_4F6, PSA_ADAS_BUS, 5, .check_relay = false},  // radar emulation
    {PSA_HS2_DYN1_MDD_ETAT_2B6, PSA_ADAS_BUS, 8, .check_relay = false}, // radar emulation
  };

  // Require the physical 100 Hz pedal for the 3008 longitudinal profile; do not
  // allow the constant-zero DRIVER message to satisfy this receive check instead.
  static const RxCheck psa_long_rx_checks[] = {
    PSA_COMMON_RX_CHECKS
    {.msg = {{PSA_DYN5_CMM, PSA_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
  };
  static const RxCheck psa_rx_checks[] = {
    PSA_COMMON_RX_CHECKS
    {.msg = {
      {PSA_DRIVER, PSA_CAM_BUS, 5, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},
      {PSA_DRIVER, PSA_CAM_BUS, 6, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},
      {PSA_DRIVER, PSA_CAM_BUS, 7, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},
    }},
  };

  return safety_setup.psa_long_control ? BUILD_SAFETY_CFG(psa_long_rx_checks, PSA_TX_MSGS) : BUILD_SAFETY_CFG(psa_rx_checks, PSA_TX_MSGS);
}

const safety_hooks psa_hooks = {
  .init = psa_init,
  .rx = psa_rx_hook,
  .tx = psa_tx_hook,
  .get_counter = psa_get_counter,
  .get_checksum = psa_get_checksum,
  .compute_checksum = psa_compute_checksum,
  .get_quality_flag_valid = psa_get_quality_flag_valid,
};

#endif
