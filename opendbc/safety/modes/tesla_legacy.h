#ifndef SAFETY_MODES_TESLA_LEGACY_H
#define SAFETY_MODES_TESLA_LEGACY_H

#include "opendbc/safety/declarations.h"

// Model S/X before the 2021 refresh. The powertrain bus is on a second (external) panda,
// which runs this mode with the external panda flag.
// The stock AEB and LKAS state is shared with the tesla mode, see SafetyState.

// HW1 driver selection. Regular commands stay factory: single pull is stock TACC, double
// pull is stock Autosteer. Comma is chosen only by pressing the cruise stalk DOWN twice
// (STW_ACTN_RQ 0x045, SpdCtrlLvr_Stat DN_1ST/DN_2ND) starting from disengaged. Period
// manuals say up/down can itself set/engage cruise, so the first down may engage TACC and
// the second land in the decision window; if down does not engage on a given firmware, the
// double down instead arms comma briefly and a single pull completes it. For a bounded
// window after cruise engages neither system may steer through panda: camera ANGLE_CONTROL
// (1) latches factory at once, expiry latches comma only if armed, otherwise factory.
// The latch lasts until cruise disengages. Python mirrors this in carstate.py.
// OFF is the stock car: with cruise off the camera's steering and DAS_control are
// forwarded untouched and openpilot may transmit nothing at all, so stock
// Autopark, emergency lane keep and AEB see exactly the car Tesla built. The
// EPAS frame-source switch at cruise engagement is still capture-unproven.
// Stalk values/timing are DBC + manual evidence, not yet capture-proven on a 2014 car.
#define TESLA_HW1_MODE_OFF 0U
#define TESLA_HW1_MODE_PENDING 1U
#define TESLA_HW1_MODE_COMMA 2U
#define TESLA_HW1_MODE_FACTORY 3U
#define TESLA_HW1_MODE_BLOCKED 4U  // late/ambiguous factory command: neither steers until cruise off
#define TESLA_HW1_DECISION_WINDOW_US 1500000U
#define TESLA_HW1_DOUBLE_DOWN_WINDOW_US 1000000U
#define TESLA_HW1_ARM_WINDOW_US 10000000U

// BrakeMessage driverBrakeStatus has two named values (tesla_can.dbc VAL_ 522): 1 NOT_APPLIED,
// 2 APPLIED. 0 and 3 mean the brake module has no valid value; treated as not pressed, a
// silent brake module would read as "foot off". Upstream's HW1 port (opendbc PR #4130)
// makes the msg invalid instead. Only the HW1 rx checks use this hook.
static bool tesla_legacy_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == 0x20aU) {
    const uint8_t driver_brake_status = (msg->data[0] >> 2) & 0x03U;
    valid = (driver_brake_status == 1U) || (driver_brake_status == 2U);
  }
  return valid;
}

static void tesla_legacy_rx_hook(const CANPacket_t *msg) {
  const bool external_panda = safety_setup.tesla_legacy_external_panda;
  const uint32_t chassis_bus = safety_setup.tesla_legacy_chassis_bus;

  if ((safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_OFF) && safety.tesla_hw1_armed &&
      (safety_get_ts_elapsed(safety_ts, safety.tesla_hw1_arm_ts) >= TESLA_HW1_ARM_WINDOW_US)) {
    safety.tesla_hw1_armed = false;
  }
  if ((safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_PENDING) &&
      (safety_get_ts_elapsed(safety_ts, safety.tesla_hw1_cruise_start_ts) >= TESLA_HW1_DECISION_WINDOW_US)) {
    safety.tesla_hw1_driver_mode = safety.tesla_hw1_armed ? TESLA_HW1_MODE_COMMA : TESLA_HW1_MODE_FACTORY;
    safety.tesla_hw1_armed = false;
    if (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_FACTORY) {
      exit_controls();
    }
  }

  // Cruise stalk (STW_ACTN_RQ, car side). Down edges only count starting from disengaged
  // or in the decision window, so speed adjustments while driving never re-arm anything.
  if (safety_setup.tesla_legacy_hw1 && msg_matches(msg, 0x045U, 0U)) {
    const uint8_t stalk = msg->data[0] & 0x3FU;  // SpdCtrlLvr_Stat
    const bool down_now = (stalk == 32U) || (stalk == 8U);  // DN_1ST, DN_2ND
    if (down_now && !safety.tesla_hw1_down_prev && !safety.tesla_autopark &&
        ((safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_OFF) || (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_PENDING))) {
      if (safety.tesla_hw1_down_seen &&
          (safety_get_ts_elapsed(safety_ts, safety.tesla_hw1_last_down_ts) <= TESLA_HW1_DOUBLE_DOWN_WINDOW_US)) {
        safety.tesla_hw1_armed = true;
        safety.tesla_hw1_arm_ts = safety_ts;
        safety.tesla_hw1_down_seen = false;
      } else {
        safety.tesla_hw1_down_seen = true;
        safety.tesla_hw1_last_down_ts = safety_ts;
      }
    }
    safety.tesla_hw1_down_prev = down_now;
  }

  // Steering angle: (0.1 * val) - 819.2 in deg.
  if (!external_panda && msg_matches(msg, 0x370U, 0U)) {
    // Store it 1/10 deg to match steering request
    const int angle_meas_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x3FFFU, 8192);
    update_sample(&safety.angle_meas, angle_meas_new);

    const uint8_t hands_on_level = msg->data[4] >> 6;  // handsOnLevel
    const uint8_t eac_status = msg->data[6] >> 5;      // eacStatus
    const uint8_t eac_error_code = msg->data[2] >> 4;  // eacErrorCode

    // Disengage on normal user override, or if high angle rate fault from user overriding extremely quickly
    safety.steering_disengage = (hands_on_level >= 3U) || ((eac_status == 0U) && (eac_error_code == 9U));
  }

  // Vehicle speed (ESP_B: ESP_vehicleSpeed)
  if (!external_panda && msg_matches(msg, 0x155U, chassis_bus)) {
    // Vehicle speed: (0.01 * val) * KPH_TO_MS
    float speed = (float)GET_BYTES_BE(msg, 5, 2) * 0.01f * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);
  }

  // 2nd vehicle speed (DI_torque2: DI_vehicleSpeed), HW1. The angle limits scale with speed, so a
  // frozen or wrong ESP_B speed must not go unnoticed: exit controls if the drive inverter disagrees
  // by more than 2 m/s (speed_mismatch_check). Upstream's HW1 port does the same (opendbc PR #4130).
  if (safety_setup.tesla_legacy_hw1 && msg_matches(msg, 0x118U, 0U)) {
    // DI_vehicleSpeed: 16|12@1+ (0.05,-25) MPH, negative in reverse
    const uint32_t raw_di_speed = GET_BYTES_LE(msg, 2, 2) & 0xFFFU;
    const float di_speed = (((float)raw_di_speed * 0.05f) - 25.f) * 0.44704f;  // MPH to m/s
    speed_mismatch_check((di_speed < 0.f) ? -di_speed : di_speed);
  }

  // Gas pressed
  if ((external_panda || safety_setup.tesla_legacy_hw1) && msg_matches(msg, safety_setup.tesla_legacy_di_torque1_msg, 0U)) {
    safety.gas_pressed = msg->data[6] != 0U;
  }

  // Brake pressed
  if ((external_panda && msg_matches(msg, 0x1f8U, 0U)) ||
      (!external_panda && msg_matches(msg, 0x20aU, chassis_bus))) {
    safety.brake_pressed = ((msg->data[0] >> 2) & 0x03U) == 2U;
  }

  // Cruise
  if ((external_panda && msg_matches(msg, 0x256U, 0U)) ||
      (!external_panda && msg_matches(msg, 0x368U, chassis_bus))) {
    // Cruise state: DI_cruiseState is 4 bits on legacy (3 on Model 3/Y), so mask all of it.
    // 0x07 aliased undefined states 10/11/12/14/15 onto ENABLED/STANDSTILL/OVERRIDE/PRE_*,
    // letting panda allow controls for a cruise state carstate reads as not engaged.
    uint8_t cruise_state = (msg->data[1] >> 4) & 0x0FU;
    bool cruise_engaged = (cruise_state == 2U) ||  // ENABLED
                          (cruise_state == 3U) ||  // STANDSTILL
                          (cruise_state == 4U) ||  // OVERRIDE
                          (cruise_state == 6U) ||  // PRE_FAULT
                          (cruise_state == 7U);    // PRE_CANCEL
    safety.vehicle_moving = cruise_state != 3U;  // STANDSTILL
    cruise_engaged = cruise_engaged && !safety.tesla_autopark;
    if (safety_setup.tesla_legacy_hw1) {
      if (!cruise_engaged && (safety.tesla_hw1_driver_mode != TESLA_HW1_MODE_OFF)) {
        safety.tesla_hw1_driver_mode = TESLA_HW1_MODE_OFF;
        safety.tesla_hw1_armed = false;
        safety.tesla_hw1_down_seen = false;
      } else if (cruise_engaged && (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_OFF)) {
        safety.tesla_hw1_driver_mode = TESLA_HW1_MODE_PENDING;
        safety.tesla_hw1_cruise_start_ts = safety_ts;
      }
    }
    pcm_cruise_check(cruise_engaged);
  }

  // DAS_control
  if ((external_panda || safety_setup.tesla_legacy_hw1) && msg_matches(msg, safety_setup.tesla_legacy_das_control_msg, 2U)) {
    // "AEB_ACTIVE"
    safety.tesla_stock_aeb = (msg->data[2] & 0x03U) == 1U;

    if (safety_setup.tesla_legacy_hw1) {
      // Autopark/Summon state: on HW1 the camera commands it through DAS_accState
      uint8_t acc_state = msg->data[1] >> 4;  // DAS_accState
      bool tesla_autopark_now = (acc_state == 5U) ||   // APC_BACKWARD
                                (acc_state == 6U) ||   // APC_FORWARD
                                (acc_state == 7U) ||   // APC_COMPLETE
                                (acc_state == 11U);    // APC_SELFPARK_START

      tesla_latch_rising_edge(tesla_autopark_now, &safety.tesla_autopark_prev, &safety.tesla_autopark, safety.cruise_engaged_prev);
    }
  }

  // DAS_steeringControl
  if (!external_panda && msg_matches(msg, 0x488U, 2U)) {
    uint8_t steering_control_type = msg->data[2] >> 6;
    bool stock_lkas_now = steering_control_type == 2U;  // "LANE_KEEP_ASSIST"

    // Only consider rising edges while controls are not allowed
    tesla_latch_rising_edge(stock_lkas_now, &safety.tesla_stock_lkas_prev, &safety.tesla_stock_lkas, safety.controls_allowed);

    // Factory Autosteer wins the decision window. A type 1 only after comma latched is
    // ambiguous (slow double pull or late camera): never hand off mid-engagement and never
    // keep steering against the driver's command - neither system steers until cruise off.
    if (safety_setup.tesla_legacy_hw1 && (steering_control_type == 1U) && !safety.tesla_autopark &&
        (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_PENDING)) {
      safety.tesla_hw1_driver_mode = TESLA_HW1_MODE_FACTORY;
      safety.tesla_hw1_armed = false;
      exit_controls();
    } else if (safety_setup.tesla_legacy_hw1 && (steering_control_type == 1U) && !safety.tesla_autopark &&
               (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_COMMA)) {
      safety.tesla_hw1_driver_mode = TESLA_HW1_MODE_BLOCKED;
      exit_controls();
    }
  }
}

static bool tesla_legacy_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits TESLA_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10.f,
    .frequency = 50U,
  };

  // NOTE: based off TESLA_MODEL_S_HW3. FLAG_HW1 covers S and X, so safety stays at 15.0
  // even though S HW1's controller limits at its learned 14.0 (below safety, never above)
  const AngleSteeringParams TESLA_LEGACY_STEERING_PARAMS = {
    .slip_factor = -0.0005666493436310427f,  // calc_slip_factor(VM)
    .steer_ratio = 15.f,
    .wheelbase = 2.96f,
  };

  const LongitudinalLimits TESLA_LONG_LIMITS = {
    .max_accel = 425,       // 2 m/s^2
    .min_accel = 288,       // -3.48 m/s^2
    .inactive_accel = 375,  // 0. m/s^2
  };

  const bool external_panda = safety_setup.tesla_legacy_external_panda;
  bool violation = false;

  // Don't send any messages when Autopark is active (HW1; see the rx hook)
  if (safety.tesla_autopark) {
    violation = true;
  }

  // OFF and factory mode are completely passive (every openpilot TX is a violation,
  // inactive frames and cancels included); in the decision window only an inactive
  // steering frame may pass, never an angle command or DAS_control
  if (safety_setup.tesla_legacy_hw1 && ((safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_OFF) ||
                                        (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_FACTORY))) {
    violation = true;
  }
  if (safety_setup.tesla_legacy_hw1 && ((safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_PENDING) || (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_BLOCKED)) &&
      (msg->addr == safety_setup.tesla_legacy_das_control_msg)) {
    violation = true;
  }

  // Steering control: (0.1 * val) - 1638.35 in deg.
  if (!external_panda && (msg->addr == 0x488U)) {
    // We use 1/10 deg as a unit here
    int desired_angle = from_offset(GET_BYTES_BE(msg, 0, 2) & 0x7FFFU, 16384);
    uint8_t steer_control_type = msg->data[2] >> 6;
    bool steer_control_enabled = steer_control_type == 1U;  // ANGLE_CONTROL

    if (steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, TESLA_STEERING_LIMITS, TESLA_LEGACY_STEERING_PARAMS)) {
      violation = true;
    }

    bool valid_steer_control_type = (steer_control_type == 0U) ||  // NONE
                                    (steer_control_type == 1U);    // ANGLE_CONTROL
    if (!valid_steer_control_type) {
      violation = true;
    }

    if (safety.tesla_stock_lkas) {
      // Don't allow any steering commands when stock LKAS is active
      violation = true;
    }
    if (safety_setup.tesla_legacy_hw1 && ((safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_PENDING) || (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_BLOCKED)) && steer_control_enabled) {
      violation = true;
    }
  }

  // DAS_control: longitudinal control message
  if ((external_panda || safety_setup.tesla_legacy_hw1) && (msg->addr == safety_setup.tesla_legacy_das_control_msg)) {
    // No AEB events may be sent by openpilot
    uint8_t aeb_event = msg->data[2] & 0x03U;
    if (aeb_event != 0U) {
      violation = true;
    }

    // Don't send long/cancel messages when the stock AEB system is active
    if (safety.tesla_stock_aeb) {
      violation = true;
    }

    uint32_t raw_accel_max = (GET_BYTES_LE(msg, 5, 2) >> 4) & 0x1FFU;
    uint32_t raw_accel_min = (GET_BYTES_LE(msg, 4, 2) >> 3) & 0x1FFU;
    const uint32_t inactive_accel = (uint32_t)TESLA_LONG_LIMITS.inactive_accel;

    if (safety_setup.tesla_legacy_hw1) {
      // HW1-only DAS_control (0x2b9, tesla_can.dbc) field validation. HW2/HW3 longitudinal
      // runs on the external panda without a LONG_CONTROL flag, so it keeps the checks below.
      // Little-endian layout: DAS_setSpeed 0|12 (0.1 kph), DAS_accState 12|4,
      // DAS_aebEvent 16|2, DAS_jerkMin 18|9 (0.03 m/s^3, -15.232), DAS_jerkMax 27|8 (0.059 m/s^3),
      // DAS_accelMin 35|9, DAS_accelMax 44|9, counter 53|3, checksum 56|8 (counter/checksum unchecked).
      const uint32_t raw_set_speed = GET_BYTES_LE(msg, 0, 2) & 0xFFFU;
      const uint8_t acc_state = msg->data[1] >> 4;
      const uint32_t raw_jerk_min = (GET_BYTES_LE(msg, 2, 2) >> 2) & 0x1FFU;
      const uint32_t raw_jerk_max = (GET_BYTES_LE(msg, 3, 2) >> 3) & 0xFFU;

      // Only ACC_ON or the silent cancel may ever be sent: no ACC_HOLD, self-park or fault states
      if ((acc_state != 4U) && (acc_state != 13U)) {  // ACC_ON, ACC_CANCEL_GENERIC_SILENT
        violation = true;
      }
      // A cancel never carries actuation, and without the longitudinal opt-in cancel is all there is
      if ((acc_state == 13U) || !safety_setup.tesla_legacy_longitudinal) {
        if ((acc_state != 13U) || (raw_accel_max != inactive_accel) || (raw_accel_min != inactive_accel)) {
          violation = true;
        }
      }
      if (raw_set_speed > 1450U) {  // 145 kph, V_CRUISE_MAX
        violation = true;
      }
      // Jerk limits within the +/-4.9 m/s^3 the car port sends, at DBC quantization:
      // jerkMin raw 344 = -4.912 (packed -4.9) to 508 = 0.008 (packed 0), jerkMax raw 83 = 4.897
      if ((raw_jerk_min < 344U) || (raw_jerk_min > 508U) || (raw_jerk_max > 83U)) {
        violation = true;
      }
    }

    // Prevent both acceleration from being negative, as this could cause the car to reverse after coming to standstill
    if ((raw_accel_max < inactive_accel) && (raw_accel_min < inactive_accel)) {
      violation = true;
    }

    // Don't allow any acceleration limits above the safety limits
    const bool max_accel_violation = longitudinal_accel_checks((int)raw_accel_max, TESLA_LONG_LIMITS);
    const bool min_accel_violation = longitudinal_accel_checks((int)raw_accel_min, TESLA_LONG_LIMITS);
    violation = violation || max_accel_violation || min_accel_violation;
  }

  return !violation;
}

static bool tesla_legacy_fwd_hook(int bus_num, int addr) {
  const bool external_panda = safety_setup.tesla_legacy_external_panda;
  const bool hw1 = safety_setup.tesla_legacy_hw1;
  bool block_msg = false;

  // Stock Autopark keeps its own steering and longitudinal: block nothing while it runs
  if ((bus_num == 2) && !safety.tesla_autopark) {
    // APS_eacMonitor
    if (!external_panda && !hw1 && (addr == 0x27d)) {
      block_msg = true;
    }

    // DAS_steeringControl: on HW1 forwarded in OFF (the stock car, Autopark initiation
    // and emergency lane keep included) and factory, blocked in pending/comma/blocked.
    // Stock LKAS is always forwarded; HW2/HW3 keep the old blocking (hw1 is false).
    if (!external_panda && (addr == 0x488) && !safety.tesla_stock_lkas &&
        !(hw1 && ((safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_OFF) ||
                  (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_FACTORY)))) {
      block_msg = true;
    }

    // DAS_control: on HW1 without the longitudinal opt-in the stock message is always
    // forwarded, so stock TACC (and stock AEB) keeps working under openpilot steering,
    // like modern Tesla. openpilot may still inject a cancel in comma mode (the car port
    // only sends one when cruise must be cancelled, with the stock counter + 1 so the DI
    // takes it over the forwarded frame). With the opt-in the stock message is replaced
    // only while comma is latched, and forwarded again once an AEB_ACTIVE frame has been
    // received: whether that first AEB frame itself is forwarded depends on rx/fwd hook
    // ordering in panda firmware, which is unproven here, so it may be lost.
    if ((external_panda || (hw1 && safety_setup.tesla_legacy_longitudinal &&
                             (safety.tesla_hw1_driver_mode == TESLA_HW1_MODE_COMMA))) &&
        (addr == (int)safety_setup.tesla_legacy_das_control_msg) && !safety.tesla_stock_aeb) {
      block_msg = true;
    }
  }

  return block_msg;
}

static safety_config tesla_legacy_init(uint16_t param) {
  const uint16_t TESLA_FLAG_LONGITUDINAL_CONTROL = 1;
  const uint16_t TESLA_FLAG_EXTERNAL_PANDA = 4;
  const uint16_t TESLA_FLAG_HW1 = 8;
  const uint16_t TESLA_FLAG_HW2 = 16;
  const uint16_t TESLA_FLAG_HW3 = 32;

  const bool external_panda = GET_FLAG(param, TESLA_FLAG_EXTERNAL_PANDA);
  const bool hw1 = GET_FLAG(param, TESLA_FLAG_HW1);
  const bool hw2 = GET_FLAG(param, TESLA_FLAG_HW2);
  const bool hw3 = GET_FLAG(param, TESLA_FLAG_HW3);

  safety_setup.tesla_legacy_external_panda = external_panda;
  safety_setup.tesla_legacy_hw1 = hw1;
  // Longitudinal opt-in is HW1-only and, like modern Tesla alpha longitudinal, debug builds only.
  // A release panda therefore stays cancel-only with stock TACC forwarded, whatever the param says.
  safety_setup.tesla_legacy_longitudinal = false;
#ifdef ALLOW_DEBUG
  safety_setup.tesla_legacy_longitudinal = hw1 && GET_FLAG(param, TESLA_FLAG_LONGITUDINAL_CONTROL);
#else
  SAFETY_UNUSED(TESLA_FLAG_LONGITUDINAL_CONTROL);
#endif
  // Assume Autopark on HW1 startup until the camera's DAS_control (25 Hz) says otherwise,
  // so starting up during Autopark doesn't fault it. Like modern Tesla.
  safety.tesla_autopark = hw1;
  safety.tesla_hw1_driver_mode = TESLA_HW1_MODE_OFF;
  safety_setup.tesla_legacy_chassis_bus = 0U;
  safety_setup.tesla_legacy_di_torque1_msg = 0x106U;
  safety_setup.tesla_legacy_das_control_msg = external_panda ? 0x2bfU : 0x2b9U;

  static const CanMsg TESLA_TX_LEGACY_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},  // APS_eacMonitor
  };

  static const CanMsg TESLA_LEGACY_PT_MSGS[] = {
    {0x2bf, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_control
  };

  static const CanMsg TESLA_TX_LEGACY_HW1_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = false},                                   // DAS_control (for cancel, stock is forwarded)
  };

  static const CanMsg TESLA_TX_LEGACY_HW1_LONG_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_control
  };

  safety_config ret;
  if (external_panda && (hw3 || hw2)) {
    static const RxCheck tesla_legacy_pt_rx_checks[] = {
      {.msg = {{0x106, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // DI_torque1
      {.msg = {{0x1f8, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // BrakeMessage
      {.msg = {{0x2bf, 2, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_control
      {.msg = {{0x256, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
    };
    ret = BUILD_SAFETY_CFG(tesla_legacy_pt_rx_checks, TESLA_LEGACY_PT_MSGS);
  } else if (hw3) {
    static const RxCheck tesla_legacy_hw3_rx_checks[] = {
      {.msg = {{0x370, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // EPAS_sysStatus (100hz)
      {.msg = {{0x155, 1, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // ESP_private1
      {.msg = {{0x20a, 1, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // BrakeMessage
      {.msg = {{0x368, 1, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
      {.msg = {{0x488, 2, 4, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_steeringControl
    };
    safety_setup.tesla_legacy_chassis_bus = 1U;
    ret = BUILD_SAFETY_CFG(tesla_legacy_hw3_rx_checks, TESLA_TX_LEGACY_MSGS);
  } else if (hw1) {
    static const RxCheck tesla_legacy_hw1_rx_checks[] = {
      {.msg = {{0x108, 0, 8, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // DI_torque1
      {.msg = {{0x2b9, 2, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_control
      {.msg = {{0x370, 0, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // EPAS_sysStatus (25hz)
      {.msg = {{0x155, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // ESP_private1
      {.msg = {{0x20a, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},                                // BrakeMessage, status 1 or 2 only
      {.msg = {{0x368, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
      {.msg = {{0x488, 2, 4, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_steeringControl
      {.msg = {{0x045, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // STW_ACTN_RQ (rate unproven)
      {.msg = {{0x118, 0, 6, 100U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},  // DI_torque2 (2nd speed; 100 Hz per PR #4130's route)
    };
    safety_setup.tesla_legacy_di_torque1_msg = 0x108U;
    if (safety_setup.tesla_legacy_longitudinal) {
      ret = BUILD_SAFETY_CFG(tesla_legacy_hw1_rx_checks, TESLA_TX_LEGACY_HW1_LONG_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(tesla_legacy_hw1_rx_checks, TESLA_TX_LEGACY_HW1_MSGS);
    }
  } else {
    // Default case: HW2
    static const RxCheck tesla_legacy_hw2_rx_checks[] = {
      {.msg = {{0x370, 0, 8, 25U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // EPAS_sysStatus (25hz)
      {.msg = {{0x155, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // ESP_private1
      {.msg = {{0x20a, 0, 8, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // BrakeMessage
      {.msg = {{0x368, 0, 8, 10U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DI_state
      {.msg = {{0x488, 2, 4, 50U, .ignore_quality_flag = true, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},   // DAS_steeringControl
    };
    ret = BUILD_SAFETY_CFG(tesla_legacy_hw2_rx_checks, TESLA_TX_LEGACY_MSGS);
  }
  return ret;
}

static const safety_hooks tesla_legacy_hooks = {
  .init = tesla_legacy_init,
  .rx = tesla_legacy_rx_hook,
  .tx = tesla_legacy_tx_hook,
  .fwd = tesla_legacy_fwd_hook,
  .get_quality_flag_valid = tesla_legacy_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_TESLA_LEGACY_H
