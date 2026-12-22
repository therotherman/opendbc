#ifndef SAFETY_MODES_TESLA_PREAP_H
#define SAFETY_MODES_TESLA_PREAP_H

// Pre-Autopilot Tesla Model S (2012-2014), selected by SAFETY_TESLA param
// flag 32 (TESLA_FLAG_PREAP) so no new SafetyModel enum value is needed.
// Prior art / credit: Tinkla (Boggyver), NotAutopilot, and BogPilot's
// bogpilot-1.0-testing pre-AP port. This implementation was written and
// verified independently against the 1.0 safety framework; see
// PREAP-1.0-PORT.md for what was adopted vs kept.
//
// Standalone safety mode for Pre-AP Model S: no Autopilot ECU, no harness
// relay, panda connects directly to the car's CAN bus (party bus 0, optional
// Bosch radar on bus 1, optional comma pedal interceptor on bus 0 or 2).
// Successor to the Tinkla/NotAutopilot pre-AP safety code.
//
// check_relay=false / disable_static_blocking=true on TX messages: there is
// no relay and no stock ECU to detect, so relay-malfunction detection would
// permanently block all TX. Forwarding (0<->2) is blocked in the fwd hook.
//
// All mutable state lives in SafetyState/SafetySetup (the dual A/B copies);
// there are no writable file-scope globals (see tests/test_globals.py).
// controls_allowed is only written via enter_controls()/exit_controls().
//
// GTW radar emulation (rx_all): the Bosch radar expects gateway-translated
// frames on bus 1. rx_all sees every RX frame, re-addresses/patches a fixed
// table of bus-0 frames and transmits them on bus 1 with skip_tx_hook=true.
// That bypass is gated, never ungated: it only fires when ALL of these hold:
//   - PREAP_FLAG_RADAR_EMULATION safety param flag is set,
//   - ignition is on (GTW_status 0x348 GTW_driveRailReq, counter-validated),
//   - no relay malfunction,
//   - source is bus 0, address+length exactly match the fixed table,
//   - destination is the fixed bus-1 address from the same table.
// The decision is computed in both safety copies (state stays identical);
// the actual can_send only happens in the primary copy so frames are not
// transmitted twice.
//
// RX checksum/counter: EPAS_sysStatus (0x370) checksum+counter are enforced.
// Other RX messages still ignore checksum/counter (algorithms not verified
// across pre-AP firmware; do not invent them). Verify 0x370 on-car: if a
// firmware variant's checksum differs, controls will exit on EPAS frames.

#include "opendbc/safety/declarations.h"

// Forward declarations for panda firmware CAN send (defined in can_common.h)
#if defined(STM32H7) || defined(STM32F4)
void can_send(CANPacket_t *to_push, uint8_t bus_number, bool skip_tx_hook);
void can_set_checksum(CANPacket_t *packet);
#endif

// Safety param flags (match opendbc/car/tesla/preap/interface.py)
#define TESLA_FLAG_PREAP                  32U
#define PREAP_FLAG_ENABLE_PEDAL           1U
#define PREAP_FLAG_RADAR_EMULATION        2U
#define PREAP_FLAG_RADAR_BEHIND_NOSECONE  4U
#define PREAP_FLAG_STALK_ACC              8U

#define PREAP_CANCEL_ECHO_WINDOW_US 600000U  // 600ms
#define PREAP_GEAR_FRESH_US         500000U  // engage needs Drive seen within 500ms
#define PREAP_GEAR_DRIVE            4         // DI_gear DI_GEAR_D
#define PREAP_GEAR_INVALID          0         // DI_gear DI_GEAR_INVALID (init: unknown, not Drive)

// Read 4 bytes little-endian, zero-filling past the actual frame length so
// short frames (e.g. ESP_115h, 6 bytes) never read stale buffer bytes.
static uint32_t preap_get_bytes_le(const CANPacket_t *msg, int start) {
  uint32_t ret = 0U;
  const int len = (int)GET_LEN(msg);
  for (int i = 0; i < 4; i++) {
    if ((start + i) < len) {
      ret |= ((uint32_t)msg->data[start + i]) << ((uint32_t)i * 8U);
    }
  }
  return ret;
}

static void preap_word_to_bytes(uint8_t *dst, uint32_t src) {
  dst[0] = (uint8_t)(src & 0xFFU);
  dst[1] = (uint8_t)((src >> 8U) & 0xFFU);
  dst[2] = (uint8_t)((src >> 16U) & 0xFFU);
  dst[3] = (uint8_t)((src >> 24U) & 0xFFU);
}

// ============================================
// Checksum and counter
// ============================================

static uint8_t tesla_preap_get_counter(const CANPacket_t *msg) {
  uint8_t counter = 0U;
  if (msg->addr == 0x370U) {
    counter = msg->data[6] & 0x0FU;  // EPAS_sysStatusCounter
  }
  return counter;
}

static uint32_t tesla_preap_get_checksum(const CANPacket_t *msg) {
  uint32_t checksum = 0U;
  if (msg->addr == 0x370U) {
    checksum = msg->data[7];  // EPAS_sysStatusChecksum
  } else if (msg->addr == 0x488U) {
    checksum = msg->data[3];  // DAS_steeringControlChecksum
  }
  return checksum;
}

static uint32_t tesla_preap_compute_checksum(const CANPacket_t *msg) {
  // Tesla byte-sum checksum: address bytes + all data bytes except checksum byte
  int checksum_byte = -1;
  if (msg->addr == 0x370U) {
    checksum_byte = 7;
  } else if (msg->addr == 0x488U) {
    checksum_byte = 3;
  }
  uint32_t chksum = 0U;
  if (checksum_byte != -1) {
    chksum = (uint32_t)(msg->addr & 0xFFU) + (uint32_t)((msg->addr >> 8U) & 0xFFU);
    const int len = (int)GET_LEN(msg);
    for (int i = 0; i < len; i++) {
      if (i != checksum_byte) {
        chksum += msg->data[i];
      }
    }
    chksum &= 0xFFU;
  }
  return chksum;
}

// CRC-8 (poly 0x1D, init 0xFF, xorout 0xFF) for steering angle re-addressing
static int preap_compute_crc8(uint32_t lo, uint32_t hi, int msg_len) {
  uint8_t crc = 0xFFU;
  for (int x = 0; x < msg_len; x++) {
    const uint8_t v = (x <= 3) ? (uint8_t)((lo >> (x * 8)) & 0xFFU) : (uint8_t)((hi >> ((x - 4) * 8)) & 0xFFU);
    crc = crc8_update(crc, v, 0x1DU);
  }
  return (int)(crc ^ 0xFFU);
}

static uint8_t preap_byte_sum_checksum(const CANPacket_t *pkt) {
  uint32_t chksum = (uint32_t)(pkt->addr & 0xFFU) + (uint32_t)((pkt->addr >> 8U) & 0xFFU);
  const int len = (int)GET_LEN(pkt);
  for (int i = 0; i < (len - 1); i++) {
    chksum += pkt->data[i];
  }
  return (uint8_t)(chksum & 0xFFU);
}

// ============================================
// GTW emulation (rx_all)
// ============================================

// Transmit one gateway frame on bus 1. Both copies record the decision;
// only the primary copy actually sends (skip_tx_hook is gated by the caller).
static void preap_gtw_send(CANPacket_t *pkt) {
  safety.tesla_preap_gtw_tx_count += 1U;
  safety.tesla_preap_gtw_last_addr = pkt->addr;
#if defined(STM32H7) || defined(STM32F4)
  if (safety_is_primary_copy()) {
    can_set_checksum(pkt);
    can_send(pkt, 1U, true);
  }
#else
  (void)pkt;
#endif
}

static void preap_radar_readdr(const CANPacket_t *src, uint16_t new_addr) {
  CANPacket_t pkt = {.bus = 1U, .addr = new_addr, .data_len_code = src->data_len_code, .extended = src->extended};
  const int len = (int)GET_LEN(src);
  for (int i = 0; i < len; i++) {
    pkt.data[i] = src->data[i];
  }
  preap_gtw_send(&pkt);
}

static void tesla_preap_rx_all_hook(const CANPacket_t *msg) {
  if (!safety_setup.tesla_preap) {
    return;  // modern Tesla safety mode: no gateway emulation
  }
  // Ignition: GTW_status (0x348) GTW_driveRailReq = byte0 bit0, counter is
  // the low nibble of byte 6 (GTW_statusCounter). Only trust sequential
  // counters, same as ignition.h. Tracked regardless of radar flag so the
  // gate is already correct if the flag is set.
  if (msg_matches(msg, 0x348U, 0U, 8U)) {
    const uint8_t counter = msg->data[6] & 0x0FU;
    if (safety.tesla_preap_ignition_counter_seen &&
        (counter == (uint8_t)((safety.tesla_preap_ignition_counter_prev + 1U) % 16U))) {
      safety.tesla_preap_ignition = (msg->data[0] & 0x01U) != 0U;
    }
    safety.tesla_preap_ignition_counter_prev = counter;
    safety.tesla_preap_ignition_counter_seen = true;
  }

  if (!safety_setup.tesla_preap_radar_emulation || !safety.tesla_preap_ignition || safety.relay_malfunction) {
    return;
  }

  // Radar status tracking (bus 1, informational only)
  if (msg->bus == 1U) {
    if ((msg->addr == 0x631U) && (safety.tesla_preap_radar_status == 0)) {
      safety.tesla_preap_radar_status = 1;
    }
    if ((msg->addr == 0x300U) && (safety.tesla_preap_radar_status == 1)) {
      safety.tesla_preap_radar_status = 2;
    }
    return;
  }
  if (msg->bus != 0U) {
    return;
  }

  const int len = (int)GET_LEN(msg);
  switch (msg->addr) {
    // Group A: simple re-addresses (source lengths from DBC/fingerprint)
    case 0x45U:  if (len == 8) { preap_radar_readdr(msg, 0x219U); } break;  // STW_ACTN_RQ
    case 0x108U: if (len == 8) { preap_radar_readdr(msg, 0x109U); } break;  // DI_torque1
    case 0x145U: if (len == 8) { preap_radar_readdr(msg, 0x149U); } break;  // ESP_145h
    case 0x20AU: if (len == 8) { preap_radar_readdr(msg, 0x159U); } break;  // BrakeMessage -> ESP_C
    case 0x308U: if (len == 8) { preap_radar_readdr(msg, 0x209U); } break;  // GTW_odo
    case 0x30AU: if (len == 8) { preap_radar_readdr(msg, 0x2D9U); } break;  // BC_status
    case 0x405U: if (len == 8) { preap_radar_readdr(msg, 0x2B9U); } break;  // VIP_405HS

    // Group B: GTW_carConfig (0x398) -> 0x2A9 with bitfield patching
    case 0x398U: {
      if (len == 8) {
        CANPacket_t pkt = {.bus = 1U, .addr = 0x2A9U, .data_len_code = msg->data_len_code, .extended = msg->extended};
        uint32_t lo = preap_get_bytes_le(msg, 0);
        uint32_t hi = preap_get_bytes_le(msg, 4);
        lo = (lo & 0xFFFFF33FU) | 0x100U | 0x440U;  // country=US, radar_type=Bosch
        hi = (hi & 0xCFFF0F0FU) | 0x10000000U |
             ((uint32_t)safety_setup.tesla_preap_radar_position << 4U) |
             ((uint32_t)safety_setup.tesla_preap_radar_epas_type << 12U);
        preap_word_to_bytes(&pkt.data[0], lo);
        preap_word_to_bytes(&pkt.data[4], hi);
        pkt.data[7] = preap_byte_sum_checksum(&pkt);
        preap_gtw_send(&pkt);
      }
      break;
    }

    // Group B: STW_ANGLHP_STAT (0x0E) -> 0x199 with SNA replacement
    case 0x0EU: {
      if (len == 8) {
        CANPacket_t pkt = {.bus = 1U, .addr = 0x199U, .data_len_code = msg->data_len_code, .extended = msg->extended};
        uint32_t lo = preap_get_bytes_le(msg, 0);
        uint32_t hi = preap_get_bytes_le(msg, 4);
        if (((lo >> 16U) & 0xFF3FU) == 0xFF3FU) {
          lo = (lo & 0x00C0FFFFU) | (0x0020U << 16U);
          hi = (hi & 0x00FFFFF0U) | 0x00000004U;  // force DELPHI sensor ID
          const int crc = preap_compute_crc8(lo, hi, 7);
          hi |= ((uint32_t)crc << 24U);
        }
        preap_word_to_bytes(&pkt.data[0], lo);
        preap_word_to_bytes(&pkt.data[4], hi);
        preap_gtw_send(&pkt);
      }
      break;
    }

    // Group C: ESP_115h (0x115, 6 bytes) -> 0x129 + synthetic DI_espControl (0x1A9)
    case 0x115U: {
      if (len == 6) {
        preap_radar_readdr(msg, 0x129U);
        const uint32_t hi_src = preap_get_bytes_le(msg, 4);
        const int counter = (int)((hi_src & 0xF0U) >> 4U) & 0x0F;
        const uint32_t syn_lo = 0x000C0000U | ((uint32_t)counter << 28U);
        const int cksm = (0x38 + 0x0C + (counter << 4)) & 0xFF;
        CANPacket_t pkt = {.bus = 1U, .addr = 0x1A9U, .data_len_code = 5U};
        preap_word_to_bytes(&pkt.data[0], syn_lo);
        preap_word_to_bytes(&pkt.data[4], (uint32_t)cksm);
        preap_gtw_send(&pkt);
      }
      break;
    }

    // Group C: DI_torque2 (0x118, 6 bytes) -> 0x119 + synthetic ESP_wheelSpeeds (0x169)
    case 0x118U: {
      if (len == 6) {
        preap_radar_readdr(msg, 0x119U);
        const uint32_t lo = preap_get_bytes_le(msg, 0);
        const int ws_counter = (int)(preap_get_bytes_le(msg, 4) & 0x0FU);
        const int raw_speed = (int)((0xFFF0000U & lo) >> 16U);
        int speed;
        if (raw_speed == 0xFFF) {
          speed = 0x1FFF;
        } else {
          const int mph_x100 = raw_speed * 5 - 2500;
          const int kph_x100 = mph_x100 * 1609 / 1000;
          speed = (kph_x100 < 0) ? 0 : ((kph_x100 / 4) & 0x1FFF);
        }
        const uint32_t ws_lo = (uint32_t)(speed | (speed << 13) | (speed << 26));
        uint32_t ws_hi = (uint32_t)((speed >> 6) | (speed << 7) | (ws_counter << 20)) & 0x00FFFFFFU;
        int ws_cksm = 0x76;
        ws_cksm = (ws_cksm + (int)(ws_lo & 0xFFU) + (int)((ws_lo >> 8U) & 0xFFU) +
                   (int)((ws_lo >> 16U) & 0xFFU) + (int)((ws_lo >> 24U) & 0xFFU)) & 0xFF;
        ws_cksm = (ws_cksm + (int)(ws_hi & 0xFFU) + (int)((ws_hi >> 8U) & 0xFFU) +
                   (int)((ws_hi >> 16U) & 0xFFU)) & 0xFF;
        ws_hi |= ((uint32_t)ws_cksm << 24U);
        CANPacket_t pkt = {.bus = 1U, .addr = 0x169U, .data_len_code = 8U};
        preap_word_to_bytes(&pkt.data[0], ws_lo);
        preap_word_to_bytes(&pkt.data[4], ws_hi);
        preap_gtw_send(&pkt);
      }
      break;
    }

    default: break;
  }
}

// ============================================
// RX hook (whitelisted messages only)
// ============================================

static void tesla_preap_rx_hook(const CANPacket_t *msg) {
  // Pedal interceptor GAS_SENSOR (0x552), bus 0 or 2 depending on wiring.
  // First bus seen wins; TX is restricted to that bus in the tx hook.
  // Gas threshold 650 raw from real pre-AP drive data (rest noise p99.9=602,
  // real press p10=607); Python DI_pedalPos is primary, this is a backstop.
  if (safety_setup.tesla_preap_enable_pedal && (msg->addr == 0x552U)) {
    if (safety.tesla_preap_pedal_can == -1) {
      safety.tesla_preap_pedal_can = (int)msg->bus;
    }
    if ((int)msg->bus == safety.tesla_preap_pedal_can) {
      const int pedal_val = ((int)msg->data[0] << 8) | (int)msg->data[1];
      safety.gas_pressed = pedal_val > 650;
    }
    return;
  }
  if (msg->bus != 0U) {
    return;
  }

  // EPAS_sysStatus (0x370): steering angle, hands-on level, disengage
  if (msg->addr == 0x370U) {
    const int angle_meas_new = (int)((((uint32_t)msg->data[4] & 0x3FU) << 8U) | msg->data[5]) - 8192;
    update_sample(&safety.angle_meas, angle_meas_new);

    const int hands_on_level = (int)msg->data[4] >> 6;
    const int eac_status = (int)msg->data[6] >> 5;
    const int eac_error_code = (int)msg->data[2] >> 4;

    // Disengage on hands-on override or EPAS rejecting steering commands
    // (error 6/7/8 = angle/rate validators, 9 = safety layer).
    const bool epas_rejecting = (eac_status == 0) && (eac_error_code >= 6) && (eac_error_code <= 9);
    safety.steering_disengage = (hands_on_level >= 3) || epas_rejecting;
    if (safety.steering_disengage && !safety.tesla_preap_steering_disengage_prev) {
      // Re-arm: reset cruise_engaged_prev so the next stalk pull is a
      // clean rising edge for enter_controls().
      pcm_cruise_check(false);
    }
    safety.tesla_preap_steering_disengage_prev = safety.steering_disengage;
  }

  // ESP_B (0x155): vehicle speed / moving
  if (msg->addr == 0x155U) {
    const float speed = ((float)(((uint32_t)msg->data[5] << 8U) | msg->data[6]) * 0.01f) * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);
    safety.vehicle_moving = speed > (0.5f * KPH_TO_MS);
  }

  // DI_torque1 (0x108): gas from DI_pedalPos (byte 6, 0.4%/unit; >2% = raw>5,
  // matching Python PEDAL_DI_PRESSED) when no pedal interceptor is fitted.
  if ((msg->addr == 0x108U) && !safety_setup.tesla_preap_enable_pedal) {
    safety.gas_pressed = msg->data[6] > 5U;
  }

  // BrakeMessage (0x20A): brake does not drop lateral controls on pre-AP
  // (stock cruise cancels itself on brake; pedal/stalk-ACC longitudinal
  // brake handling is in the Python engagement FSM). Keep brake_pressed
  // false so generic_rx_checks does not exit controls on brake alone.
  if (msg->addr == 0x20AU) {
    safety.brake_pressed = false;
  }

  // DI_state (0x368): cruise state for stalk-ACC TX gating + standstill
  if (msg->addr == 0x368U) {
    const int cruise_state = ((int)msg->data[1] >> 4) & 0x0F;
    safety.tesla_preap_di_cruise_state = cruise_state;
    if (cruise_state == 3) {  // STANDSTILL
      safety.vehicle_moving = false;
    }
  }

  // DI_torque2 (0x118): gear. Init is unknown (not Drive); leaving Drive
  // (including to invalid/SNA) exits controls.
  if (msg->addr == 0x118U) {
    safety.tesla_preap_gear = ((int)msg->data[1] >> 4) & 0x07;
    safety.tesla_preap_gear_seen = true;
    safety.tesla_preap_gear_ts = microsecond_timer_get();
    if (safety.tesla_preap_gear != PREAP_GEAR_DRIVE) {
      pcm_cruise_check(false);  // also re-arms cruise_engaged_prev for next pull
    }
  }

  // GTW_carState (0x318): doors
  if (msg->addr == 0x318U) {
    const int d_fl = ((int)msg->data[1] >> 4) & 0x03;
    const int d_fr = ((int)msg->data[1] >> 6) & 0x03;
    const int d_rl = ((int)msg->data[2] >> 6) & 0x03;
    const int d_rr = ((int)msg->data[3] >> 5) & 0x03;
    const int d_ft = ((int)msg->data[6] >> 2) & 0x03;
    const int d_tr = ((int)msg->data[5] >> 6) & 0x03;
    safety.tesla_preap_doors_open = (d_fl == 1) || (d_fr == 1) || (d_rl == 1) ||
                                    (d_rr == 1) || (d_ft == 1) || (d_tr == 1);
    safety.tesla_preap_doors_seen = true;
    if (safety.tesla_preap_doors_open) {
      pcm_cruise_check(false);
    }
  }

  // STW_ACTN_RQ (0x45): stalk engagement with echo-filtered cancel.
  // MC_STW_ACTN_RQ counter (byte 6 low nibble) dedupes retransmitted/echo
  // frames: a frame with the same counter as the previous one is not a new
  // driver action. Engage only on the lever transition into RWD so holding
  // the stalk does not keep extending the cancel echo window. Cancel frames
  // with a fresh counter are honored after the 600ms echo window (a held
  // cancel therefore cancels once the window passes).
  if (msg->addr == 0x45U) {
    const uint8_t counter = msg->data[6] & 0x0FU;
    const int lever = (int)msg->data[0] & 0x3F;
    const bool new_counter = !safety.tesla_preap_stalk_counter_seen ||
                             (counter != safety.tesla_preap_stalk_counter_prev);
    if (new_counter) {
      const uint32_t now_us = microsecond_timer_get();
      if ((lever == 2) && (safety.tesla_preap_stalk_lever_prev != 2)) {  // RWD pull = enable
        const bool gear_fresh_drive = safety.tesla_preap_gear_seen &&
                                      (safety.tesla_preap_gear == PREAP_GEAR_DRIVE) &&
                                      (safety_get_ts_elapsed(now_us, safety.tesla_preap_gear_ts) < PREAP_GEAR_FRESH_US);
        if (gear_fresh_drive && safety.tesla_preap_doors_seen && !safety.tesla_preap_doors_open) {
          // A fresh pull transition is a new engage request even if a
          // previous exit (heartbeat, rx lag) left cruise_engaged_prev set.
          pcm_cruise_check(false);
          pcm_cruise_check(true);
          safety.tesla_preap_last_stalk_engage_us = now_us;
        }
      } else if (lever == 1) {  // FWD push = cancel
        if (safety_get_ts_elapsed(now_us, safety.tesla_preap_last_stalk_engage_us) > PREAP_CANCEL_ECHO_WINDOW_US) {
          pcm_cruise_check(false);
        }
      }
      safety.tesla_preap_stalk_lever_prev = lever;
    }
    safety.tesla_preap_stalk_counter_prev = counter;
    safety.tesla_preap_stalk_counter_seen = true;
  }
}

// ============================================
// TX hook
// ============================================

static bool tesla_preap_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits PREAP_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10.0f,
    .frequency = 50U,
  };
  // Same platform as HW1/HW2/HW3 Model S: mass-normalized vehicle model,
  // wheelbase 2.960 m, steer ratio 15.0. Must match the Python limiter.
  const AngleSteeringParams PREAP_STEERING_PARAMS = {
    .slip_factor = -0.0005666f,
    .steer_ratio = 15.0f,
    .wheelbase = 2.96f,
  };

  bool violation = false;

  if (msg->addr == 0x488U) {  // DAS_steeringControl, bus 0 only
    const int raw_angle_can = (int)((((uint32_t)msg->data[0] & 0x7FU) << 8U) | msg->data[1]);
    const int desired_angle = raw_angle_can - 16384;
    const int steer_control_type = (int)msg->data[2] >> 6;
    const bool steer_control_enabled = steer_control_type == 1;
    if (msg->bus != 0U) {
      violation = true;
    }
    if (steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, PREAP_STEERING_LIMITS, PREAP_STEERING_PARAMS)) {
      violation = true;
    }
    if ((steer_control_type != 0) && (steer_control_type != 1)) {
      violation = true;
    }
  } else if (msg->addr == 0x214U) {  // EPB_epasControl: EAC allow
    const int epas_control_type = (int)msg->data[0] & 0x07;  // EPB_epasEACAllow
    if (msg->bus != 0U) {
      violation = true;
    }
    if (epas_control_type > 1) {
      violation = true;
    }
    // Enabling EPAS external angle control requires controls_allowed;
    // disabling (mode 0) is always allowed.
    if ((epas_control_type == 1) && !safety.controls_allowed) {
      violation = true;
    }
  } else if (msg->addr == 0x45U) {  // STW_ACTN_RQ stalk spoof, bus 0 only
    // CANCEL (1) always allowed. SET_ACCEL (16) engage spoof only while
    // controls allowed; as a +1 speed step (cruise ENABLED) it also needs
    // the stalk-ACC flag. DECEL 1-unit (32) is a speed step: stalk-ACC
    // flag + controls + cruise ENABLED + 200ms rate limit. 5-unit detents
    // (4/8) and MAIN (2) spoofs are never allowed.
    const int lever = (int)msg->data[0] & 0x3F;
    const bool is_speed_step = (lever == 32) || (lever == 8) || (lever == 4) ||
                               ((lever == 16) && (safety.tesla_preap_di_cruise_state == 2));
    if (msg->bus != 0U) {
      violation = true;
    } else if (lever == 1) {
      // cancel: always allowed
    } else if ((lever == 16) && !is_speed_step) {
      if (!safety.controls_allowed) {
        violation = true;
      }
    } else if (is_speed_step) {
      const uint32_t now_us = microsecond_timer_get();
      if (!safety_setup.tesla_preap_stalk_acc || !safety.controls_allowed ||
          (safety.tesla_preap_di_cruise_state != 2) || (lever == 8) || (lever == 4) ||
          (safety_get_ts_elapsed(now_us, safety.tesla_preap_last_stalk_step_us) < 200000U)) {
        violation = true;
      } else {
        safety.tesla_preap_last_stalk_step_us = now_us;
      }
    } else {
      violation = true;
    }
  } else if (msg->addr == 0x551U) {  // comma pedal GAS_COMMAND
    // ENABLE bit = data[4] bit7, GAS_COMMAND = bytes 0-1 big-endian
    // (physical 0 = raw 450). ENABLE=1 is authoritative actuation, gated by
    // get_longitudinal_allowed(). ENABLE=0 is driver passthrough release;
    // still require near-zero command as defense in depth.
    // Bus is restricted to the bus the pedal interceptor was seen on
    // (0x552); before it is seen, pedal TX is blocked (fail closed).
    if (!safety_setup.tesla_preap_enable_pedal ||
        (safety.tesla_preap_pedal_can == -1) ||
        ((int)msg->bus != safety.tesla_preap_pedal_can)) {
      violation = true;
    } else {
      const bool pedal_enable = (msg->data[4] & 0x80U) != 0U;
      const int raw_gas_cmd = ((int)msg->data[0] << 8) | (int)msg->data[1];
      if (pedal_enable) {
        if (!get_longitudinal_allowed()) {
          violation = true;
        }
      } else if (raw_gas_cmd > 500) {
        violation = true;
      }
    }
  } else {
    // Anything else (including DAS_control 0x2B9, which pre-AP must never
    // send: there is no DAS ECU and no AEB/longitudinal command path)
    // is blocked. The TX whitelist already excludes it; this is depth.
    violation = true;
  }

  return !violation;
}

// ============================================
// Forwarding hook
// ============================================

static bool tesla_preap_fwd_hook(int bus_num, int addr) {
  (void)bus_num;
  (void)addr;
  // No AP ECU on bus 2; block default 0<->2 forwarding. Radar bus-1 traffic
  // reaches the host via RX, gateway frames are sent explicitly by rx_all.
  return true;
}

// ============================================
// Init
// ============================================

static safety_config tesla_preap_init(uint16_t param) {
  safety_setup.tesla_preap_enable_pedal = GET_FLAG(param, PREAP_FLAG_ENABLE_PEDAL);
  safety_setup.tesla_preap_radar_emulation = GET_FLAG(param, PREAP_FLAG_RADAR_EMULATION);
  safety_setup.tesla_preap_radar_behind_nosecone = GET_FLAG(param, PREAP_FLAG_RADAR_BEHIND_NOSECONE);
  safety_setup.tesla_preap_stalk_acc = GET_FLAG(param, PREAP_FLAG_STALK_ACC);
  safety_setup.tesla_preap_radar_position = safety_setup.tesla_preap_radar_behind_nosecone ? 1 : 0;
  safety_setup.tesla_preap_radar_epas_type = 0;

  safety.tesla_preap_di_cruise_state = 0;
  safety.tesla_preap_last_stalk_step_us = 0U;
  safety.tesla_preap_pedal_can = -1;
  safety.tesla_preap_gear = PREAP_GEAR_INVALID;  // unknown until DI_torque2 seen
  safety.tesla_preap_gear_seen = false;
  safety.tesla_preap_gear_ts = 0U;
  safety.tesla_preap_doors_open = false;
  safety.tesla_preap_doors_seen = false;
  safety.tesla_preap_last_stalk_engage_us = 0U;
  safety.tesla_preap_stalk_counter_prev = 0U;
  safety.tesla_preap_stalk_counter_seen = false;
  safety.tesla_preap_stalk_lever_prev = 0;
  safety.tesla_preap_steering_disengage_prev = false;
  safety.tesla_preap_ignition = false;
  safety.tesla_preap_ignition_counter_prev = 0U;
  safety.tesla_preap_ignition_counter_seen = false;
  safety.tesla_preap_radar_status = 0;
  safety.tesla_preap_gtw_tx_count = 0U;
  safety.tesla_preap_gtw_last_addr = 0U;

  static const CanMsg PREAP_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = false, .disable_static_blocking = true},  // DAS_steeringControl
    {0x214, 0, 3, .check_relay = false, .disable_static_blocking = true},  // EPB_epasControl
    {0x551, 0, 6, .check_relay = false, .disable_static_blocking = true},  // pedal (bus restricted in tx hook)
    {0x551, 2, 6, .check_relay = false, .disable_static_blocking = true},  // pedal (bus restricted in tx hook)
    {0x45,  0, 8, .check_relay = false, .disable_static_blocking = true},  // STW_ACTN_RQ stalk spoof
  };

  // 0x370 checksum+counter enforced; other messages ignore checksum/counter
  // until their algorithms are verified (see header comment).
  static const RxCheck preap_rx_checks[] = {
    {.msg = {{0x370, 0, 8, .frequency = 25U,  .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},  // EPAS_sysStatus
    {.msg = {{0x108, 0, 8, .frequency = 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},  // DI_torque1
    {.msg = {{0x118, 0, 6, .frequency = 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},  // DI_torque2
    {.msg = {{0x20A, 0, 8, .frequency = 50U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},  // BrakeMessage
    {.msg = {{0x368, 0, 8, .frequency = 10U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},  // DI_state
    {.msg = {{0x318, 0, 8, .frequency = 10U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},  // GTW_carState
    {.msg = {{0x45,  0, 8, .frequency = 10U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},  // STW_ACTN_RQ
    {.msg = {{0x155, 0, 8, .frequency = 50U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},  // ESP_B
  };

  // Pedal variant adds GAS_SENSOR (0x552) on bus 0 or 2. Separate array so
  // cars without a pedal don't trip rx-check lagging on a missing message.
  static const RxCheck preap_rx_checks_with_pedal[] = {
    {.msg = {{0x370, 0, 8, .frequency = 25U,  .max_counter = 15U, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{0x108, 0, 8, .frequency = 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{0x118, 0, 6, .frequency = 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{0x20A, 0, 8, .frequency = 50U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{0x368, 0, 8, .frequency = 10U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{0x318, 0, 8, .frequency = 10U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{0x45,  0, 8, .frequency = 10U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{0x155, 0, 8, .frequency = 50U,  .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}, {0}}},
    {.msg = {{0x552, 0, 6, .frequency = 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},
             {0x552, 2, 6, .frequency = 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, {0}}},  // GAS_SENSOR
  };

  return safety_setup.tesla_preap_enable_pedal ? BUILD_SAFETY_CFG(preap_rx_checks_with_pedal, PREAP_TX_MSGS)
                                               : BUILD_SAFETY_CFG(preap_rx_checks, PREAP_TX_MSGS);
}


#endif  // SAFETY_MODES_TESLA_PREAP_H
