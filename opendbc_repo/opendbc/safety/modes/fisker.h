#ifndef SAFETY_MODES_FISKER_H
#define SAFETY_MODES_FISKER_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/fisker_aol.h"

// Fisker Ocean — angle steering with AUTOSAR "Short SecOC" on the steering command, stock ACC.
// Panda enforces signal bounds and rate limits; it does NOT validate the SecOC MAC (the car's
// gateway does that, and the key lives in userspace).
//
// openpilot longitudinal is not supported (FISKER_PORT.md): the stock ADAS keeps speed control and
// nothing here transmits or substitutes 0x121/0x117/0x118.
//
// Buses: bus 0 = vehicle (ADASBUS), bus 1 = mid-range radar link (receive only), bus 2 = ADAS module.
//   TX  0x5D0  0x1D0 candidates        bus 1, buffered then substituted into the ADAS's own 0x1D0 as it
//                                      is forwarded to the EPS; never transmitted
//   TX  0x1C0  lateral activation      bus 0, plain E2E
//   TX  0x52A  ICC settings spoof      bus 2 (to the ADAS); enables stock ACC on ADAS 3.1.1
//   TX  0x35B  ICC SVS/BSD/APA relay   bus 2 (optional)
//   TX  0x610  regen level request     bus 0 (to the VCU), stopped only, a copy of the ICC's frame
//   RX  0x115  wheel speeds -> vehicle_moving
//   RX  0x318  vehicle speed + brake pedal
//   RX  0x1C2  EPS steering angle
//   RX  0x1C4  EPS driver torque
//   RX  0x358  VCU basic cruise state  (cars without ACC coded)
//   RX  0x313  ADAS ACC state          bus 2

// ICC_0x52A (ICC feature settings, 200 ms): openpilot re-sends the ICC's frame to the ADAS on bus 2 with
// the ACC-enable fields overridden, keeping the ICC's own AliveCounter. The ICC's original is blocked
// bus 0 -> bus 2 only while openpilot's copies keep arriving; if openpilot stops, forwarding resumes so
// the ADAS never loses 0x52A, only the overrides. 500 ms = 2.5 missed cycles.
#define FISKER_ICC_RELAY_TIMEOUT_US 500000U
static uint32_t fisker_icc_settings_tx_last = 0U;

static bool fisker_icc_relay_active(void) {
  return safety_get_ts_elapsed(microsecond_timer_get(), fisker_icc_settings_tx_last) < FISKER_ICC_RELAY_TIMEOUT_US;
}

// ICC_0x35B (SVS view requests + BSD/DOW/APA settings, ~5 Hz): same relay as 0x52A, but optional and
// seeded idle: the ICC's own frame flows until openpilot actually starts sending its overridden copy.
static uint32_t fisker_icc_0x35b_tx_last = 0U;
static bool fisker_icc_0x35b_tx_seen = false;

static bool fisker_icc_0x35b_relay_active(void) {
  return fisker_icc_0x35b_tx_seen &&
         (safety_get_ts_elapsed(microsecond_timer_get(), fisker_icc_0x35b_tx_last) < FISKER_ICC_RELAY_TIMEOUT_US);
}

// ICC_0x610 (regen level request to the VCU, 1 Hz + on change, no E2E): openpilot may send a copy of the ICC's
// latest frame with only the regen level (byte 6 bits 6..5: 0 Off, 1 Normal, 2 High) changed, while the car is
// stopped. Anything else in the frame must match what the ICC last sent, so nothing but regen can be changed.
#define FISKER_REGEN_REQ_MASK 0x60U
static uint8_t fisker_icc_610[8];
static bool fisker_icc_610_seen = false;

static bool fisker_regen_req_ok(const CANPacket_t *msg) {
  bool ok = fisker_icc_610_seen && !vehicle_moving && (((msg->data[6] & FISKER_REGEN_REQ_MASK) >> 5) != 3U);
  for (int i = 0; i < 8; i++) {
    uint8_t mask = (i == 6) ? (uint8_t)~FISKER_REGEN_REQ_MASK : 0xFFU;
    if ((msg->data[i] & mask) != (fisker_icc_610[i] & mask)) {
      ok = false;
    }
  }
  return ok;
}

// Lateral activation relay: while openpilot sends its own 0x1C0, the ADAS's 0x1C0 is blocked bus 2 -> bus 0
// so the EPS has one source. 60 ms = 6 control ticks: rides out TX jitter, and the ADAS resumes almost
// immediately after openpilot stops (its counters continue from ours, never backward).
#define FISKER_LAT_RELAY_TIMEOUT_US 60000U
static uint32_t fisker_lat_tx_last = 0U;
static bool fisker_lat_tx_seen = false;

static bool fisker_lat_relay_active(void) {
  return fisker_lat_tx_seen &&
         (safety_get_ts_elapsed(microsecond_timer_get(), fisker_lat_tx_last) < FISKER_LAT_RELAY_TIMEOUT_US);
}

// ---- 0x1D0 candidate substitution (race-free SecOC handover) ----
// Panda can't sign 0x1D0, and a direct openpilot 0x1D0 races the ADAS's identical next frame for the
// same SecOC counter. Instead openpilot sends a window of fully signed 0x1D0 payloads each tick as 0x5D0
// on bus 1. Panda buffers them keyed by the on-wire counter (byte 4) and, as the ADAS's own 0x1D0 is
// forwarded bus 2 -> bus 0, replaces it with the candidate stamped for that exact byte 4. The EPS gets one
// frame per ADAS frame, on the ADAS's own counter, with openpilot's angle. Armed but no fresh, valid,
// matching candidate: the frame is dropped (one-frame gap), never forwarded with a wrong counter.
// Disarmed (no candidates for FISKER_CAND_ARM_US): the ADAS's 0x1D0 passes through unchanged.
//
// This uses the forward-transform hooks (fwd_packet drops, fwd_output replaces), which the panda only
// runs in ALLOW_DEBUG firmware; Fisker is registered only in those builds (safety.h).
#define FISKER_LAT_CANDIDATE_ADDR 0x5D0U
#define FISKER_CAND_FRESH_US 60000U   // a buffered candidate is usable this long
#define FISKER_CAND_ARM_US   60000U   // substitution armed while candidates keep arriving

typedef struct {
  uint8_t data[8];
  uint8_t byte4;     // on-wire counter + reset flag the candidate was stamped for
  uint32_t rx_ts;    // when captured
  bool angle_ok;     // angle passed steer_angle_cmd_checks at capture
} FiskerCandidate;

static FiskerCandidate fisker_cand[64];   // keyed by wire counter = (byte4 >> 2) & 0x3F
static uint32_t fisker_cand_last_rx = 0U;
static bool fisker_cand_seen = false;

// The substitution chosen by fwd_packet for the frame being forwarded, consumed by fwd_output.
// 0x1D0 only arrives on bus 2, so both calls for one frame run back to back in the same CAN RX handler.
static uint8_t fisker_sub_data[8];
static uint8_t fisker_sub_byte4 = 0U;
static bool fisker_sub_ready = false;

static bool fisker_cand_armed(void) {
  return fisker_cand_seen &&
         (safety_get_ts_elapsed(microsecond_timer_get(), fisker_cand_last_rx) < FISKER_CAND_ARM_US);
}

// Steering: raw CAN at 0.0625 deg/LSB, offset -780 deg. Raw 12480 == 0 deg.
#define FISKER_ANGLE_ZERO_CAN 12480
#define FISKER_MAX_ANGLE_CAN 9600   // 600 deg * 16 CAN/deg

// Safety param: only SECOC (value 2) is defined. Value 1 was LONG_CONTROL in the StarPilot 6.x port.
#define FISKER_PARAM_SECOC 2U

// Most Ocean messages carry a 4-bit AliveCounter in byte 1 bits 8..11.
static uint8_t fisker_get_counter(const CANPacket_t *msg) {
  return (msg->data[1] >> 4) & 0x0FU;
}

// Cruise sources. With ACC coded the ADAS runs full ACC (ADAS_0x313, bus 2); without it only the VCU's
// basic cruise exists (VCU_0x358, bus 0). Same enum: 0=Off 1=Init 2=Standby 3=Active 4=Override
// 9/10=Failure; the ADAS adds the standstill states 5/6/11.
static int fisker_adas_cc_state = 0;
static int fisker_vcu_cc_state = 0;

static bool fisker_cc_engaged(int cc_state, bool adas) {
  bool engaged = (cc_state == 3) || (cc_state == 4);
  if (adas) {
    engaged = engaged || (cc_state == 5) || (cc_state == 6) || (cc_state == 11);
  }
  return engaged;
}

static bool fisker_cc_available(int cc_state) {
  return (cc_state != 0) && (cc_state != 1) && (cc_state != 9) && (cc_state != 10);
}

// ADAS 3.1.1 passes through Failure (9/10) for 20-160 ms on every ACC deactivation before settling at
// Standby. A failure reached straight from an available state keeps ACC main on for this long (matches
// carstate's ACC_FAULT_FRAMES); Off/Init still drop it immediately. With ACC not engaged (Standby, lateral only)
// the grace is longer: the ADAS also raises its own ~2.3 s "ACC_fault" at highway speed, which ended Always On
// Lateral although steering doesn't use ACC (matches carstate's ACC_FAULT_FRAMES_STANDBY).
#define FISKER_ACC_FAIL_GRACE_US 500000U
#define FISKER_ACC_FAIL_GRACE_STANDBY_US 3000000U
static uint32_t fisker_acc_avail_ts = 0U;
static bool fisker_acc_avail_seen = false;
static bool fisker_acc_avail_engaged = false;   // ACC engaged at the last available frame

static void fisker_update_cruise(void) {
  const bool was_allowed = controls_allowed;
  pcm_cruise_check(fisker_cc_engaged(fisker_adas_cc_state, true) || fisker_cc_engaged(fisker_vcu_cc_state, false));

  bool available = fisker_cc_available(fisker_adas_cc_state) || fisker_cc_available(fisker_vcu_cc_state);
  bool adas_failing = (fisker_adas_cc_state == 9) || (fisker_adas_cc_state == 10);
  uint32_t now = microsecond_timer_get();
  if (available) {
    fisker_acc_avail_ts = now;
    fisker_acc_avail_seen = true;
    fisker_acc_avail_engaged = fisker_cc_engaged(fisker_adas_cc_state, true) || fisker_cc_engaged(fisker_vcu_cc_state, false);
  } else if (!adas_failing) {
    fisker_acc_avail_seen = false;
  } else {
    // failing: keep the last available timestamp for the grace window
  }
  const uint32_t grace_us = fisker_acc_avail_engaged ? FISKER_ACC_FAIL_GRACE_US : FISKER_ACC_FAIL_GRACE_STANDBY_US;
  bool fail_grace = adas_failing && fisker_acc_avail_seen &&
                    (safety_get_ts_elapsed(now, fisker_acc_avail_ts) < grace_us);
  acc_main_on = available || fail_grace;
  fisker_aol_cruise(was_allowed);
}

static void fisker_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == 0U) {
    // EPS_0x1C2: measured steering wheel angle (BE 16-bit @ start 23 -> bytes 2,3).
    if (msg->addr == 0x1C2U) {
      int raw = (msg->data[2] << 8) | msg->data[3];
      update_sample(&angle_meas, raw - FISKER_ANGLE_ZERO_CAN);

      // While openpilot isn't injecting, keep the angle rate limiter's baseline on the measured wheel
      // angle. Cruise (controls allowed) stays on through the not-steering window, so the generic reset
      // in steer_angle_cmd_checks doesn't fire; without this, a re-engage after the wheel moved crawls
      // from a stale baseline and rejects candidates until the EPS aborts (on-vehicle 2026-10-25).
      if (!fisker_cand_armed()) {
        desired_angle_last = SAFETY_CLAMP(angle_meas.values[0], -FISKER_MAX_ANGLE_CAN, FISKER_MAX_ANGLE_CAN);
      }
    }

    // EPS_0x1C4: driver steering torque magnitude (BE 12-bit @ start 23 -> bytes 2, hi-nibble 3).
    if (msg->addr == 0x1C4U) {
      int torque = (msg->data[2] << 4) | (msg->data[3] >> 4);
      update_sample(&torque_driver, torque);
    }

    // ESP_0x318: vehicle speed (BE 16-bit @ start 47 -> bytes 5,6, 0.1 km/h) + brake pedal (bit 14).
    if (msg->addr == 0x318U) {
      float speed = ((msg->data[5] << 8) | msg->data[6]) * 0.1f * KPH_TO_MS;
      UPDATE_VEHICLE_SPEED(speed);
      brake_pressed = ((msg->data[1] >> 6) & 0x1U) != 0U;
    }

    // ESP_0x115: front-right wheel speed (BE 14-bit @ start 21 -> data[2] low 6 bits + data[3]) -> vehicle_moving.
    // (Read data[1..2] until 2026-12-21: data[1] is the AliveCounter, so the car always looked like it was moving.)
    if (msg->addr == 0x115U) {
      int whl_rf = ((msg->data[2] & 0x3FU) << 8) | msg->data[3];
      vehicle_moving = whl_rf > 0;
    }

    // VCU_0x358: VCU basic cruise state (VCU_Sts_CC_ICC, 4-bit @ start 35 -> data[4] low nibble).
    if (msg->addr == 0x358U) {
      fisker_vcu_cc_state = msg->data[4] & 0x0FU;
      fisker_update_cruise();
    }
  }

  // ADAS_0x313 (bus 2): ADAS_Sts_ACC_ICC, 4-bit @ start 35 -> data[4] low nibble.
  if ((msg->bus == 2U) && (msg->addr == 0x313U)) {
    fisker_adas_cc_state = msg->data[4] & 0x0FU;
    fisker_update_cruise();
  }
}

// Mirrors CarControllerParams.ANGLE_LIMITS in values.py (per-frame rates at 100 Hz).
static const AngleSteeringLimits FISKER_STEERING_LIMITS = {
  .max_angle = FISKER_MAX_ANGLE_CAN,
  .angle_deg_to_can = 16.0f,   // 1 / 0.0625
  .angle_rate_up_lookup = {
    {0., 5., 25.},
    {2.5, 1.5, 0.2}
  },
  .angle_rate_down_lookup = {
    {0., 5., 25.},
    {5.0, 2.0, 0.3}
  },
  .frequency = 100U,
};

static bool fisker_tx_hook(const CANPacket_t *msg) {
  bool tx = true;
  const uint32_t now = microsecond_timer_get();

  // Lateral activation (0x1C0, bus 0). ADAS_LatCtrl_Req @ 31|2 -> data[3] bits 7..6: only allowed
  // non-zero while lateral control is allowed.
  if (msg->addr == 0x1C0U) {
    int lat_req = (msg->data[3] >> 6) & 0x03U;
    if ((lat_req != 0) && !lateral_controls_allowed()) {
      tx = false;
    }
    if (tx) {
      fisker_lat_tx_last = now;
      fisker_lat_tx_seen = true;
    }
  }

  // Regen level request (0x610, bus 0): a copy of the ICC's frame with only the regen level changed, car stopped.
  if ((msg->addr == 0x610U) && !fisker_regen_req_ok(msg)) {
    tx = false;
  }

  // 0x1D0 is in the TX list only so the relay-malfunction check watches it on bus 0. openpilot steers
  // exclusively through the candidate pool below, so a direct 0x1D0 is never allowed.
  if (msg->addr == 0x1D0U) {
    tx = false;
  }

  // 0x1D0 candidate (0x5D0, bus 1). Checked with the angle limits a direct 0x1D0 would get (the angle reaches
  // the EPS through the forward path, not a normal TX), buffered by wire counter, then rejected: bus 1 is
  // the radar's private link and nothing may be transmitted there. A failing candidate is buffered with
  // angle_ok = false and becomes a gap, never an emitted frame.
  if (msg->addr == FISKER_LAT_CANDIDATE_ADDR) {
    int raw_angle = (msg->data[2] << 8) | msg->data[3];
    int desired_angle = raw_angle - FISKER_ANGLE_ZERO_CAN;
    bool angle_ok = !steer_angle_cmd_checks(desired_angle, lateral_controls_allowed(), FISKER_STEERING_LIMITS);
    uint8_t wire = (msg->data[4] >> 2) & 0x3FU;
    FiskerCandidate *c = &fisker_cand[wire];
    for (int i = 0; i < 8; i++) {
      c->data[i] = msg->data[i];
    }
    c->byte4 = msg->data[4];
    c->rx_ts = now;
    c->angle_ok = angle_ok;
    fisker_cand_last_rx = now;
    fisker_cand_seen = true;
    // Candidates mean "openpilot is steering": keep the ADAS's 0x1C0 blocked too.
    fisker_lat_tx_last = now;
    fisker_lat_tx_seen = true;
    tx = false;
  }

  if (msg->addr == 0x52AU) {
    fisker_icc_settings_tx_last = now;
  }
  if (msg->addr == 0x35BU) {
    fisker_icc_0x35b_tx_last = now;
    fisker_icc_0x35b_tx_seen = true;
  }

  return tx;
}

static bool fisker_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  if (bus_num == 2) {
    // ADAS -> vehicle. 0x1C0: blocked while openpilot sends its own. 0x1D0 is not blocked here: it has to
    // reach fisker_fwd_packet / fisker_fwd_output for substitution (or pass-through when disarmed).
    if ((addr == 0x1C0) && fisker_lat_relay_active()) {
      block_msg = true;
    }
  }
  if (bus_num == 0) {
    // ICC -> ADAS settings: blocked while openpilot relays its overridden copies. Not gated on
    // controls_allowed: the 0x52A spoof is what lets stock ACC leave Off in the first place.
    if ((addr == 0x52A) && fisker_icc_relay_active()) {
      block_msg = true;
    }
    if ((addr == 0x35B) && fisker_icc_0x35b_relay_active()) {
      block_msg = true;
    }
    // 0x1D0/0x1C0 are authored by the ADAS; nothing on bus 0 legitimately sends them. Keep any copy off the
    // ADAS's bus: the ADAS logs a DTC when it sees a second sender of its own IDs (on-vehicle 2026-10-19).
    if ((addr == 0x1D0) || (addr == 0x1C0)) {
      block_msg = true;
    }
  }
  return block_msg;
}

// Pick the candidate for the ADAS 0x1D0 being forwarded. Returns true to drop the frame: armed with no
// fresh, in-limit candidate for the frame's exact byte 4 (wire counter AND reset flag, so a candidate from
// another GW reset window is never used).
static bool fisker_fwd_packet(const CANPacket_t *msg) {
  bool drop = false;
  fisker_sub_ready = false;
  if ((msg->addr == 0x1D0U) && (msg->bus == 2U) && fisker_cand_armed()) {
    uint8_t wire = (msg->data[4] >> 2) & 0x3FU;
    const FiskerCandidate *c = &fisker_cand[wire];
    bool fresh = safety_get_ts_elapsed(microsecond_timer_get(), c->rx_ts) < FISKER_CAND_FRESH_US;
    if (fresh && c->angle_ok && (c->byte4 == msg->data[4])) {
      for (int i = 0; i < 8; i++) {
        fisker_sub_data[i] = c->data[i];
      }
      fisker_sub_byte4 = msg->data[4];
      fisker_sub_ready = true;
    } else {
      drop = true;
    }
  }
  return drop;
}

static void fisker_fwd_output(const CANPacket_t *msg, CANPacket_t *output, bool *replaced) {
  if (fisker_sub_ready && (msg->addr == 0x1D0U) && (msg->bus == 2U) && (msg->data[4] == fisker_sub_byte4)) {
    *output = *msg;
    for (int i = 0; i < 8; i++) {
      output->data[i] = fisker_sub_data[i];
    }
    *replaced = true;
  }
  fisker_sub_ready = false;
}

static safety_config fisker_init(uint16_t param) {
  (void)param;  // validated in set_safety_hooks: only FISKER_PARAM_SECOC (or 0)
  // The ADAS stays alive on bus 2 and its traffic is forwarded; openpilot only replaces the lateral
  // command. disable_static_blocking lets fisker_fwd_hook decide 0x1C0/0x1D0 dynamically; check_relay
  // still guards against the ADAS's steering appearing on bus 0. 0x52A/0x35B go to the ADAS on bus 2 with
  // no check_relay: a relay malfunction stops all forwarding, and bus 2 presence isn't evidence of one.
  static const CanMsg FISKER_TX_MSGS[] = {
    {0x1D0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // steering angle (only via substitution)
    {0x5D0, 1, 8, .check_relay = false},                                    // 0x1D0 candidates (buffered, never sent)
    {0x1C0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // lateral activation
    {0x52A, 2, 8, .check_relay = false},                                    // ICC settings spoof
    {0x35B, 2, 8, .check_relay = false},                                    // ICC SVS/BSD/APA settings
    {0x610, 0, 8, .check_relay = false},                                    // regen level request (ICC copy)
  };

  static RxCheck fisker_rx_checks[] = {
    {.msg = {{0x115, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // wheel speeds
    {.msg = {{0x318, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // speed + brake
    {.msg = {{0x1C2, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // steering angle
    {.msg = {{0x1C4, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // driver torque
    {.msg = {{0x313, 2, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // ADAS ACC state
    {.msg = {{0x358, 0, 8,  10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // VCU basic cruise
  };

  fisker_adas_cc_state = 0;
  fisker_vcu_cc_state = 0;
  fisker_acc_avail_ts = 0U;
  fisker_acc_avail_seen = false;
  fisker_acc_avail_engaged = false;

  // openpilot is already sending 0x52A when the mode starts, so open the window now: the ICC's first
  // frame can't race the spoof.
  fisker_icc_settings_tx_last = microsecond_timer_get();
  fisker_icc_0x35b_tx_last = 0U;
  fisker_icc_0x35b_tx_seen = false;
  fisker_lat_tx_last = 0U;
  fisker_lat_tx_seen = false;
  fisker_icc_610_seen = false;

  // Disarm substitution and forget candidates from before this init.
  fisker_cand_last_rx = 0U;
  fisker_cand_seen = false;
  for (int i = 0; i < 64; i++) {
    fisker_cand[i].angle_ok = false;
    fisker_cand[i].rx_ts = 0U;
  }
  fisker_sub_ready = false;

  // Always On Lateral (lateral axis only). The param is already validated as 0 or SECOC.
  fisker_aol_reset();
  fisker_aol_enabled = (unsigned int)alternative_experience == 32U;
  if (fisker_aol_enabled) {
    static const AolSafetyPolicy policy = {
      .reset = fisker_aol_reset,
      .host_request = fisker_aol_request,
      .request_mask = fisker_aol_request_mask,
      .permission_mask = fisker_aol_permission,
      .rx_invalid = fisker_aol_clear,
    };
    aol_policy = &policy;
  }

  return BUILD_SAFETY_CFG(fisker_rx_checks, FISKER_TX_MSGS);
}

// Messages outside rx_checks: optional, so their absence never affects the safety inputs.
static void fisker_optional_rx(const CANPacket_t *msg) {
  fisker_aol_optional_rx(msg);
  // ICC_0x610: the ICC's regen request, the template a regen copy must match (fisker_regen_req_ok).
  if ((msg->bus == 0U) && (msg->addr == 0x610U)) {
    for (int i = 0; i < 8; i++) {
      fisker_icc_610[i] = msg->data[i];
    }
    fisker_icc_610_seen = true;
  }
}

const safety_hooks fisker_hooks = {
  .init = fisker_init,
  .rx = fisker_rx_hook,
  .tx = fisker_tx_hook,
  .optional_rx = fisker_optional_rx,
  .fwd = fisker_fwd_hook,
  .fwd_packet = fisker_fwd_packet,
  .fwd_output = fisker_fwd_output,
  .get_counter = fisker_get_counter,
};

#endif
