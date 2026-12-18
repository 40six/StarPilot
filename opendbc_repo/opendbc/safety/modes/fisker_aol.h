#ifndef SAFETY_MODES_FISKER_AOL_H
#define SAFETY_MODES_FISKER_AOL_H

// Fisker Ocean Always On Lateral (stock ACC, lateral axis only).
//
// The panda grants one lateral token on a physical event it sees itself; host requests can't create one:
//   - a normal stock ACC engagement (controls_allowed rising edge from ADAS_0x313 / VCU_0x358), or
//   - an MFS_RiBtnSouth press (MFS_0x514, any non-zero value, the same edge carstate reports as
//     ButtonType.lkas) while ACC main is on. A press while the token is held withdraws it (toggle).
// Lateral permission needs ACC main (Standby or above, with the deactivation-blip grace) and the token;
// ACC main dropping clears the token. Longitudinal is never granted: openpilot long isn't supported.
//
// Like Rivian, a fresh grant stays pending until a strictly later host request arrives within
// AOL_HOST_REQUEST_TIMEOUT_US, so a stale request can't pick up a new grant.

static bool fisker_aol_enabled = false;
static bool fisker_aol_token = false;
static bool fisker_aol_session = false;
static bool fisker_aol_requested = false;
static bool fisker_aol_pending = false;
static bool fisker_aol_button_prev = false;
static uint32_t fisker_aol_grant_ts = 0U;

static void fisker_aol_clear(void) {
  fisker_aol_token = false;
  fisker_aol_pending = false;
  fisker_aol_session = false;
}

static void fisker_aol_reset(void) {
  fisker_aol_clear();
  fisker_aol_enabled = false;
  fisker_aol_requested = false;
  fisker_aol_button_prev = false;
  fisker_aol_grant_ts = 0U;
}

static void fisker_aol_grant(void) {
  fisker_aol_token = true;
  fisker_aol_pending = true;
  fisker_aol_grant_ts = microsecond_timer_get();
}

static void fisker_aol_request(uint8_t mask) {
  fisker_aol_requested |= mask != 0U;
}

static uint8_t fisker_aol_request_mask(void) {
  const uint32_t now = microsecond_timer_get();
  const uint32_t grant_age = safety_get_ts_elapsed(now, fisker_aol_grant_ts);
  const bool request_expired = fisker_aol_requested &&
    (safety_get_ts_elapsed(now, aol_host_request_ts) > AOL_HOST_REQUEST_TIMEOUT_US);
  const bool pending_expired = fisker_aol_pending && (grant_age > AOL_HOST_REQUEST_TIMEOUT_US);
  uint8_t request = 0U;
  if (relay_malfunction || safety_rx_checks_invalid || !aol_rx_healthy() || request_expired || pending_expired ||
      (fisker_aol_session && !heartbeat_engaged)) {
    fisker_aol_clear();
  } else if (heartbeat_engaged) {
    // A pending grant joins only a strictly later host request, inside the grant's own deadline.
    const bool joined = !fisker_aol_pending || ((aol_host_axis_mask != 0U) &&
      (safety_get_ts_elapsed(now, aol_host_request_ts) < grant_age));
    if (joined) {
      fisker_aol_pending = false;
      fisker_aol_session = fisker_aol_token;
      request = aol_host_axis_mask;
    }
  } else {
  }
  return request;
}

static uint8_t fisker_aol_permission(void) {
  const uint8_t request = fisker_aol_request_mask();
  uint8_t permission = 0U;
  if (acc_main_on && fisker_aol_token && !fisker_aol_pending) {
    permission = request & 1U;
  }
  return permission;
}

// Called after every cruise-state update with controls_allowed from before it.
static void fisker_aol_cruise(bool was_allowed) {
  if (fisker_aol_enabled) {
    if (!acc_main_on) {
      fisker_aol_clear();
    } else if (!was_allowed && controls_allowed && !relay_malfunction && !safety_rx_checks_invalid) {
      fisker_aol_grant();
    } else {
    }
  }
}

// MFS_0x514 isn't an rx_checks message (the gesture is optional), so it arrives through optional_rx.
// MFS_RiBtnSouth: 2-bit @ Motorola start 33 -> data[4] bits 1..0.
static void fisker_aol_optional_rx(const CANPacket_t *msg) {
  if (fisker_aol_enabled && msg_matches(msg, 0x514U, 0U, 8U)) {
    const bool pressed = (msg->data[4] & 0x03U) != 0U;
    if (pressed && !fisker_aol_button_prev) {
      if (fisker_aol_token) {
        fisker_aol_clear();
      } else if (acc_main_on && !relay_malfunction && !safety_rx_checks_invalid && aol_rx_healthy()) {
        fisker_aol_grant();
      } else {
      }
    }
    fisker_aol_button_prev = pressed;
  }
}

#endif
