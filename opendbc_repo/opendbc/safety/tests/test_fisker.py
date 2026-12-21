#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py

FISKER = CarParams.SafetyModel.fisker
SECOC = 2                 # FiskerSafetyFlags.SECOC
ANGLE_ZERO = 12480        # FISKER_ANGLE_ZERO_CAN -> 0 deg
ICC_SETTINGS = 0x52A
ICC_FRAME = bytes.fromhex("BE2026A043008220")
ICC_TIMEOUT_US = 500_000
LAT_TIMEOUT_US = 60_000
CAND_US = 60_000          # FISKER_CAND_FRESH_US / FISKER_CAND_ARM_US
ACC_FAIL_GRACE_US = 500_000
ACC_FAIL_GRACE_STANDBY_US = 3_000_000


def _state_msg(addr, bus, state):
  dat = bytearray(8)
  dat[4] = state & 0x0F   # 4-bit @ Motorola start 35 -> data[4] low nibble
  return common.make_msg(bus, addr, dat=bytes(dat))


def _steer_frame(wire, angle_raw=ANGLE_ZERO, rflag=0, tag=0):
  """An 0x1D0-shaped payload. byte 4 = (wire << 2) | rflag; byte 5 marks whose payload it is."""
  d = bytearray(8)
  d[2] = (angle_raw >> 8) & 0xFF
  d[3] = angle_raw & 0xFF
  d[4] = (((wire & 0x3F) << 2) | (rflag & 3)) & 0xFF
  d[5] = tag & 0xFF
  return bytes(d)


class TestFiskerSafety(common.SafetyTest):
  """Generic checks: forwarding, TX whitelist, and that no other mode allows Fisker's TX."""
  SAFETY_MODEL = FISKER
  SAFETY_PARAM = SECOC
  TX_MSGS = [[0x1C0, 0], [0x52A, 2], [0x35B, 2]]
  # 0x1D0/0x1C0 never go vehicle -> ADAS; 0x52A is blocked at init (openpilot is already relaying it).
  FWD_BLACKLISTED_ADDRS = {0: [0x1D0, 0x1C0, 0x52A]}

  def test_direct_steering_never_allowed(self):
    # openpilot steers only through the candidate pool; a direct 0x1D0 is rejected even when engaged
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertFalse(self._tx(common.make_msg(0, 0x1D0, dat=_steer_frame(5))))

  def test_lat_request_needs_controls(self):
    req = bytearray(8)
    req[3] = 1 << 6   # ADAS_LatCtrl_Req = Angle_request_active
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(common.make_msg(0, 0x1C0, 8)))          # Req = 0 is always fine
    self.assertFalse(self._tx(common.make_msg(0, 0x1C0, dat=bytes(req))))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(common.make_msg(0, 0x1C0, dat=bytes(req))))


class TestFiskerSafetyParam(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()

  def test_only_secoc_param_accepted(self):
    for param, ok in ((0, True), (SECOC, True), (1, False), (3, False), (4, False), (0x8002, False)):
      with self.subTest(param=param):
        self.safety.set_safety_hooks(FISKER, param)
        expected = FISKER if ok else CarParams.SafetyModel.noOutput
        self.assertEqual(self.safety.get_current_safety_mode(), expected)

  def test_not_available_in_release_firmware(self):
    # the 0x1D0 substitution needs the ALLOW_DEBUG forward transform, so release builds must not run Fisker
    release = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(release=True))
    self.assertNotEqual(release.set_safety_hooks(FISKER, SECOC), 0)


class _FiskerTest(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()
    self.safety.set_timer(0)
    self.assertEqual(self.safety.set_safety_hooks(FISKER, SECOC), 0)


class TestFiskerIccSettings(_FiskerTest):
  """ICC_0x52A: openpilot re-sends the ICC's frame on bus 2; the ICC's original is blocked (bus 0 -> 2)
  only while openpilot's copies keep arriving."""

  def _tx(self, bus):
    return self.safety.safety_tx_hook(common.make_msg(bus, ICC_SETTINGS, dat=ICC_FRAME))

  def _fwd(self, bus):
    return self.safety.safety_fwd_hook(bus, ICC_SETTINGS)

  def test_tx_allowed_on_adas_bus_only(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(2))
      self.assertFalse(self._tx(0))
      self.assertFalse(self._tx(1))

  def test_blocked_at_init(self):
    self.assertEqual(self._fwd(0), -1)
    self.safety.set_timer(ICC_TIMEOUT_US - 1)
    self.assertEqual(self._fwd(0), -1)

  def test_forwarded_if_openpilot_never_sends(self):
    self.safety.set_timer(ICC_TIMEOUT_US)
    self.assertEqual(self._fwd(0), 2)

  def test_blocked_while_openpilot_sends(self):
    t = 0
    for t in range(0, 5_000_000, 200_000):
      self.safety.set_timer(t)
      self.assertTrue(self._tx(2))
      self.assertEqual(self._fwd(0), -1)
    self.safety.set_timer(t + ICC_TIMEOUT_US - 1)
    self.assertEqual(self._fwd(0), -1)
    self.safety.set_timer(t + ICC_TIMEOUT_US)
    self.assertEqual(self._fwd(0), 2)

  def test_fallback_and_resume(self):
    self.assertTrue(self._tx(2))
    self.safety.set_timer(ICC_TIMEOUT_US)
    self.assertEqual(self._fwd(0), 2)
    self.assertTrue(self._tx(2))
    self.assertEqual(self._fwd(0), -1)

  def test_adas_side_not_blocked(self):
    self.assertTrue(self._tx(2))
    self.assertEqual(self._fwd(2), 0)

  def test_no_relay_malfunction(self):
    self.safety.safety_rx_hook(common.make_msg(2, ICC_SETTINGS, dat=ICC_FRAME))
    self.assertFalse(self.safety.get_relay_malfunction())


class TestFiskerIcc0x35B(_FiskerTest):
  """ICC_0x35B: optional relay, idle until openpilot's copies actually arrive."""
  ADDR = 0x35B

  def _tx(self, bus):
    return self.safety.safety_tx_hook(common.make_msg(bus, self.ADDR, 8))

  def _fwd(self, bus):
    return self.safety.safety_fwd_hook(bus, self.ADDR)

  def test_forwarded_while_not_relaying(self):
    for t in (0, ICC_TIMEOUT_US, 10 * ICC_TIMEOUT_US):
      self.safety.set_timer(t)
      self.assertEqual(self._fwd(0), 2)

  def test_blocked_while_relaying(self):
    t = 0
    for t in range(0, 5_000_000, 200_000):
      self.safety.set_timer(t)
      self.assertTrue(self._tx(2))
      self.assertEqual(self._fwd(0), -1)
    self.safety.set_timer(t + ICC_TIMEOUT_US)
    self.assertEqual(self._fwd(0), 2)

  def test_reset_on_init(self):
    self.assertTrue(self._tx(2))
    self.assertEqual(self._fwd(0), -1)
    self.safety.set_safety_hooks(FISKER, SECOC)
    self.assertEqual(self._fwd(0), 2)

  def test_independent_of_0x52a(self):
    self.safety.set_timer(ICC_TIMEOUT_US)
    self.assertTrue(self.safety.safety_tx_hook(common.make_msg(2, ICC_SETTINGS, dat=ICC_FRAME)))
    self.assertEqual(self._fwd(0), 2)
    self.safety.set_timer(2 * ICC_TIMEOUT_US)
    self.assertTrue(self._tx(2))
    self.assertEqual(self._fwd(0), -1)
    self.assertEqual(self.safety.safety_fwd_hook(0, ICC_SETTINGS), 2)


class TestFiskerRegenRequest(_FiskerTest):
  """ICC_0x610: openpilot may send the ICC's own regen request frame back to the VCU with only the regen level
  (byte 6 bits 6..5) changed, and only while the car is stopped."""
  ICC = bytes.fromhex("ff2903ff00f8d046")   # the ICC asking for High

  def _icc(self, dat=ICC):
    self.safety.safety_rx_hook(common.make_msg(0, 0x610, dat=dat))

  def _req(self, level, base=ICC, bus=0):
    d = bytearray(base)
    d[6] = (d[6] & ~0x60 & 0xFF) | (level << 5)
    return self.safety.safety_tx_hook(common.make_msg(bus, 0x610, dat=bytes(d)))

  def _moving(self, moving):
    d = bytearray(bytes.fromhex("f9f840006f4000ff"))   # ESP_0x115 in Park (route 00000028): counter set, speed 0
    d[3] = 1 if moving else 0                           # ESP_WhlSpd_RF low byte
    self.safety.safety_rx_hook(common.make_msg(0, 0x115, dat=bytes(d)))

  def test_needs_an_icc_frame_first(self):
    self.assertFalse(self._req(0))
    self._icc()
    self.assertTrue(self._req(0))

  def test_levels(self):
    self._icc()
    for level, ok in ((0, True), (1, True), (2, True), (3, False)):
      self.assertEqual(self._req(level), ok, level)

  def test_only_regen_bits_may_differ(self):
    self._icc()
    for i in range(8):
      for bit in range(8):
        if i == 6 and bit in (5, 6):
          continue
        d = bytearray(self.ICC)
        d[i] ^= 1 << bit
        self.assertFalse(self._req(0, base=bytes(d)), (i, bit))

  def test_follows_the_latest_icc_frame(self):
    self._icc()
    newer = bytes.fromhex("ff2903ff00f8b047")
    self._icc(newer)
    self.assertFalse(self._req(0))
    self.assertTrue(self._req(0, base=newer))

  def test_not_while_moving(self):
    self._icc()
    self._moving(True)
    self.assertFalse(self._req(0))
    self._moving(False)
    self.assertTrue(self._req(0))

  def test_vehicle_bus_only(self):
    self._icc()
    for bus in (1, 2):
      self.assertFalse(self._req(0, bus=bus))

  def test_reset_on_init(self):
    self._icc()
    self.safety.set_safety_hooks(FISKER, SECOC)
    self.assertFalse(self._req(0))

  def test_icc_frame_still_forwarded(self):
    self._icc()
    self.assertTrue(self._req(0))
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x610), 2)


class TestFiskerVehicleMoving(_FiskerTest):
  """ESP_0x115 ESP_WhlSpd_RF (Motorola start 21, 14 bits): data[2] low 6 bits + data[3]. data[1] holds the
  AliveCounter and must not count as speed."""

  def _rx(self, hexframe):
    self.safety.safety_rx_hook(common.make_msg(0, 0x115, dat=bytes.fromhex(hexframe)))

  def test_parked_frames_are_not_moving(self):
    for frame in ("f9f840006f4000ff", "a4f940006f4000ff", "43fa40006f4000ff", "1efb40006f4000ff"):   # route 00000028
      self._rx(frame)
      self.assertFalse(self.safety.get_vehicle_moving(), frame)

  def test_speed_bits(self):
    for b2, b3, moving in ((0x40, 0x00, False), (0x40, 0x01, True), (0x41, 0x00, True), (0x7F, 0xFF, True),
                           (0xC0, 0x00, False)):
      self._rx(f"00ff{b2:02x}{b3:02x}6f4000ff")
      self.assertEqual(self.safety.get_vehicle_moving(), moving, (b2, b3))


class TestFiskerCruiseState(_FiskerTest):
  """Engagement follows the ADAS ACC state (0x313, bus 2) or, without ACC coded, VCU basic cruise (0x358)."""
  ENGAGED_STATES = {3, 4, 5, 6, 11}

  def _acc(self, state, addr=0x313, bus=2):
    self.safety.safety_rx_hook(_state_msg(addr, bus, state))

  def test_engaged_states(self):
    for state in range(16):
      with self.subTest(state=state):
        self._acc(0)
        self.assertFalse(self.safety.get_controls_allowed())
        self._acc(state)
        self.assertEqual(self.safety.get_controls_allowed(), state in self.ENGAGED_STATES)

  def test_disengage_on_acc_exit(self):
    for state in set(range(16)) - self.ENGAGED_STATES:
      with self.subTest(state=state):
        self._acc(0)
        self._acc(3)
        self.assertTrue(self.safety.get_controls_allowed())
        self._acc(state)
        self.assertFalse(self.safety.get_controls_allowed())

  def test_stays_engaged_through_standstill(self):
    self._acc(0)
    for state in (3, 5, 6, 11, 3, 4):
      self._acc(state)
      self.assertTrue(self.safety.get_controls_allowed())

  def test_other_sources_ignored(self):
    for addr, bus in ((0x358, 2), (0x313, 0)):
      with self.subTest(addr=hex(addr), bus=bus):
        self._acc(0)
        self._acc(3, addr=addr, bus=bus)
        self.assertFalse(self.safety.get_controls_allowed())

  def test_vcu_basic_cruise(self):
    for state in range(16):
      with self.subTest(state=state):
        self._acc(0)
        self._acc(0, addr=0x358, bus=0)
        self._acc(state, addr=0x358, bus=0)
        self.assertEqual(self.safety.get_controls_allowed(), state in (3, 4))
        self.assertEqual(self.safety.get_acc_main_on(), state not in (0, 1, 9, 10))

  def test_adas_off_does_not_drop_vcu_cruise(self):
    self._acc(3, addr=0x358, bus=0)
    self.assertTrue(self.safety.get_controls_allowed())
    self._acc(0)
    self.assertTrue(self.safety.get_controls_allowed())
    self._acc(2, addr=0x358, bus=0)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_acc_main_follows_adas_state(self):
    for state in range(12):
      with self.subTest(state=state):
        self._acc(0)
        self._acc(state)
        self.assertEqual(self.safety.get_acc_main_on(), state not in (0, 1, 9, 10))

  def test_deactivation_failure_blip_keeps_acc_main(self):
    # ADAS 3.1.1: Active -> Deactivation -> Failure (20-160 ms) -> Standby on every disengage
    self.safety.set_timer(1_000_000)
    for state in (3, 7, 10):
      self._acc(state)
      self.assertTrue(self.safety.get_acc_main_on(), state)
    self.safety.set_timer(1_000_000 + ACC_FAIL_GRACE_US - 1)
    self._acc(10)
    self.assertTrue(self.safety.get_acc_main_on())
    self._acc(2)
    self.assertTrue(self.safety.get_acc_main_on())

  def test_persistent_failure_drops_acc_main(self):
    self.safety.set_timer(1_000_000)
    self._acc(3)
    self._acc(10)
    self.assertTrue(self.safety.get_acc_main_on())
    self.safety.set_timer(1_000_000 + ACC_FAIL_GRACE_US)
    self._acc(10)
    self.assertFalse(self.safety.get_acc_main_on())

  def test_standby_failure_gets_the_long_grace(self):
    # Lateral only (ACC Standby): the ADAS's ~2.3 s highway ACC_fault keeps ACC main for up to 3 s.
    self.safety.set_timer(1_000_000)
    self._acc(2)
    self._acc(10)
    self.safety.set_timer(1_000_000 + 2_300_000)
    self._acc(10)
    self.assertTrue(self.safety.get_acc_main_on())
    self.safety.set_timer(1_000_000 + ACC_FAIL_GRACE_STANDBY_US - 1)
    self._acc(10)
    self.assertTrue(self.safety.get_acc_main_on())
    self.safety.set_timer(1_000_000 + ACC_FAIL_GRACE_STANDBY_US)
    self._acc(10)
    self.assertFalse(self.safety.get_acc_main_on())

  def test_engaged_failure_keeps_the_short_grace(self):
    self.safety.set_timer(1_000_000)
    self._acc(3)
    self._acc(10)
    self.safety.set_timer(1_000_000 + ACC_FAIL_GRACE_US)
    self._acc(10)
    self.assertFalse(self.safety.get_acc_main_on())

  def test_failure_after_off_is_not_a_blip(self):
    self.safety.set_timer(1_000_000)
    self._acc(3)
    self._acc(0)
    self.assertFalse(self.safety.get_acc_main_on())
    self._acc(10)
    self.assertFalse(self.safety.get_acc_main_on())


class TestFiskerSteerBaselineResync(_FiskerTest):
  """While not injecting, the angle rate-limiter baseline tracks the measured wheel angle, so a re-engage
  after the wheel moved isn't rejected (cruise stays on, so the generic reset doesn't fire)."""

  def _meas(self, deg):
    raw = int(deg * 16) + ANGLE_ZERO
    dat = bytearray(8)
    dat[2] = (raw >> 8) & 0xFF
    dat[3] = raw & 0xFF
    self.safety.safety_rx_hook(common.make_msg(0, 0x1C2, dat=bytes(dat)))

  def test_baseline_tracks_measured_while_not_armed(self):
    self.safety.safety_rx_hook(_state_msg(0x313, 2, 3))
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_timer(1_000_000)
    for _ in range(5):
      self._meas(40.0)
    self.assertEqual(self.safety.get_desired_angle_last(), int(40.0 * 16))


class TestFiskerSecOCCandidate(_FiskerTest):
  """0x1D0 substitution: candidates (0x5D0, bus 1) are buffered and never sent; the ADAS's own 0x1D0 is
  replaced on its way to the EPS by the candidate stamped for its exact byte 4, dropped when armed with
  no valid match, and forwarded unchanged when disarmed."""

  def setUp(self):
    super().setUp()
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(1_000_000)

  def _cand(self, wire, **kw):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x5D0, 1, _steer_frame(wire, **kw)))

  def _oem(self, wire, **kw):
    """Forward the ADAS's 0x1D0 for this wire counter: (destination bus, payload the EPS gets or None)."""
    packet = libsafety_py.make_CANPacket(0x1D0, 2, _steer_frame(wire, **kw))
    self.assertTrue(self.safety.safety_uses_forward_transform(packet))
    output = libsafety_py.new_CANPacket()
    replaced = libsafety_py.ffi.new('bool *')
    bus = self.safety.safety_fwd_output_hook(packet, output, replaced)
    if bus < 0:
      return bus, None
    src = output if replaced[0] else packet
    return bus, bytes(src[0].data[0:8])

  def test_candidates_never_transmitted(self):
    for c in range(10, 15):
      self.assertFalse(self._cand(c, tag=c), "candidates are buffered, never put on the radar link")

  def test_only_0x1d0_from_adas_is_transformed(self):
    for addr, bus in ((0x1D0, 0), (0x1C0, 2), (0x121, 2)):
      packet = libsafety_py.make_CANPacket(addr, bus, bytes(8))
      self.assertFalse(self.safety.safety_uses_forward_transform(packet), (hex(addr), bus))

  def test_armed_substitution(self):
    for c in range(10, 15):
      self._cand(c, tag=c)
    bus, data = self._oem(12, tag=0xAA)
    self.assertEqual(bus, 0)
    self.assertEqual(data[5], 12, "the ADAS payload is replaced by the candidate for counter 12")

  def test_no_candidate_drops(self):
    for c in range(10, 15):
      self._cand(c, tag=c)
    self.assertEqual(self._oem(20, tag=0xAA)[0], -1, "armed with no match: drop, never a wrong frame")

  def test_wrong_reset_window_drops(self):
    self._cand(12, rflag=0, tag=12)
    self.assertEqual(self._oem(12, rflag=1, tag=0xAA)[0], -1)

  def test_stale_candidate_drops_while_armed(self):
    self._cand(12, tag=12)
    self.safety.set_timer(1_000_000 + CAND_US - 10)
    self._cand(13, tag=13)                      # keeps the pool armed
    self.safety.set_timer(1_000_000 + CAND_US)  # candidate 12 is now stale
    self.assertEqual(self._oem(12, tag=0xAA)[0], -1)
    self.assertEqual(self._oem(13, tag=0xAA)[1][5], 13)

  def test_disarmed_passthrough(self):
    self._cand(12, tag=12)
    self.safety.set_timer(1_000_000 + 4 * CAND_US)
    bus, data = self._oem(12, tag=0xAA)
    self.assertEqual(bus, 0)
    self.assertEqual(data[5], 0xAA, "disarmed: the ADAS's own 0x1D0 passes unchanged")

  def test_not_armed_at_boot(self):
    # timer near 0 with no candidate ever sent: must pass the ADAS frame through, not drop it
    self.safety.set_timer(10)
    self.assertEqual(self._oem(12, tag=0xAA)[1][5], 0xAA)

  def test_reinit_forgets_candidates(self):
    self._cand(12, tag=12)
    self.safety.set_safety_hooks(FISKER, SECOC)
    self.assertEqual(self._oem(12, tag=0xAA)[1][5], 0xAA)

  def test_bad_angle_candidate_dropped(self):
    self._cand(12, angle_raw=ANGLE_ZERO + 5000, tag=12)   # far past the rate limit
    self.assertEqual(self._oem(12, tag=0xAA)[0], -1)

  def test_candidates_block_adas_lateral_activation(self):
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1C0), 0)
    self._cand(12, tag=12)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1C0), -1)
    self.safety.set_timer(1_000_000 + LAT_TIMEOUT_US)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1C0), 0)


class TestFiskerIgnition(unittest.TestCase):
  """Ignition from BCM_0x333.BCM_PwrMod (4 = Run), trusted only while the AliveCounter steps by one."""

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()

  @staticmethod
  def _msg(counter, pwr_mode):
    dat = bytearray(8)
    dat[1] = counter & 0xF
    dat[2] = (pwr_mode & 0x7) << 3
    return common.make_msg(0, 0x333, dat=bytes(dat))

  def test_ignition_on(self):
    for i in range(15):
      self.safety.init_tests()
      self.safety.ignition_can_hook(self._msg(i, 4))
      self.assertFalse(self.safety.get_ignition_can())
      self.safety.ignition_can_hook(self._msg((i + 1) % 15, 4))
      self.assertTrue(self.safety.get_ignition_can())

  def test_ignition_off(self):
    for counter, mode, on in ((0, 4, False), (1, 4, True), (2, 2, False), (3, 4, True), (4, 0, False)):
      self.safety.ignition_can_hook(self._msg(counter, mode))
      self.assertEqual(self.safety.get_ignition_can(), on, (counter, mode))

  def test_counter_jump_ignored(self):
    self.safety.ignition_can_hook(self._msg(0, 4))
    self.safety.ignition_can_hook(self._msg(5, 4))
    self.assertFalse(self.safety.get_ignition_can())


class TestFiskerAol(unittest.TestCase):
  """Always On Lateral (alternativeExperience 32): a physical grant, joined by a later host request."""
  RX = ((0x115, 0), (0x318, 0), (0x1C2, 0), (0x1C4, 0), (0x358, 0))
  REQ = bytes([0, 0, 0, 1 << 6, 0, 0, 0, 0])   # 0x1C0 ADAS_LatCtrl_Req = Angle_request_active

  def setUp(self, experience=32):
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()
    self.safety.set_alternative_experience(experience)
    self.assertEqual(self.safety.set_safety_hooks(FISKER, SECOC), 0)
    self.safety.set_aol_test_heartbeat(True)
    self.t = 0
    self.acc = 2       # ADAS Standby: ACC main on, not engaged
    self.button = 0

  def tick(self, n=1, *, acc=None, button=None, skip_acc=False):
    if acc is not None:
      self.acc = acc
    if button is not None:
      self.button = button
    for _ in range(n):
      self.t += 10_000
      self.safety.set_timer(self.t)
      for addr, bus in self.RX:
        self.safety.safety_rx_hook(common.make_msg(bus, addr, 8))
      if not skip_acc:
        self.safety.safety_rx_hook(_state_msg(0x313, 2, self.acc))
      mfs = bytearray(8)
      mfs[4] = self.button & 3     # MFS_RiBtnSouth
      self.safety.safety_rx_hook(common.make_msg(0, 0x514, dat=bytes(mfs)))
      self.safety.safety_tick()

  def request(self, mask=1):
    self.safety.aol_set_host_request(mask)
    return self.safety.aol_get_permission_mask()

  def lat_tx(self):
    return self.safety.safety_tx_hook(common.make_msg(0, 0x1C0, dat=self.REQ))

  def engage(self):
    self.tick(20)
    self.assertEqual(self.request(), 0)
    self.tick(acc=3)
    self.assertTrue(self.safety.get_controls_allowed())
    self.tick()
    self.assertEqual(self.request(), 1)

  def test_policy_only_with_aol_experience(self):
    self.setUp(experience=0)
    self.tick(20, acc=3)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.lat_tx())       # ordinary: lateral follows controls_allowed
    self.tick(acc=2)
    self.assertFalse(self.lat_tx())

  def test_no_lateral_without_a_grant(self):
    self.tick(20)
    for _ in range(5):
      self.tick()
      self.assertEqual(self.request(), 0)
      self.assertFalse(self.lat_tx())

  def test_engagement_grants_and_survives_acc_cancel(self):
    self.engage()
    self.assertTrue(self.lat_tx())
    self.tick(acc=2)                     # brake / cancel: ACC back to Standby
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(self.request(), 1)
    self.assertTrue(self.lat_tx())

  def test_acc_main_off_clears(self):
    self.engage()
    self.tick(acc=0)
    self.assertEqual(self.request(), 0)
    self.assertFalse(self.lat_tx())
    self.tick(5, acc=2)                  # main back on: no new grant without a physical event
    self.assertEqual(self.request(), 0)

  def test_failure_blip_keeps_the_token(self):
    self.engage()
    self.tick(acc=9)                     # ADAS deactivation blip, inside the grace window
    self.assertEqual(self.request(), 1)
    self.tick(60, acc=9)                 # a real failure outlasts the grace
    self.assertEqual(self.request(), 0)

  def test_never_grants_longitudinal(self):
    self.engage()
    self.assertEqual(self.request(3), 1)

  def test_lkas_button_toggles(self):
    self.tick(20)
    self.tick(button=2)
    self.tick()
    self.assertEqual(self.request(), 1)
    self.assertTrue(self.lat_tx())
    self.tick(3)                         # held: no repeat
    self.assertEqual(self.request(), 1)
    self.tick(button=0)
    self.assertEqual(self.request(), 1)
    self.tick(button=1)                  # next press withdraws
    self.assertEqual(self.request(), 0)
    self.assertFalse(self.lat_tx())

  def test_lkas_button_needs_acc_main(self):
    self.tick(20, acc=0)
    self.tick(button=2)
    self.tick()
    self.assertEqual(self.request(), 0)

  def test_grant_needs_a_strictly_later_request(self):
    self.tick(20)
    self.tick(button=2)
    self.assertEqual(self.request(), 0)  # same timestamp as the grant
    self.assertEqual(self.safety.aol_get_permission_mask(), 0)

  def test_pending_grant_expires(self):
    self.tick(20)
    self.tick(button=2)
    self.tick(31)                        # > AOL_HOST_REQUEST_TIMEOUT_US with no host request
    self.assertEqual(self.request(), 0)

  def test_host_request_timeout_clears(self):
    self.engage()
    self.tick(31)
    self.assertEqual(self.safety.aol_get_permission_mask(), 0)
    self.assertEqual(self.request(), 0)

  def test_heartbeat_loss_clears(self):
    self.engage()
    self.safety.set_aol_test_heartbeat(False)
    self.assertEqual(self.request(), 0)
    self.safety.set_aol_test_heartbeat(True)
    self.tick()
    self.assertEqual(self.request(), 0)

  def test_rx_loss_clears(self):
    self.engage()
    self.tick(30, skip_acc=True)         # 0x313 stops: rx checks go stale
    self.safety.aol_set_host_request(1)
    self.assertEqual(self.safety.aol_get_permission_mask(), 0)
    self.tick(5)
    self.assertEqual(self.request(), 0)


if __name__ == "__main__":
  unittest.main()
