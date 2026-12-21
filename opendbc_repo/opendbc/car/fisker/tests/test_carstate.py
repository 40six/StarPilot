"""
Cruise state comes from the ADAS module's ACC (ADAS_0x313 / ADAS_0x31C on bus 2), or from the
VCU's basic cruise (VCU_0x358 on bus 0) on cars without ACC coded.
"""

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.fisker.carstate import ACC_FAULT_FRAMES, ACC_FAULT_FRAMES_STANDBY, CarState
from opendbc.car.fisker.interface import CarInterface
from opendbc.car.fisker.values import CANBUS, CAR, DBC

# ADAS_Sts_ACC_ICC -> (enabled, available, standstill)
ACC_STATES = {
  0: (False, False, False),   # ACC_Off
  1: (False, False, False),   # Initialization
  2: (False, True, False),    # Standby
  3: (True, True, False),     # Active
  4: (True, True, False),     # Override
  5: (True, True, True),      # Standstill_active
  6: (True, True, True),      # Standstill_wait
  7: (False, True, False),    # Deactivation_brake
  8: (False, True, False),    # Deactivation_other
  9: (False, False, False),   # Failure_reversible
  10: (False, False, False),  # Failure_irreversible
  11: (True, True, True),     # Standstill_GoNotification
}


def run_carstate(acc_state: int, set_speed: int, mph: bool, vcu_state: int = 0, vcu_set_speed: int = 255):
  CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  CS = CarState(CP)
  parsers = CS.get_can_parsers(CP)
  packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])

  frames = [
    packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": acc_state}),
    packer.make_can_msg("ADAS_0x31C", CANBUS.cam, {"ADAS_AccTrgSpdDisp": set_speed}),
    # ACC set speed unit follows the cluster's own unit (ICC_DispVehSpdUnit), not the
    # unreliable ADAS_DispSpdUnit_ACC bit — see carstate.py.
    packer.make_can_msg("ICC_0x531", CANBUS.pt, {"ICC_DispVehSpdUnit": int(mph)}),
    packer.make_can_msg("VCU_0x358", CANBUS.pt, {"VCU_Sts_CC_ICC": vcu_state, "VCU_CcTrgSpdDisp": vcu_set_speed}),
  ]
  for cp in parsers.values():
    cp.update([(0, frames)])
  ret = CS.update(parsers)
  return ret


@pytest.mark.parametrize("acc_state", ACC_STATES)
def test_cruise_state_from_adas_acc(acc_state):
  ret = run_carstate(acc_state, 100, mph=False)
  enabled, available, standstill = ACC_STATES[acc_state]
  assert ret.cruiseState.enabled == enabled
  assert ret.cruiseState.available == available
  assert ret.cruiseState.standstill == standstill


@pytest.mark.parametrize("set_speed,mph,expected", [
  (100, False, 100 * CV.KPH_TO_MS),
  (65, True, 65 * CV.MPH_TO_MS),
  (255, False, 0.0),  # no_display
])
def test_cruise_set_speed(set_speed, mph, expected):
  ret = run_carstate(3, set_speed, mph)
  assert ret.cruiseState.speed == pytest.approx(expected)
  assert ret.cruiseState.speedCluster == pytest.approx(expected)


# VCU_Sts_CC_ICC -> (enabled, available); basic cruise has no standstill states
VCU_STATES = {0: (False, False), 1: (False, False), 2: (False, True), 3: (True, True),
              4: (True, True), 9: (False, False), 10: (False, False)}


@pytest.mark.parametrize("vcu_state", VCU_STATES)
def test_cruise_state_from_vcu_basic_cruise(vcu_state):
  ret = run_carstate(0, 255, mph=True, vcu_state=vcu_state, vcu_set_speed=55)
  enabled, available = VCU_STATES[vcu_state]
  assert ret.cruiseState.enabled == enabled
  assert ret.cruiseState.available == available
  assert not ret.cruiseState.standstill
  if available:
    assert ret.cruiseState.speed == pytest.approx(55 * CV.MPH_TO_MS)


def _acc_faulted_sequence(states, gear):
  """Feed one ADAS_0x313 frame per ACC state at the given VCU_GearSig and return accFaulted after each."""
  CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  CS = CarState(CP)
  parsers = CS.get_can_parsers(CP)
  packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])
  out = []
  for acc_state in states:
    frames = [
      packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": acc_state}),
      packer.make_can_msg("VCU_0x214", CANBUS.pt, {"VCU_GearSig": gear}),
    ]
    for cp in parsers.values():
      cp.update([(0, frames)])
    ret = CS.update(parsers)
    out.append(ret.accFaulted)
  return out


@pytest.mark.parametrize("gear", [1, 2, 3, 0])  # park, neutral, reverse, unknown (mid-shift)
def test_acc_unavailable_in_park_and_reverse_is_not_a_fault(gear):
  # ADAS 3.1.1 holds Failure_reversible the whole time the car is out of a driving gear
  assert not any(_acc_faulted_sequence([9] * (ACC_FAULT_FRAMES * 3), gear))


def test_acc_deactivation_blip_is_not_a_fault():
  # Active -> Deactivation_brake -> Failure_irreversible for 2 frames -> Standby, in Drive
  assert not any(_acc_faulted_sequence([3, 7, 10, 10, 2, 2], gear=4))


def _available_sequence(states, gear=4):
  CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  CS = CarState(CP)
  parsers = CS.get_can_parsers(CP)
  packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])
  out = []
  for acc_state in states:
    frames = [packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": acc_state}),
              packer.make_can_msg("VCU_0x214", CANBUS.pt, {"VCU_GearSig": gear})]
    for cp in parsers.values():
      cp.update([(0, frames)])
    ret = CS.update(parsers)
    out.append(ret.cruiseState.available)
  return out


def test_deactivation_blip_keeps_cruise_available():
  # Main-cruise Always On Lateral follows cruiseState.available every frame; the ADAS's Failure
  # blip on an ACC disengage must not end the lateral session.
  assert all(_available_sequence([3, 8, 10, 10, 10, 2, 2]))


def test_persistent_failure_and_off_are_not_available():
  out = _available_sequence([3] + [10] * (ACC_FAULT_FRAMES + 5))
  assert all(out[:ACC_FAULT_FRAMES]) and not any(out[ACC_FAULT_FRAMES + 1:])
  assert _available_sequence([0, 10, 10]) == [False, False, False]        # failure after Off: not a blip
  assert _available_sequence([3, 10, 10], gear=1) == [True, False, False]  # Park: ACC unavailable


def test_standby_failure_gets_the_long_grace():
  # ACC in Standby (lateral only): an ADAS ACC failure stays available and unfaulted for ACC_FAULT_FRAMES_STANDBY,
  # then counts as a fault; engaged ACC keeps the short grace.
  seq = [2] + [10] * (ACC_FAULT_FRAMES_STANDBY + 5)
  avail, faulted = _available_sequence(seq), _acc_faulted_sequence(seq, gear=4)
  assert all(avail[:ACC_FAULT_FRAMES_STANDBY]) and not any(avail[ACC_FAULT_FRAMES_STANDBY + 1:])
  assert not any(faulted[:ACC_FAULT_FRAMES_STANDBY]) and all(faulted[ACC_FAULT_FRAMES_STANDBY + 1:])
  engaged = _acc_faulted_sequence([3] + [10] * (ACC_FAULT_FRAMES + 1), gear=4)
  assert not any(engaged[:ACC_FAULT_FRAMES]) and engaged[-1]
  # A 2.3 s highway fault from Standby (route 0000001b seg 7) rides through.
  assert all(_available_sequence([2] + [10] * 234 + [2]))


@pytest.mark.parametrize("acc_state", [9, 10])
def test_persistent_acc_failure_in_drive_is_a_fault(acc_state):
  out = _acc_faulted_sequence([acc_state] * ACC_FAULT_FRAMES, gear=4)
  assert not any(out[:-1])
  assert out[-1]


def _feed_1d0(cs, parsers, packer, frames):
  """Feed a sequence of (wire, rflag) ADAS_0x1D0 frames and return the reconstructed
  full counters (CS.oem_1d0_secoc_full_ctr after each)."""
  out = []
  for wire, rflag in frames:
    msg = packer.make_can_msg("ADAS_0x1D0", CANBUS.cam,
                              {"ADAS_1D0_SSecOC_Fresh_Byte0": ((wire & 0x3F) << 2) | (rflag & 0x3)})
    for cp in parsers.values():
      cp.update([(0, [msg])])
    cs.update(parsers)
    out.append(cs.oem_1d0_secoc_full_ctr)
  return out


def test_secoc_full_counter_restarts_cleanly_across_reset():
  # The OEM 0x1D0 counter runs 1..102 per window (wire 1..63, wrap to 0..38), then the
  # window restarts at wire 1 with a new reset flag. The reconstructed full counter must
  # follow 1..102 then restart at 1 — never gain an extra 64-frame wrap from the wire drop
  # at the restart (the on-vehicle abort=8: delivered counter ran OEM+64).
  CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  CS = CarState(CP)
  parsers = CS.get_can_parsers(CP)
  packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])

  # One full window on rflag=2: wire 1..63 (full 1..63), wire 0..38 (full 64..102).
  win = [(w, 2) for w in list(range(1, 64)) + list(range(39))]
  full = _feed_1d0(CS, parsers, packer, win)
  assert full == list(range(1, 103)), full[:5] + ["..."] + full[-3:]

  # Window restart: reset flag flips to 3, wire drops back to 1. Full must restart at 1,
  # not jump to 65 (= 64 + 1), which was the +64 bug.
  restart = _feed_1d0(CS, parsers, packer, [(1, 3), (2, 3), (3, 3)])
  assert restart == [1, 2, 3], restart


def test_icc_52a_not_seen_until_a_real_frame_arrives():
  # The parser serves zeroed defaults before the ICC's first 0x52A; spoofing those would send the
  # ADAS an all-zero settings frame, so the spoof stays off until a real frame is received.
  CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  CS = CarState(CP)
  parsers = CS.get_can_parsers(CP)
  packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])
  CS.update(parsers)
  assert not CS.icc_52a_seen
  msg = packer.make_can_msg("ICC_0x52A", CANBUS.pt, {"ICC_0x52AAliveCounter": 3})
  for cp in parsers.values():
    cp.update([(10_000_000, [msg])])
  CS.update(parsers)
  assert CS.icc_52a_seen and CS.icc_52a_alive == 3
