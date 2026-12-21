"""
Power-on regen level: once per drive, in Park, while the VCU still reports its power-on High, openpilot sends the
ICC's own regen request (ICC_0x610) back with the level set to REGEN_STARTUP_LEVEL, then leaves it alone.
"""

import random

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
import opendbc.car.fisker.carcontroller as ccmod
from opendbc.car.fisker.carcontroller import CarController
from opendbc.car.fisker.carstate import CarState
from opendbc.car.fisker.fiskercan import FiskerCAN
from opendbc.car.fisker.interface import CarInterface
from opendbc.car.fisker.values import CANBUS, CAR, DBC

DBC_NAME = "fisker_ocean_adas"
MSG = "ICC_0x610"
ICC_HIGH = bytes.fromhex("ff2903ff00f8d046")   # captured 2026-12-21 (byte 6: 0x90 Off, 0xB0 Normal, 0xD0 High)
GS = structs.CarState.GearShifter

rng = random.Random(0x610)
RANDOM_FRAMES = [bytes(rng.getrandbits(8) for _ in range(8)) for _ in range(50)]


def decode(frames: list[bytes]) -> list[dict[str, float]]:
  cp = CANParser(DBC_NAME, [(MSG, float('nan'))], CANBUS.pt)
  cp.update([(i * 100_000_000, [(0x610, f, CANBUS.pt)]) for i, f in enumerate(frames)])
  sigs = cp.vl_all[MSG]
  return [{s: v[i] for s, v in sigs.items()} for i in range(len(frames))]


def test_every_bit_round_trips():
  packer = CANPacker(DBC_NAME)
  for frame, values in zip(RANDOM_FRAMES, decode(RANDOM_FRAMES), strict=True):
    assert packer.make_can_msg(MSG, CANBUS.pt, values)[1] == frame


def test_regen_field_matches_the_capture():
  for byte6, level in ((0x90, 0), (0xB0, 1), (0xD0, 2)):
    frame = bytearray(ICC_HIGH)
    frame[6] = byte6
    assert decode([bytes(frame)])[0]["ICC_RegenLvlReq"] == level


@pytest.mark.parametrize("level", [0, 1, 2])
def test_request_changes_only_the_regen_bits(level):
  fcan = FiskerCAN(None, CANPacker(DBC_NAME))
  for frame, values in zip(RANDOM_FRAMES, decode(RANDOM_FRAMES), strict=True):
    addr, data, bus = fcan.create_icc_regen_req(values, level)
    assert (addr, bus) == (0x610, CANBUS.pt)
    assert [a ^ b for a, b in zip(frame, data, strict=True)][:6] == [0] * 6
    assert data[7] == frame[7]
    assert data[6] & ~0x60 & 0xFF == frame[6] & ~0x60 & 0xFF
    assert (data[6] >> 5) & 3 == level


def test_carstate_feedback_unknown_until_the_vcu_frame():
  cp = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  cs = CarState(cp)
  assert cs.regen_level == 3


@pytest.fixture
def controller(monkeypatch):
  monkeypatch.setattr(ccmod, "ANGLE_COMP_FILE", None)
  monkeypatch.setattr(ccmod, "FOLLOW_DRIVER_OFF_FILE", None)
  monkeypatch.setattr(ccmod, "REGEN_STARTUP_OFF_FILE", None)
  cp = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  cs = CarState(cp)
  return CarController(DBC[CAR.FISKER_OCEAN], cp), cs


def _tick(controller, cs, level, gear=GS.park, standstill=True, icc_frame=False):
  cs.regen_level = level
  cs.icc_0x610_frames = decode([ICC_HIGH]) if icc_frame else []
  cs.out = structs.CarState(gearShifter=gear, standstill=standstill)
  _, frames = controller.update(structs.CarControl().as_reader(), cs, 0)
  return [d for a, d, b in frames if a == 0x610]


def test_sends_off_after_the_icc_frame_then_stops(controller):
  cc, cs = controller
  assert _tick(cc, cs, 2) == []                            # waits for the ICC's frame
  sent = _tick(cc, cs, 2, icc_frame=True)
  assert len(sent) == 1 and (sent[0][6] >> 5) & 3 == 0
  assert _tick(cc, cs, 0, icc_frame=True) == []            # feedback followed: done
  for _ in range(ccmod.REGEN_STARTUP_WATCH_FRAMES + 50):
    assert _tick(cc, cs, 2, icc_frame=True) == []          # never again this drive, whatever the driver picks
  assert not cc.regen_startup_active


def test_burst_at_10hz_then_gives_up(controller):
  cc, cs = controller
  ticks = [i for i in range(400) if _tick(cc, cs, 2, icc_frame=(i % 100 == 0))]   # ICC frame at 1 Hz
  assert len(ticks) == ccmod.REGEN_STARTUP_TRIES == 20
  assert all(b - a == ccmod.REGEN_STARTUP_INTERVAL for a, b in zip(ticks, ticks[1:], strict=False))
  assert not cc.regen_startup_active


def test_burst_stops_when_the_feedback_follows(controller):
  cc, cs = controller
  sent = sum(len(_tick(cc, cs, 2, icc_frame=(i == 0))) for i in range(45))
  assert sent == 5
  assert all(_tick(cc, cs, 0 if i < 5 else 2) == [] for i in range(200))


@pytest.mark.parametrize("level,gear,standstill", [(1, GS.park, True), (0, GS.park, True), (2, GS.drive, True),
                                                   (2, GS.park, False), (2, GS.reverse, True)])
def test_leaves_it_alone_unless_parked_in_high(controller, level, gear, standstill):
  cc, cs = controller
  assert _tick(cc, cs, level, gear, standstill, icc_frame=True) == []
  assert _tick(cc, cs, 2, icc_frame=True) == []            # decided for the drive


def test_waits_while_unknown(controller):
  cc, cs = controller
  assert _tick(cc, cs, 3, icc_frame=True) == []
  assert _tick(cc, cs, 2, GS.unknown, icc_frame=True) == []
  assert len(_tick(cc, cs, 2, icc_frame=True)) == 1


def test_off_file_disables(controller, monkeypatch, tmp_path):
  off = tmp_path / "off"
  off.touch()
  monkeypatch.setattr(ccmod, "REGEN_STARTUP_OFF_FILE", str(off))
  _, cs = controller
  cc = CarController(DBC[CAR.FISKER_OCEAN], CarInterface.get_non_essential_params(CAR.FISKER_OCEAN))
  assert _tick(cc, cs, 2, icc_frame=True) == []
