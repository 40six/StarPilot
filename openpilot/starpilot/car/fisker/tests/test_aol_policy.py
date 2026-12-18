import pytest
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.fisker.interface import CarInterface
from opendbc.car.fisker.stock_aol import qualified, temporary_restriction
from opendbc.car.fisker.values import CAR
from openpilot.starpilot.aol.intent import AolSettings, ButtonType
from openpilot.starpilot.aol.vehicle import native_matches_cp, policy_for
from openpilot.starpilot.car.fisker import aol

GearShifter = structs.CarState.GearShifter
FISKER = int(structs.CarParams.SafetyModel.fisker)


def params(experience=0):
  cp = CarInterface.get_params(CAR.FISKER_OCEAN, gen_empty_fingerprint(), [], False, False, False)
  cp.alternativeExperience = experience
  return cp


def test_registered_ocean_is_admitted():
  cp = params()
  assert qualified(cp) and not qualified(cp, marked_only=True)
  policy = policy_for(cp)
  assert policy.intent_supported and policy.runtime_supported and policy.explicit_latch
  assert policy.lkas_button_supported
  assert policy.alternative_experience_addition == 32
  assert qualified(params(32), marked_only=True)


@pytest.mark.parametrize('mutation', ['fixed', 'passive', 'not_car', 'dashcam', 'multi_panda', 'no_secoc', 'long', 'experience'])
def test_rejects_unsupported_configuration(mutation):
  cp = params()
  if mutation == 'fixed':
    cp.fingerprintSource = structs.CarParams.FingerprintSource.fixed
  elif mutation == 'passive':
    cp.passive = True
  elif mutation == 'not_car':
    cp.notCar = True
  elif mutation == 'dashcam':
    cp.dashcamOnly = True
  elif mutation == 'multi_panda':
    cp.safetyConfigs = [cp.safetyConfigs[0], cp.safetyConfigs[0]]
  elif mutation == 'no_secoc':
    cp.safetyConfigs[0].safetyParam = 0
  elif mutation == 'long':
    cp.openpilotLongitudinalControl = True
  elif mutation == 'experience':
    cp.alternativeExperience = 1
  assert not qualified(cp)
  assert not policy_for(cp).intent_supported


def test_native_profile():
  assert aol.native_profile_supported(FISKER, 2)
  for model, param in ((FISKER, 0), (FISKER, 3), (FISKER - 1, 2)):
    assert not aol.native_profile_supported(model, param)
  assert aol.native_accepts_cp(params(32), FISKER, 2)
  assert not aol.native_accepts_cp(params(0), FISKER, 2)
  assert native_matches_cp(params(32), FISKER, 2)


def test_temporary_restriction():
  cp = params(32)
  for gear in (GearShifter.drive, GearShifter.eco, GearShifter.sport):
    assert not temporary_restriction(cp, structs.CarState(canValid=True, gearShifter=gear))
  for gear in (GearShifter.park, GearShifter.reverse, GearShifter.neutral):
    assert temporary_restriction(cp, structs.CarState(canValid=True, gearShifter=gear))
  assert temporary_restriction(cp, structs.CarState(canValid=True, gearShifter=GearShifter.drive, steerFaultTemporary=True))
  assert not temporary_restriction(cp, structs.CarState(canValid=True, gearShifter=GearShifter.park, steerFaultPermanent=True))
  assert not temporary_restriction(params(0), structs.CarState(canValid=True, gearShifter=GearShifter.park))


def _settings():
  return AolSettings(enabled=True, pause_brake_mps=0.0, lkas_action=0, main_action=0,
                     distance_actions=(0, 0, 0), cancel_actions=(0, 0, 0))


def _cs(*buttons):
  events = [structs.CarState.ButtonEvent(type=t, pressed=p) for t, p in buttons]
  return structs.CarState(canValid=True, gearShifter=GearShifter.drive, vEgo=20.0,
                          cruiseState=structs.CarState.CruiseState(available=True),
                          buttonEvents=events).as_reader()


def _press(intent, button, now_ns):
  intent.update(_cs((button, True)), now_ns=now_ns)
  intent.update(_cs((button, False)), now_ns=now_ns + 10_000_000)


def test_intent_lkas_toggles_and_main_does_not():
  intent = aol.create_intent(params(32), _settings())
  assert intent.explicit_latch and intent.observe_stock_engagement
  intent.update(_cs(), now_ns=1)
  assert not intent.allowed_latch
  _press(intent, ButtonType.mainCruise, 100_000_000)     # North/East engage ACC; never a toggle
  assert not intent.allowed_latch
  _press(intent, ButtonType.lkas, 200_000_000)
  assert intent.allowed_latch
  _press(intent, ButtonType.mainCruise, 300_000_000)
  assert intent.allowed_latch
  _press(intent, ButtonType.lkas, 400_000_000)
  assert not intent.allowed_latch


def test_intent_stock_engagement_arms():
  intent = aol.create_intent(params(32), _settings())
  cs = _cs()
  intent.update(cs, now_ns=1)
  common = dict(observation_valid=True, fault_active=False)
  intent.observe_full_engagement(cs, enabled=False, active=False, source_ns=10, now_ns=20, **common)
  assert not intent.allowed_latch
  intent.observe_full_engagement(cs, enabled=True, active=True, source_ns=30, now_ns=40, **common)
  assert intent.allowed_latch
