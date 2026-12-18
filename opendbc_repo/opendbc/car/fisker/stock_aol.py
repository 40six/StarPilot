"""Fisker Ocean stock-ACC Always On Lateral admission (lateral axis only)."""
from opendbc.car import structs
from opendbc.car.fisker.values import CAR, FiskerSafetyFlags

SECOC_PARAM = int(FiskerSafetyFlags.SECOC.value)


def qualified(cp, *, marked_only=False):
  try:
    return bool(cp.brand == 'fisker' and cp.carFingerprint == CAR.FISKER_OCEAN and
      not (cp.passive or cp.notCar or cp.dashcamOnly) and
      cp.fingerprintSource != structs.CarParams.FingerprintSource.fixed and
      cp.pcmCruise and not cp.openpilotLongitudinalControl and
      len(cp.safetyConfigs) == 1 and cp.safetyConfigs[0].safetyModel == structs.CarParams.SafetyModel.fisker and
      cp.safetyConfigs[0].safetyParam == SECOC_PARAM and
      cp.alternativeExperience in ((32,) if marked_only else (0, 32)))
  except (AttributeError, TypeError, ValueError, IndexError):
    return False


def temporary_restriction(cp, state):
  """Out of Drive, or an EPS soft mute: keep the latch while the panda denies lateral."""
  return bool(qualified(cp, marked_only=True) and state is not None and state.canValid and not state.canTimeout and
    not state.steerFaultPermanent and not state.accFaulted and
    (state.gearShifter != structs.CarState.GearShifter.drive or state.steerFaultTemporary))
