"""Fisker Ocean (stock ACC): a normal ACC engagement or the LKAS button owns lateral intent.

The panda (opendbc safety modes/fisker_aol.h) grants its lateral token on the same two physical
events, so the host latch and the panda token agree. MFS_RiBtnNorth/East (mainCruise) also engage the
car's ACC, so they don't toggle the latch; the engagement itself arms it.
"""
from opendbc.car import structs
from opendbc.car.fisker.stock_aol import SECOC_PARAM, qualified, temporary_restriction
from openpilot.starpilot.aol.policy import AolVehiclePolicy
from openpilot.starpilot.aol.intent import AolCardIntent


def policy_for(cp):
  admitted = qualified(cp)
  return AolVehiclePolicy(intent_supported=admitted, settings_supported=admitted, runtime_supported=admitted,
    normal_runtime_supported=admitted, ordinary_axis_ack_required=qualified(cp, marked_only=True),
    explicit_latch=admitted, lkas_button_supported=True, alternative_experience_addition=32 if admitted else 0)


def native_profile_supported(model, param):
  return model == int(structs.CarParams.SafetyModel.fisker) and param == SECOC_PARAM


def native_accepts_cp(cp, model, param):
  return qualified(cp, marked_only=True) and native_profile_supported(model, param)


def native_latch_rejected(cp, native):
  return qualified(cp, marked_only=True) and native.requestedLateral and not native.lateralAllowed


def retain_on_native_denial(cp, native, state):
  return temporary_restriction(cp, state)


def ordinary_axis_request_allowed(cp, state):
  return qualified(cp, marked_only=True) and state.canValid and not state.canTimeout and not state.steerFaultPermanent


class FiskerStockCardIntent(AolCardIntent):
  observe_stock_engagement = True
  default_main_toggle = False

  def __init__(self, settings):
    super().__init__(settings, explicit_latch=True, lkas_button_supported=True)


def create_intent(cp, settings):
  return FiskerStockCardIntent(settings)
