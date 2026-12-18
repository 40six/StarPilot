import os
import tempfile
from types import SimpleNamespace

import pytest
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.fisker.interface import CarInterface
from opendbc.car.fisker.values import CAR, FiskerFlagsSP
from openpilot.starpilot.car.fisker import model_smoothing, preferences

GearShifter = structs.CarState.GearShifter


class DirParams:
  """read_saved only needs get_param_path; the compiled params registry isn't involved."""
  def __init__(self, path):
    self.path = path

  def get_param_path(self, key):
    return os.path.join(self.path, key)

  def put(self, key, raw):
    with open(self.get_param_path(key), 'wb') as f:
      f.write(raw)


@pytest.fixture
def params():
  return DirParams(tempfile.mkdtemp())


def test_missing_values_are_the_baseline(params):
  assert preferences.flags(params, enabled=True) == 0


@pytest.mark.parametrize(('key', 'raw', 'flag'), [
  ('FiskerACCAutoSpeed', b'0', FiskerFlagsSP.ACC_AUTO_SPEED_OFF),
  ('FiskerACCTerrain', b'1', FiskerFlagsSP.ACC_TERRAIN_ON),
  ('FiskerLateralLCA', b'1', FiskerFlagsSP.LAT_CTRL_LCA),
  ('FiskerFollowDriver', b'0', FiskerFlagsSP.FOLLOW_DRIVER_OFF),
])
def test_each_setting_maps_to_its_flag(params, key, raw, flag):
  params.put(key, raw)
  assert preferences.flags(params, enabled=True) == int(flag)
  assert preferences.flags(params, enabled=False) == 0    # Safe Mode / openpilot disabled
  params.put(key, b'1' if raw == b'0' else b'0')          # explicit default value
  assert preferences.flags(params, enabled=True) == 0


def test_invalid_saved_values_fall_back(params):
  for setting in preferences.SETTINGS:
    params.put(setting.key, b'yes')
  assert preferences.flags(params, enabled=True) == 0


def test_all_flags(params):
  for setting in preferences.SETTINGS:
    params.put(setting.key, b'0' if setting.default else b'1')
  assert preferences.flags(params, enabled=True) == 15


def test_keys_registered():
  here = os.path.dirname(__file__)
  root = os.path.normpath(os.path.join(here, '..', '..', '..', '..'))
  with open(os.path.join(root, 'common', 'params_keys.h')) as f:
    registry = f.read()
  from openpilot.starpilot.ui.feature_defaults import BOOL_DEFAULTS
  from openpilot.starpilot.ui.vehicle_bool import VEHICLE_BOOL_KEYS, confirmation_question
  from openpilot.starpilot.galaxy.restart_needs import CAR as RESTART_CAR, need
  for setting in preferences.SETTINGS:
    assert f'{{"{setting.key}", {{PERSISTENT, BOOL, "{int(setting.default)}"}}}}' in registry
    assert BOOL_DEFAULTS[setting.key] is setting.default
    assert setting.key in VEHICLE_BOOL_KEYS
    question = confirmation_question(SimpleNamespace(key=setting.key, value='On'))
    assert question.startswith('Enable') and 'next startup' in question
    assert need(setting.key, 'Off', 'On') == RESTART_CAR


def test_controller_receives_flags():
  from openpilot.starpilot.vehicle_preferences import VehicleStartupPreferences
  cp = CarInterface.get_params(CAR.FISKER_OCEAN, gen_empty_fingerprint(), [], False, False, False)
  ci = CarInterface(cp)
  assert ci.CC._fisker_flags() == 0 and ci.CC.follow_driver
  VehicleStartupPreferences(fisker_flags=int(FiskerFlagsSP.FOLLOW_DRIVER_OFF | FiskerFlagsSP.LAT_CTRL_LCA)).configure_controller(ci)
  assert ci.CC._fisker_flags() == 12
  assert not ci.CC.follow_driver
  ci.CC.fisker_flags = 0
  ci.CC.follow_driver = False     # the /data file switch still turns it off on its own
  assert not ci.CC.follow_driver


def test_drive_modes_are_drivable_gears():
  assert set(CarInterface.DRIVABLE_GEARS) == {GearShifter.eco, GearShifter.sport}


def test_can_ignition_only_offered():
  from openpilot.starpilot.panda_wake import supported_keys
  cp = CarInterface.get_params(CAR.FISKER_OCEAN, gen_empty_fingerprint(), [], False, False, False)
  assert supported_keys(cp) == ('IgnoreIgnitionLine',)


@pytest.mark.parametrize(('v_ego', 'expected'), [(0.0, 0.4), (2.0, 0.4), (5.0, 0.2), (8.0, 0.0), (30.0, 0.0)])
def test_low_speed_smoothing_schedule(v_ego, expected):
  cp = CarInterface.get_params(CAR.FISKER_OCEAN, gen_empty_fingerprint(), [], False, False, False)
  assert model_smoothing.seconds(v_ego, model_smoothing.maximum(cp)) == pytest.approx(expected)


def test_smoothing_only_for_an_active_fisker():
  cp = CarInterface.get_params(CAR.FISKER_OCEAN, gen_empty_fingerprint(), [], False, False, False)
  cp.passive = True
  assert model_smoothing.maximum(cp) == 0.
  assert model_smoothing.maximum(SimpleNamespace(brand='toyota', passive=False, dashcamOnly=False, notCar=False)) == 0.
  assert model_smoothing.seconds(float('nan'), 0.4) == 0.
