"""Fisker Ocean parked vehicle settings: ACC auto speed, ACC terrain, lateral type, follow the driver.

Each is read once at startup (VehicleStartupPreferences) and handed to the car controller as FiskerFlagsSP bits.
The flags are stored in whichever polarity makes "no flag set" the baseline the port shipped with, so a missing,
unreadable or Safe Mode value always falls back to: ACC auto speed on, terrain off, LKA lateral type,
follow the driver on.
"""

from dataclasses import dataclass, replace

from opendbc.car.fisker.values import FiskerFlagsSP
from openpilot.starpilot.saved_document import commit_exact
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.vehicle_selection import read_selection


@dataclass(frozen=True)
class Setting:
  key: str
  label: str
  reason: str
  default: bool
  flag: int          # FiskerFlagsSP bit set when the saved value differs from the default
  confirmation: str


SETTINGS = (
  Setting('FiskerACCAutoSpeed', 'ACC Auto Speed',
          "Lets the car's ACC adopt speed limits on its own (ICC auto-speed setting). Applies after the next startup.",
          True, int(FiskerFlagsSP.ACC_AUTO_SPEED_OFF), "the car's ACC auto speed"),
  Setting('FiskerACCTerrain', 'ACC Terrain Mode',
          "Turns on the car's ACC terrain setting. Applies after the next startup.",
          False, int(FiskerFlagsSP.ACC_TERRAIN_ON), "the car's ACC terrain mode"),
  Setting('FiskerLateralLCA', 'Lane Centering Steering Type',
          "Request steering as lane centering (LCA/TJA) instead of lane keeping (LKA). Applies after the next startup.",
          False, int(FiskerFlagsSP.LAT_CTRL_LCA), "lane-centering steering requests"),
  Setting('FiskerFollowDriver', 'Follow the Driver',
          "Keep steering engaged while you turn the wheel, blending back to openpilot when you let go; a hard push "
          "still hands steering back. Applies after the next startup.",
          True, int(FiskerFlagsSP.FOLLOW_DRIVER_OFF), "follow-the-driver steering"),
)
KEYS = frozenset(s.key for s in SETTINGS)
_BY_KEY = {s.key: s for s in SETTINGS}


def flags(params, *, enabled: bool) -> int:
  """FiskerFlagsSP for this startup. Anything but an explicit, readable non-default value is the baseline."""
  result = 0
  if not enabled:
    return result
  for setting in SETTINGS:
    try:
      raw, readable = read_saved(params, setting.key, 8)
    except (OSError, TypeError, ValueError):
      continue
    if readable and raw in (b'0', b'1') and (raw == b'1') != setting.default:
      result |= setting.flag
  return result


def capability(owner):
  cp = owner.vehicle_params()
  if getattr(cp, 'brand', None) != 'fisker' or cp.passive or cp.dashcamOnly or cp.notCar:
    return None
  selection = read_selection(owner.params)
  return (str(cp.carFingerprint), str(cp.brand), selection.raw) if selection.readable and selection.valid else None


def confirmation_question(request):
  verb = 'Enable' if request.value == 'On' else 'Disable'
  return f"{verb} {_BY_KEY[request.key].confirmation} after the next startup?"


def apply(owner, request):
  if (request.key not in KEYS or not request.confirmation or request.value not in ('Off', 'On') or
      request.dependencies):
    return False

  def authorized():
    return bool(
      owner.authority('parked_preferences')
      and request.capability is not None
      and request.capability == capability(owner)
      and request.vehicle_fingerprint == owner.vehicle_fingerprint()
      and request.expected in (None, b'0', b'1')
    )

  return commit_exact(
    owner.params,
    key=request.key,
    max_bytes=8,
    expected=request.expected,
    raw=b'1' if request.value == 'On' else b'0',
    authorized=authorized,
    temp_prefix='.fisker-pref-',
  ).verified


def rows(owner, parked):
  identity = capability(owner)
  if identity is None:
    return ()
  result = []
  for setting in SETTINGS:
    row = owner._bool_row(setting.key, setting.label, parked and owner.authority('parked_preferences'), setting.reason)
    result.append(replace(row, available=row.available and owner._readable(setting.key), capability=identity))
  return tuple(result)
