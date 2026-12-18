"""Fisker Ocean low-speed lateral smoothing (re-applied from the 6.x port).

The Ocean's EPS angle loop oscillates at parking-lot speeds; smoothing the model's desired curvature
there damps it. Full 0.4 s at a stop, tapering linearly to none by 8 m/s (the Subaru schedule).
"""
import math

MAXIMUM = 0.4


def maximum(cp):
  if cp.brand == 'fisker' and not (cp.passive or cp.dashcamOnly or cp.notCar):
    return MAXIMUM
  return 0.


def seconds(speed, maximum):
  if not math.isfinite(speed) or not math.isfinite(maximum) or not 0. <= maximum <= 2.:
    return 0.
  return maximum * max(0., min(1., (8. - speed) / 6.))
