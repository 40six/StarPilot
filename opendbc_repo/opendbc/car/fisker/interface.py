from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.fisker.carcontroller import CarController
from opendbc.car.fisker.carstate import CarState
from opendbc.car.fisker.radar_interface import RADAR_HEADER, RadarInterface
from opendbc.car.fisker.values import CANBUS, FiskerSafetyFlags


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface
  # VCU_GearSig 6/7: the Ocean's E and S drive modes
  DRIVABLE_GEARS = (structs.CarState.GearShifter.eco, structs.CarState.GearShifter.sport)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw,
                  alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "fisker"
    # CarState always reads the Ocean's OEM blind-spot alerts from the ADAS bus (0x315). StarPilot 7
    # moved enableBsm to CarParams.deprecated; only Hyundai still reads it, so it isn't set here.
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.fisker)]

    ret.steerControlType = structs.CarParams.SteerControlType.angle
    # Reduced from 0.20: the higher delay made MPC over-anticipate the commanded
    # angle, causing overshoot on curve entry/exit.
    ret.steerActuatorDelay = 0.15
    # steerSaturated ("Turn Exceeds Steering Limit") fires when the measured wheel angle
    # lags the command by >2.5 deg for this long. At 0.4 s it nagged during normal steering
    # (worse on left turns, where road crown demands a bit more angle so the EPS tracking lag
    # is larger) even though the car was tracking fine. 2.0 s requires a genuinely sustained
    # saturation. Advisory only -- does not change steering behavior or any safety limit.
    ret.steerLimitTimer = 2.0
    # Low-speed wiggle (route 000000ca): below ~6 m/s the model's desired curvature itself
    # oscillates at ~1 Hz (~0.37 1/km rms -> ~0.9 deg of wheel), and the EPS tracks it faithfully.
    # The 6.x port smoothed the model's curvature at low speed (0.4 s at <=2 m/s tapering to 0 at
    # 8 m/s) through a CarParams.lateralSmoothSeconds field. StarPilot 7 has no such field;
    # lateral smoothing is set in modeld/controlsd and is re-applied there in FISKER_PORT.md stage 4.
    ret.steerAtStandstill = True

    # SecOC is mandatory on Ocean. The 16-byte AES key must be in params under "SecOCKey".
    ret.secOcRequired = True
    ret.safetyConfigs[0].safetyParam |= FiskerSafetyFlags.SECOC.value

    # Stock ACC only. openpilot longitudinal is not ported to StarPilot 7 (FISKER_PORT.md): the
    # stock ADAS keeps speed control, openpilotLongitudinalControl stays False and the panda
    # safety mode has no 0x121 in its TX allow-list.
    ret.alphaLongitudinalAvailable = False

    ret.minSteerSpeed = 0.0

    # The ADAS object list (ADAS_Obj0..7) has position + class but no relative velocity, so the
    # radar tracks come from the mid-range radar's private link on bus 1 (RadarInterface). Without
    # that tap (older harnesses/logs) bus 1 is silent and openpilot stays vision-only, like Tesla.
    ret.radarUnavailable = RADAR_HEADER not in fingerprint[CANBUS.radar]
    ret.radarDelay = 0.08   # measured -> published: radar MeasTime vs the cycle's last frame, median ~80 ms on bus 1

    # Engagement is gated by secOcRequired + GW-sync key verification in the carcontroller
    # (wrong/absent key => no steering).
    ret.dashcamOnly = False
    return ret
