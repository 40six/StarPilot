# Fisker Ocean port to StarPilot 7.1.2 (`fisker-sp7`)

Base: `StarPilotHQ/StarPilot` `stable` @ `ca8a590` (StarPilot 7.1.2, openpilot 1.0 merged).
Source of the port: `40six/StarPilot` `fisker-long-sub` @ `fbe53ea` (on StarPilot `823a5d5`, 2026-10-15).

## Scope

### Carried over
- Car port: DBCs (`fisker_ocean_adas`, `fisker_ocean_mrr`), values, fingerprints, carstate, carcontroller
  lateral path, SecOC signing/key handling, radar interface, tests.
- Lateral substitution: 0x1D0 candidate pool (0x5D0, bus 1) and the panda candidate/fwd_modify logic.
- Lateral tuning work: angle compensation, follow-the-driver override mode, turn hold, low-speed
  model smoothing (re-applied at the 7.x file locations).
- Stock ACC workarounds (they make the car's own ACC usable; they do not command gas/brake):
  - ICC 0x52A spoof (ADAS 3.1.1: the uncoded ICC sends ICCACCSwt=0).
  - ACC failure-blip grace (panda `FISKER_ACC_FAIL_GRACE_US`, carstate `ACC_FAULT_FRAMES`).
  - P/R/N ACC fault filter (`ACC_DRIVING_GEARS`).
- Read-only cruise state and buttons.
- ICC 0x35B overrides (SVS / park-assist settings; not longitudinal).

### Deliberately NOT carried over (start over on openpilot 1.0)
openpilot 1.0 handles gas/brake differently; the old experiments could cause or mask problems.
- openpilot longitudinal / alpha long (`openpilotLongitudinalControl`, `FiskerSafetyFlags.LONG_CONTROL`).
- 0x121 accel substitution and the 0x5A1 long candidate pool (carcontroller, fiskercan, panda).
- 0x117 / 0x118 long status and ESP handshake frames.
- Long-only limits (`ACCEL_MAX/MIN`, panda `FISKER_ACCEL_MAX`), long shadow tooling.

## Integration with StarPilot 7
- Car interfaces no longer receive `FPCP` / `starpilot_toggles`; StarPilot-specific behavior moves out of opendbc.
- Always On Lateral is a framework: adapter `openpilot/starpilot/car/fisker/aol.py`, `aol_policy.h`,
  and a `fisker_aol.h` safety mode (template: Rivian).
- `prebuilt` marker must be removed on this branch so the device compiles the port.

## Stages
1. Car port in opendbc (interface API adaptation, tests).
2. Panda safety mode + candidate logic + CAN-FD driver edits + firmware.
3. AOL adapter / policy / safety mode + framework tests.
4. Core tweaks (smoothing, follow mode, turn hold, settings UI).
5. Device build, bench check, engaged test drive.
