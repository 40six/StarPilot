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

## Status

### Stage 1 — car port in opendbc: done
- `opendbc/car/fisker` + `fisker_ocean_{adas,mrr}.dbc` imported from 6.x `fbe53ea`, longitudinal removed
  (0x121/0x5A1 pool, 0x117/0x118 builders, accel limits, `LONG_CONTROL` flags, `test_long_frames.py`).
- Adapted to the 7.1.2 API: `CarState(CP)`, `update(can_parsers) -> CarState`, `CarController.update(CC, CS, now_nanos)`,
  `FwQueryConfig(fw_version_regex=b"")`; `enableBsm` (now `deprecated`) and `lateralSmoothSeconds` (no longer a
  CarParams field) dropped. `alphaLongitudinalAvailable = False`.
- Registered: `SafetyModel.fisker @41` (car.capnp + tools/ci schema policy), `values.Platform`, torque override,
  routes `non_tested_cars`, FW query time. `uds.py` gets the 6.x `log_data` option (used by `secoc_key.py`).
- Fix: the 0x52A spoof now waits for a real ICC frame (6.x spoofed zeroed defaults before the first one).
- Tests on the comma (pytest stand-in): carstate 33, checksum 22, icc_0x35b 5, icc_spoof 180, radar 7,
  relay_audit 9, secoc_mac 4, steering_handover 69, secoc_key 8 (unittest) — all pass. The generic opendbc
  car tests (test_car_interfaces, docs) haven't run yet; they need pytest/hypothesis.

### Hand-offs from stage 1
- Stage 2: panda `SAFETY_FISKER` must be **41** to match `SafetyModel.fisker`; safety param bit 1 (value 2) is SECOC,
  value 1 is unused.
- Stage 3: `CarController.aol_lateral_session` is the Always On Lateral hook (6.x: `always_on_lateral_enabled`, set by card.py);
  nothing drives it yet, so lateral currently requires openpilot engagement.
- Stage 4: `CarController._fisker_flags()` returns 0 (baseline: LKA type, ACC auto speed on, terrain off) until the
  settings are rewired; the 0.4 s low-speed lateral smoothing needs to be re-applied in modeld/controlsd.
