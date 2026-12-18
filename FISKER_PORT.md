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

### Stage 2 — panda safety mode: done
- `opendbc/safety/modes/fisker.h`: `SAFETY_FISKER 41`, lateral + stock ACC. Removed: 0x5A1/0x121 long pool, long
  limits, 0x121/0x117/0x118 blocking. Kept: 0x5D0 -> 0x1D0 candidate substitution, 0x1C0 relay, 0x52A/0x35B ICC
  relays, ACC failure-blip grace, steer-baseline resync. LKAS long-press / `lkas_on` moved to stage 3 (AOL).
- Substitution now uses 7.1.2's forward-transform hooks (`fwd_packet` drops, `fwd_output` replaces) instead of the
  6.x `fwd_modify` driver patch, so no CAN driver edits. The panda only runs the transform in ALLOW_DEBUG firmware
  (what the device builds, no `RELEASE` env), so Fisker is registered in the ALLOW_DEBUG section only.
- Param check: anything but 0 / SECOC (2) falls back to no-output (the retired LONG bit 1 can't be enabled).
- Fixes vs 6.x: a direct 0x1D0 TX is always rejected (only candidates steer); substitution isn't armed at boot
  (timestamp 0) and re-init forgets old candidates; the 0x1C0 relay only blocks the ADAS's 0x1C0 for frames
  panda actually allowed.
- Ignition from BCM_0x333 PwrMod moved from panda `can_common.h` to `opendbc/safety/ignition.h`.
- Tests on the comma: `test_fisker.py` 46 pass (incl. release build rejects Fisker); cross-mode TX check both ways
  (108 other mode classes reject Fisker TX). Kona transform, defaults, rivian, tesla, ford, elm327, ABI suites pass
  apart from their cross-mode test, which can't import modules needing `openpilot`/`pytest` in the scratch env.
  MISRA (cppcheck) and the firmware build haven't run yet: stage 5.

### Stage 3 — Always On Lateral: done
- Lateral axis only, stock ACC (no openpilot long), explicit latch like Rivian. Two physical events arm it, seen
  identically by the panda and the host: a normal ACC engagement, and an MFS_RiBtnSouth press (`ButtonType.lkas`,
  any non-zero value; a second press withdraws). North/East (`mainCruise`) also engage the car's ACC, so they don't
  toggle the latch. Braking/cancelling ACC back to Standby keeps lateral; ACC main off (past the 500 ms
  failure-blip grace) ends it.
- Panda: `opendbc/safety/modes/fisker_aol.h`, installed when `alternativeExperience == 32`. The token is granted by
  the controls_allowed rising edge or the button edge (via `optional_rx`; 0x514 isn't an rx check) and only becomes
  permission once a strictly later host request joins it within 300 ms. Stale host requests, heartbeat loss,
  relay malfunction or unhealthy rx checks clear it. Longitudinal is never granted.
- Host: `opendbc/car/fisker/stock_aol.py` (admission: Ocean, SECOC param 2, stock ACC, single panda;
  out-of-Drive / EPS soft mute is a temporary restriction that keeps the latch), `starpilot/car/fisker/aol.py`
  (policy, native profile, `FiskerStockCardIntent`), registered in `aol/vehicle.py` `_PORTS`;
  `starpilot/car/fisker/aol_policy.h` (`FISKER_AOL_PROFILE{41, param == 2}`) added to pandad's profile list.
- `CarController.aol_lateral_session` is now set by card.py every cycle: latch set, not paused, panda allows
  lateral, Drive, no fault. `CC.latActive` still gates the actual steering.
- Tests on the comma: `test_fisker.py` 59 pass (13 new AOL cases); host `test_aol_policy.py` 13 pass;
  cross-mode TX check both ways clean (128 classes, 68 modules skipped for imports); car steering_handover 69,
  carstate 33, relay_audit 9 still pass. Not run: `pandad` C++ build and `test_aol_protocol.cc` (stage 5), the
  card/controlsd process-level AOL lifecycle (needs a full build).

### Hand-offs
- Stage 4: `CarController._fisker_flags()` returns 0 (baseline: LKA type, ACC auto speed on, terrain off) until the
  settings are rewired; the 0.4 s low-speed lateral smoothing needs to be re-applied in modeld/controlsd.
- Stage 5: first drive should confirm the AOL behaviour above on the car: engage -> brake -> lateral holds;
  RiBtnSouth on/off with ACC main on; ACC main off ends it.
