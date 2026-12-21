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
- `prebuilt` marker removed on this branch (stage 4) so the device compiles the port.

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

### Stage 4 — core tweaks: done
- Low-speed lateral smoothing: `starpilot/car/fisker/model_smoothing.py` (0.4 s at a stop, linear to 0 by 8 m/s, as
  6.x) added to modeld's model-output filter and lat delay, and to controlsd's lat delay (next to Kona/Bolt).
- Vehicle settings (parked, apply at the next startup), `starpilot/car/fisker/preferences.py`:
  ACC Auto Speed (on), ACC Terrain Mode (off), Lane Centering Steering Type (off = LKA), Follow the Driver (on).
  Params `FiskerACCAutoSpeed` / `FiskerACCTerrain` / `FiskerLateralLCA` / `FiskerFollowDriver`; read by
  `VehicleStartupPreferences` and handed to `CarController.fisker_flags` (FiskerFlagsSP, new bit 8 FOLLOW_DRIVER_OFF).
  Safe Mode, missing or invalid values give the baseline. The `/data/fisker_follow_driver_off` file still works.
  Registered in params_keys.h, feature defaults, vehicle rows/apply, confirmation text, restart needs, startup keys,
  state migration, setting descriptions (+ description inventory).
- "Use CAN Ignition Only" (IgnoreIgnitionLine) offered for the Fisker (panda_wake `supported_keys`).
- Turn hold and follow mode were already in the stage 1 car port (the 6.x commits only touched car/fisker).
- Also carried from 6.x: E/S drive modes as `DRIVABLE_GEARS` (and as forward gears for AOL), radard low-speed
  override off for the Fisker MRR (no elevation), `SKIP_FW_QUERY=1` in launch_env.sh, and the one-time SecOC key
  read from the ADAS radar over UDS in card.py when no key is saved.
- `prebuilt` marker removed: the device runs `build.py` at launch (needed anyway for the new params keys).
- Tests on the comma: new `test_preferences.py` 17 pass, `test_aol_policy.py` 13, steering_handover 69, carstate 33,
  icc_spoof 180; setting_descriptions inventory test passes. Not run (need the compiled params library or pytest
  fixtures the scratch runner lacks): radard/vehicle_preferences/panda_wake/restart_needs/state_migration suites,
  the settings-row UI path, modeld/controlsd processes. All of that is stage 5's device build.

### Stage 5 — device build and bench: done (drive checks open)
- Comma moved from sunnypilot to fisker-sp7 (sunnypilot deleted; params incl. SecOC key backed up to
  /data/params_backup_pre_sp7_20261217). AGNOS 19.9 -> 20.8.3 via the launch updater; first-launch build clean.
- Panda flashed by pandad with this build's debug H7 image (DEV-261b7d4a-...-DEBUG); Fisker safety + AOL code present.
- Device tests: 460 + 154 pass (plus subtests), including the params- and raylib-dependent settings suites.
- Onroad (12/18): BCM_PwrMod 2 = accessory, stays offroad; 4 = Run starts it via CAN ignition as designed.
  Fingerprint FISKER_OCEAN, SecOC required + key available, safety fisker/2, alternativeExperience 32 (AOL),
  pcmCruise, no op long, angle steering; panda rxInvalid 0, txBlocked 0, no faults; carState gear/speed/gas valid
  at highway speed. No process errors in the manager log.

### Hand-offs
- Drive checks still open: AOL with ACC (engage -> brake -> lateral holds; ACC main off ends it; RiBtnSouth on/off
  is confirmed), low-speed smoothing, ICC spoof / ACC blip grace / P-R-N filter behaviour under 7.1.2,
  and the four Fisker rows under Vehicle Settings while parked.
- FIXED (12/18): the AOL lateral session in card.py used `native`, which card only decodes on frames where a new
  aolSafetyWire arrived (10 Hz, card runs 100 Hz). The session was true 1 frame in 10; each blink re-armed the
  24-tick engage delay, the fade kept Sts=1, and ADAS_LatCtrl_Req never left 0. The Fisker block now reads the
  latest still-valid wire (current_native, 200 ms lease). Found with the 1 Hz "Fisker lat diag" carlog line
  (aol_session=False, engDelay=24). Confirmed on the road 12/18: session steady, Req=1, the car steers the lane.
  Diagnostic removed again.

### Capacitive hands-on-wheel signal (found 12/18, not in the DBC)
- CAN 0x387, bus 0 (vehicle side), 5 Hz, 8 bytes. Byte 0 varies (likely checksum), byte 1 low nibble counts.
- Hands on:  byte 2 = 0xF1 (bit 3 = 0), byte 1 bits 5..4 = 1.  Hands off: byte 2 = 0xF9 (bit 3 = 1), bits 5..4 = 2.
- Found with a parked touch/release test (5 s on/off, no torque): 12 flips in step with the rhythm, none in a
  30 s hands-off baseline, steering angle/torque unchanged. Polarity confirmed by live reads both ways.
- Used since 12/18 (DBC `HOD_0x387`, carstate `hands_on` / `hands_on_known`, optional message so a missing frame
  never faults CAN): with hands on, follow-mode authority starts at 0.25 Nm instead of 0.6 Nm (soften on touch).
  The hard-push release is now 3.0 Nm held for 0.15 s (was 2.5 Nm instant; bumps released steering), and torque
  never releases while the sensor reports hands off. Drive check pending.

### ADAS ACC_fault at highway speed (12/21)
- Route 0000001b seg 7: ADAS_Sts_ACC_ICC went 10 for 2.34 s at 31 m/s with WarnTxtReq 7 (ACC_fault); no precursor on
  any bus, 0x52A spoof matched the ICC's 5 Hz frames. Also seen at 26-33 m/s on the 6.x fork (routes 170, 174).
- 2c9985f: with ACC in Standby the failure grace is 3 s (carstate ACC_FAULT_FRAMES_STANDBY, panda
  FISKER_ACC_FAIL_GRACE_STANDBY_US); engaged ACC keeps 0.5 s. Panda tests: 60/61 in WSL with full UBSan and on the
  comma with SAFETY_UBSAN_TRAP=1 (comma lacks the UBSan runtime); test_tx_hook_on_wrong_safety_mode needs pytest
  plus openpilot's msgq, so it runs in neither. Drive check pending.

### Torque-driven co-steering assist (12/21)
- Route 0000001b: pushes needed ~2.2 Nm. Highway: target held at wheel + 0.2 deg (0.1 deg/Nm lead). Town: EPS held
  until ~2.5 Nm then went Active -> Available by itself (half of low-speed pushes). The capacitive sensor only reads
  hands-on during firm steering (~10% of lateral time, median 2.1 Nm), so soften-on-touch has little effect.
- The fixed lead is replaced by follow_assist_step: offset builds at FOLLOW_ASSIST_RATE_V deg/s per Nm above 0.3 Nm,
  capped by FOLLOW_ASSIST_MAX_V [2.5, 2.0, 1.0, 0.8] deg at [5, 15, 25, 30] m/s, decays with tau 0.2 s below it.
  First drive: highway OK, low speed "a tad heavy" -> rate [8, 5, 2.5, 2] deg/s/Nm, cap [3.25, 2.5, 1.0, 0.8] deg.
  Replayed on the same drive: ~3-4x the old help. Raise the caps if still heavy, lower them if it over-steers.

### ADAS feature errors after start-up in Park (12/21)
- Routes 0000001c/1d/1f: 3-16 s after the 0x52A ICC spoof started (~9.5 s after power-up, car still in Park) the
  ADAS latched FACM/TSR/TLR = Error, ACC Off/Failure, warnings 5/13/11/7, until a full power-down. 0000001b/1e were
  already in Drive when the spoof started and never faulted. Buses clean (no bus-off, radar rates normal).
- The spoof turns ICC byte 4 from 0x00 (ACCSwt Invalid, FuncTyp Default) into 0x5B (ACC on, Advanced).
- First fix (49dce29): the spoof waits for the first driving gear. Wrong cause: older Park starts on 188e539 were
  clean, and the errors cleared the instant the comma went to passthrough (offroad) or was unplugged.
- Real cause: the 0x35B overrides carried over from 6.x (BSD, AHBA, lane-change assist, wheel vibration, the
  park-assist set, and ICC_APAActivation, a momentary "start APA" press held on every frame). Emptied in 040ec90,
  so the ICC's own 0x35B reaches the ADAS; no errors since. The gear wait on 0x52A stays (harmless).

### Power-on regen level (12/21, test build)
- The VCU comes up in High regen on every power-on. The request is ICC_0x610 (bus 0, 1 Hz plus a frame on every
  change, no E2E), byte 6 bits 6..5 = 0 Off / 1 Normal / 2 High; the VCU answers in VCU_0x358 VCU_RegenLvlFb about
  0.15 s later (35 changes on the screen, 2026-12-21). Sender and VCU are both on the car side of the harness.
- Once per drive, in Park, standstill, while the feedback reads High: openpilot sends a copy of the ICC's latest
  frame with the level set to Off, right after an ICC frame, up to 3 times, until the feedback follows. Then it
  logs feedback changes for 10 s and never sends again that drive. Off switch: create /data/fisker_regen_startup_off.
- Panda: 0x610 bus 0 allowed only as a copy of the ICC's last frame (captured via optional_rx) with nothing but
  the regen bits changed, level 0-2, vehicle not moving.
- Open: whether the setting sticks or the ICC's next 1 Hz frame puts it back to High (swaglog "power-on regen").
