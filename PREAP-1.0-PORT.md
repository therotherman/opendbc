# Pre-AP Model S on opendbc 1.0 — EXPERIMENTAL, informed testers

Status: **BLOCKED for general use / experimental.** This is not a finished
port and not a hard do-not-install: it is for informed testers who
understand the limits below, do the parked checks first, and report back
what they find. If you are not going to do the parked checks and report
back, do not install this.

Base: opendbc 1.0 base `66b400280`, WIP `7df8a095` (preap-1.0-wip), finished
on branch `preap-1.0`.

## What this is

- Platform `TESLA_MODEL_S_PREAP` (2012-14 Model S, no AP ECU): angle steering
  via DAS_steeringControl 0x488 + EPB_epasControl 0x214, stalk engagement,
  optional comma pedal longitudinal, optional stalk-emulated ACC
  (follow-lead, opt-in, default off), optional Bosch radar with GTW
  emulation on bus 1.
- Safety: stock `SafetyModel.tesla` with safetyParam flag **32**
  (`TESLA_FLAG_PREAP`) selecting the pre-AP hooks in
  `opendbc/safety/modes/tesla_preap.h`. No new SafetyModel enum value, so
  openpilot's cereal does not need a new ordinal. Lower param bits:
  1 = pedal, 2 = radar emulation, 4 = radar behind nosecone, 8 = stalk ACC.
- CarState custom fields are at the next free 1.0 ordinals:
  pedalMaxRegen @62, pedalLongActive @63, teslaCCEngaged @64,
  teslaCCDisengaged @65, teslaCCNotArmed @66. (Old ordinals 61-65 collide
  with `carNotReady @61` in 1.0 — do not reuse them.)

## Informed-tester path

1. **Parked checks first, engine/drive rail on, car in Park:**
   - Panda safety mode reads back as tesla with param 32 (+ your feature
     bits). Confirm in the route log / panda health.
   - Ignition: `ignitionCan` follows GTW_status 0x348 drive rail. If the
     device will not go onroad/offroad correctly, stop and report.
   - EPAS 0x370 checksum/counter are now enforced in panda safety. If
     controls exit immediately on engage or you see safety RX invalid with
     a healthy EPAS, stop and report — your EPAS firmware's checksum may
     differ. Do not just disable the check.
   - Stalk pull in Park / with a door open must NOT engage. Stalk pull in
     Drive with doors closed engages; push away cancels; hands-on override
     (level 3) disengages; opening a door or leaving Drive disengages.
   - Steering: with latActive, EPB_epasControl mode 1 is sent; without
     controls_allowed panda blocks mode 1. Confirm EPAS transitions
     INHIBITED -> AVAILABLE/ACTIVE on engage and back on cancel, parked,
     wheels straight, then small angle requests.
   - Pedal cars: GAS_COMMAND only leaves on the bus the interceptor was
     seen on (0x552). Confirm pedal passthrough with ENABLE=0 and that gas
     press overrides.
   - Radar cars: GTW emulation only transmits on bus 1 while ignition is on
     and the radar flag is set. Confirm radar points appear and stop when
     the car sleeps (no bus-1 traffic keeping it awake).
2. **First drive:** empty road, low speed, hands on, foot ready. Lateral
   only first (pedal/stalk-ACC off). Then longitudinal modes separately.
3. **Report back:** car year/trim, EPAS firmware if known, pedal/radar
   fitted or not, safety param, what passed/failed above, route log.

## Known limits (read before driving)

- **No braking.** No mode can brake or stop the car. Pedal mode is
  regen-only decel; stalk-ACC taps the stock cruise set speed down/up
  (never above the driver-set maximum, ~18 mph floor) and cannot brake,
  stop, or hold. Brake pedal is always yours.
- **No AEB, no turn-signal lane change.** DAS_control 0x2B9 is not sent
  and is blocked in panda safety.
- Brake press does not drop lateral controls in panda safety (stock cruise
  cancels itself; longitudinal brake handling is in the Python FSM).
  Confirm on your car that brake behavior matches your expectation.
- RX checksum/counter are enforced only for EPAS 0x370. Other RX messages
  ignore checksum/counter until their algorithms are verified per firmware.
- GTW emulation source lengths are from DBC/fingerprint; if your car sends
  a different length, that frame is not forwarded (fail closed) and radar
  may not initialize. Report it.
- Fingerprinting: CAN fingerprint is included, but pre-AP identification in
  openpilot may still need the `NAPForcePreAP` param (openpilot side).
- Params: `NAP*` keys (see `opendbc/car/tesla/preap/nap_params.py`) must be
  declared in openpilot's `params_keys.h`. If a key is missing, nap_conf
  falls back to `/data/nap_params.json` and logs a warning — settings in
  the UI may then not take effect. Check the log.
- `maxLateralAccel` uses the same 2.5 override placeholder as other angle
  Teslas; it is not measured on pre-AP.
- This opendbc branch alone does not make a working openpilot install:
  openpilot 1.0 still needs the platform wired into its car list, params
  declarations, UI/settings, and panda firmware built from this safety
  code. Pinning in openpilot is a separate, deliberate step.

## Safety hardening in this port (vs WIP)

- All pre-AP safety state moved into the dual A/B SafetyState/SafetySetup
  copies (WIP used writable file-scope globals, which the 1.0 dual-layer
  redundancy check cannot cover, and would have double-sent GTW frames).
- `rx_all` optional hook added to `safety_hooks`; GTW emulation runs in
  both copies, `can_send(..., skip_tx_hook=true)` only in the primary copy
  and only when radar flag + ignition (0x348, counter-validated) + no
  relay malfunction + exact fixed-table address/length on bus 0.
- 0x214 EPB_epasControl mode 1 gated by controls_allowed (mode 0 always
  allowed); Python sends mode 1 only while latActive.
- 0x2B9 DAS_control removed from the TX whitelist and blocked in the hook.
- Stalk cancel echo: MC_STW_ACTN_RQ counter dedupe + 600 ms window; holding
  the stalk no longer extends the window; re-engage after gear/door/heartbeat
  exits works (cruise_engaged_prev re-armed).
- EPAS 0x370 RX checksum + counter enforced.
- Gear init is unknown (not Drive); engage requires fresh (<500 ms) Drive
  and doors seen closed. Leaving Drive / door open exits controls.
- Pedal TX restricted to the bus the interceptor was seen on; blocked
  until seen (fail closed).
- Legacy Tesla CAN ignition (0x348 GTW_status, per-bus counter) added to
  `ignition.h`.

## Adopted vs kept

Prior art: Tinkla (Boggyver), NotAutopilot, and BogPilot's
`bogpilot-1.0-testing` (@304c8b36) pre-AP 1.0 port, which reportedly uses
the same SAFETY_TESLA flag-32 + optional `rx_all` design and has its own
`test_tesla_preap.py`. **Adopted from that report:** the flag-32 design
(drop the WIP's `teslaPreap @39`) and the optional `rx_all` hook shape.
The BogPilot tree itself was **not** copied: the clone was flagged by an
execution-risk check in the build environment, so its code was not checked
out, read, or built. Everything here was implemented and verified
independently; if BogPilot's implementation differs in a way that matters,
that comparison still needs doing by a human with the tree in hand.
Credit to BogPilot/NAP/Tinkla for the prior art; opendbc is MIT licensed
(see LICENSE) and these files are under the same license.

**Kept from WIP 7df8a095:** preap Python package (engagement FSM, stalk
ACC, stock-CC spoofer, virtual DAS, pedal feedback, nap_conf), tesla_preap
DBC, GTW transform table/bit patching, steering VM params, pedal gas
threshold, stalk spoof bounds/rate limit, safety param flag meanings
(1/2/4/8).

**Changed from WIP:** safety state/duplication, rx_all gating, S1 list
above, flag-32 selection, CarState ordinals @62-66, Bus.ap_pt removal,
get_params/get_pid_accel_limits signatures, pedal controller moved into
preap/ (no tesla/pedal or teslacan_legacy in 1.0), crcmod inlined,
Bosch radar interface ported to the 1.0 RadarInterfaceBase, nap_conf
Params fail-soft, platform/fingerprints/torque-override entries.

## Tests run

- `opendbc/safety/tests/test_tesla_preap.py`: 29 tests (engage/gear/doors,
  cancel echo, EPAS checksum/counter, 0x214/0x2B9, pedal bus, stalk ACC,
  GTW gating, modern-Tesla isolation, legacy ignition).
- Neighboring safety suites: test_tesla, test_globals, test_release_build,
  test_defaults.
- `opendbc/car/tesla/preap/tests`: 96 tests.
- Host gcc compile of safety headers, debug and release.
- Not run: full safety coverage/mutation, on-car anything. See parked
  checks above — that part is yours, tester.
