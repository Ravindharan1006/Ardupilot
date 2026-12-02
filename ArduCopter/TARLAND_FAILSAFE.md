# TARLAND failsafe state machine

`mode_tarland_fsm.h` holds the decisions (pure logic, host-testable);
`mode_tarland.cpp` holds the actuation. The controller maths (P-gain on offset
error, sqrt-limited velocity, target-velocity feed-forward, soft descent) is
unchanged from the flight-tested version.

```mermaid
stateDiagram-v2
    [*] --> INITIALIZE
    INITIALIZE --> TARGET_ACQUISITION: Valid target
    INITIALIZE --> ABORT: Initialization failure
    TARGET_ACQUISITION --> FOLLOW: Target state validated
    TARGET_ACQUISITION --> HOLD: Temporary data problem
    FOLLOW --> APPROACH: Approach envelope reached
    FOLLOW --> HOLD: Tracking degradation
    APPROACH --> DESCENT: Landing conditions authorized
    APPROACH --> HOLD: Conditions unstable
    DESCENT --> TERMINAL: Terminal envelope reached
    DESCENT --> HOLD: Safety condition violated
    TERMINAL --> TOUCHDOWN: Contact confirmed
    TERMINAL --> ABORT: Unsafe touchdown conditions
    HOLD --> FOLLOW: Tracking recovered
    HOLD --> ABORT: Recovery timeout
    ABORT --> RECOVERY: Abort action initiated
    RECOVERY --> FOLLOW: Landing attempt permitted again (retries left)
    RECOVERY --> LAND: Emergency landing selected (timeout / no retries)
    TOUCHDOWN --> [*]
    LAND --> [*]
    note right of HOLD
      Contact (land detector) in any airborne
      state also goes to TOUCHDOWN
    end note
```

## What each state does

| State | Action |
|---|---|
| INITIALIZE, TARGET_ACQUISITION | hold position (zero velocity through Guided) |
| FOLLOW | track target at offset `-TLND_HOVER_ALT` |
| APPROACH | track at `-TLND_INT_ALT` |
| DESCENT | track at `-TLND_DESC_OFS` |
| TERMINAL | zero offset + soft descent `TLND_DESC_SPD`; straight-down descent if the target drops out (grace `TLND_TERM_LOST`) |
| HOLD | stop chasing the estimate; if entered from DESCENT, climb `TLND_HOLD_CLMB` first |
| ABORT | latch altitude, announce, hand to RECOVERY next tick |
| RECOVERY | climb `TLND_ABRT_CLMB` at `TLND_ABRT_SPD`, wait for stable target |
| LAND | `set_mode(LAND)`; if refused, descend locally so it can never hover indefinitely |
| TOUCHDOWN | `make_safe_ground_handling()` then disarm (same as LAND) |

## New parameters (`TLND_` prefix)

| Param | Default | Edge it controls |
|---|---|---|
| `TRK_TMO` | 1.0 s | target age that counts as "lost" (AP_Follow's own limit is 3 s) |
| `TRK_OK` | 1.0 s | stability time for TARGET_ACQ→FOLLOW, APPROACH→DESCENT, HOLD→FOLLOW, RECOVERY→FOLLOW |
| `HOLD_TMO` | 5 s | HOLD → ABORT |
| `HOLD_CLMB` | 2 m | climb on HOLD from DESCENT (0 disables) |
| `DESC_XYMX` | 2 m | DESCENT → HOLD |
| `ABRT_XY` | 2 m | TERMINAL → ABORT |
| `TERM_LOST` | 1 s | TERMINAL → ABORT on target dropout |
| `ABRT_CLMB` / `ABRT_SPD` | 5 m / 100 cm/s | RECOVERY climb |
| `RCV_TMO` | 15 s | RECOVERY → LAND |
| `MAX_RETRY` | 2 | RECOVERY → FOLLOW attempts before forced LAND |
| `INIT_TMO` | 3 s | INITIALIZE → ABORT |
| `APP_HYST` | 1.5 | APPROACH → HOLD at `INT_DIST × APP_HYST` |
| `TERM_BAND` | 0.5 m | DESCENT → TERMINAL when height ≤ `DESC_OFS + TERM_BAND` (setpoint is approached asymptotically) |
| `LOSS_TOL` | 0.5 s | target must be invalid this long before FOLLOW/APPROACH/DESCENT drop to HOLD |
| `TD_HGT` | 1.0 m | TERMINAL: a stalled descent (< 8 cm/s while descending is commanded) within this height of the target = ground contact |
| `TD_CONF` | 1.0 s | contact held this long within 1 m of the target forces TOUCHDOWN (backup for the land detector) |
| `XY_TOL` | 0.5 m | hysteresis: exit limits (`DESC_XYMX`, `ABRT_XY`), TERMINAL gate and on-target latch get `+XY_TOL` |

Existing `DESC_OFS`, `FOLL_DIST`, `HOVER_ALT`, `INT_ALT`, `INT_DIST`, `DESC_SPD` keep their meaning.

## Telemetry

`TL_STATE` is the numeric `TarLandFSM::State` (0 INITIALIZE … 10 LAND), `TL_AGE`
is target age in seconds, and every transition prints
`TL: FOLLOW -> HOLD (Tracking degradation)` to the GCS.

## Test

```
g++ -std=c++17 -Wall -Wextra -I ArduCopter Tools/tests/tarland_fsm_test.cpp -o /tmp/tl_fsm && /tmp/tl_fsm
```
