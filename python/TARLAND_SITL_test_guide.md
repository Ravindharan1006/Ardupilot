# TARLAND SITL state-machine test guide

## 1. One-time setup

1. Apply the firmware (including `TLND_XY_TOL`), then build SITL:
   ```
   cd ~/Ardupilot
   ./waf configure --board sitl && ./waf copter
   ```
2. Copy into `~/Ardupilot/python/` (replace the existing files):
   `mavlink_interface.py`, `drone_mavlink.py`, `HITL_Moving_target_GPS_Log_v2.py`, `TARLAND_SITL_state_tests.py`.
   (The tests import helpers from `HITL_Moving_target_GPS_Log_v2.py`, so all four must sit together.)
3. Start SITL **at real-time speed** (no `--speedup`; the script's timers are wall-clock, the firmware's are sim time):
   ```
   cd ~/Ardupilot/ArduCopter
   sim_vehicle.py -v ArduCopter --console --map
   ```
4. In the MAVProxy console, once:
   ```
   param set FOLL_ENABLE 1
   param set FOLL_SYSID 42      (0 also works)
   param set FOLL_OFS_TYPE 0    (keep whatever you use in flight)
   param fetch
   ```
   `FOLL_ENABLE` needs a reboot of SITL (Ctrl-C, start again; parameters are kept). Check `param show TLND_*` lists
   TERM_BAND, LOSS_TOL, XY_TOL.
5. Leave MAVProxy running. The script connects to `udp:127.0.0.1:14550` (`--connection` to change).

## 2. Run

```
cd ~/Ardupilot/python
python3 TARLAND_SITL_state_tests.py --list           # see scenarios and the edges each must produce
python3 TARLAND_SITL_state_tests.py -s full_landing  # start with one
python3 TARLAND_SITL_state_tests.py                  # all 11, about 25-40 min
```

Each scenario takes off to 10 m, puts a stationary target 15 m north, switches to TARLAND, manipulates the target,
checks the transitions, lands, restores any temporary parameters, and moves on. Ctrl-C lands the vehicle.

## 3. Scenarios and the edges they cover

| Scenario | What the script does | Must see | Must NOT see |
|---|---|---|---|
| full_landing | nominal | INIT>ACQ>FOLLOW>APPROACH>DESCENT>TERMINAL>TOUCHDOWN | HOLD, ABORT, RECOVERY, LAND |
| no_target_init | never sends a target | INIT>ABORT, ABORT>RECOVERY, RECOVERY>LAND | |
| acq_loss | TRK_OK=3 s, mutes 3 s in ACQ | ACQ>HOLD, HOLD>FOLLOW | |
| follow_loss_recover | mutes 3 s in FOLLOW | FOLLOW>HOLD, HOLD>FOLLOW | |
| hold_to_abort | mutes until RECOVERY | FOLLOW>HOLD, HOLD>ABORT, ABORT>RECOVERY, RECOVERY>FOLLOW | |
| glitch_tolerance | 1.2 s gaps in FOLLOW and DESCENT | TERMINAL>TOUCHDOWN | any HOLD/ABORT (tests LOSS_TOL) |
| approach_unstable | target jumps 15 m in APPROACH | APPROACH>HOLD, HOLD>FOLLOW | |
| descent_unsafe | target jumps 5 m in DESCENT | DESCENT>HOLD, HOLD>FOLLOW | |
| terminal_loss | mutes in TERMINAL | TERMINAL>ABORT, ABORT>RECOVERY, RECOVERY>FOLLOW | |
| terminal_drift | target jumps 4 m in TERMINAL | TERMINAL>ABORT, ABORT>RECOVERY | |
| retry_exhausted | MAX_RETRY=1, HOLD_TMO=3 s; mute in every FOLLOW | HOLD>ABORT, RECOVERY>FOLLOW, RECOVERY>LAND | |

All 17 diagram edges are covered. Every observed transition is also checked against the legal-edge list, so an
unexpected jump (e.g. HOLD>DESCENT) fails any scenario. The ADDED edge "ground contact in any airborne state ->
TOUCHDOWN" is covered by the host unit test, not SITL.

## 4. Reading results

Console: live `t, state, xy, height, target age, SENT/----` line every 0.2 s, firmware `TL:` lines, then
per-scenario `PASS/FAIL` with the transitions and times, and at the end an edge-coverage checklist.

Files in `~/Ardupilot/TARLAND_logs/SITL_state_tests/`:
- `CSV/tarland_sitl_<run>_<scenario>.csv`: every tick (same columns as the HITL log + `scenario`), `TL_TRANSITION` rows with the event, `PARAM_OVERRIDE` rows.
- `Plots/..._timeline.png`: height, XY error, state, target age; grey bands = target deliberately muted.
- `Plots/..._trajectory.png`
- `CSV/tarland_sitl_summary_<run>.json`: machine-readable result and covered/uncovered edges.

## 5. Debugging a FAIL

| Symptom | Likely cause | Look at |
|---|---|---|
| No transitions at all, TL_AGE stays large | target ignored: `FOLL_SYSID` mismatch or `FOLL_ENABLE=0` (the script stops before takeoff for these) | `PARAM_*` rows, MAVProxy messages |
| full_landing stalls at ~height 2 m in DESCENT | TERMINAL trigger band | `TLND_TERM_BAND` > 0; timeline height vs. `DESC_OFS + TERM_BAND` line |
| glitch_tolerance sees HOLD | invalid time exceeded `LOSS_TOL`; check `max_send_gap_s` in the summary JSON | timeline age line crossing TRK_TMO |
| Expected edge missing, others fine | the policy trigger did not fire (the state was too short or skipped) | CSV `tl_state_name` around the trigger time |
| "ILLEGAL edges" | real firmware bug in the state machine | the `TL:` line (it prints `v= hti= hv= age= xy= z=` at the moment of transition) |
| "edge seen via TL_STATE only" | a STATUSTEXT line was dropped; harmless | |
| Ends in `scenario timeout` | an expected edge never happened: read the timeline and the last `TL:` line | |

Run a single failing scenario with `-s <name>` after changing firmware; rebuild SITL each time.

## 6. Order I suggest

`full_landing` > `no_target_init` > `follow_loss_recover` > `glitch_tolerance` > everything else. When these four are
green the machine is behaving; the rest check the failure branches. Then move to HITL.
