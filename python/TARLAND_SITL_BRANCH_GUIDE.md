# TARLAND SITL branch tests (copter + rover)

## Files (all in `python/`)
| file | role |
|---|---|
| `mavlink_interface.py`, `drone_mavlink.py`, `rover_mavlink.py` | shared wrappers (extended: params, arm/takeoff, TARLAND diagnostics/transitions, rover drive) |
| `tarland_tools.py` | targets (virtual / rover), link impairments, CSV log, plots, `Run` |
| `tarland_sitl_branches.py` | 13 scenarios covering all 17 diagram edges |
| `tarland_run.py` | single mission for SITL / HITL / flight |
| `tarland_selftest.py` | fake vehicles so the scripts can be checked without ArduPilot (`--fake`) |

## Start the two vehicles
```
# terminal 1 - copter (sysid 1, MAVProxy out 14550)
sim_vehicle.py -v ArduCopter -I0 --sysid 1 -l <lat>,<lon>,<alt>,0 --console --map
# terminal 2 - rover (sysid 2, MAVProxy out 14560), a few metres from the copter
sim_vehicle.py -v Rover -I1 --sysid 2 -l <lat2>,<lon2>,<alt>,0
```
Run both at real-time speed (no `--speedup`). Set on the copter: `FOLL_ENABLE=1`, `FOLL_SYSID=42`
(the script sends FOLLOW_TARGET as sysid 42), `SIM_TERRAIN=0`.

## Run
```
python3 tarland_sitl_branches.py --list                 # scenario <-> edge table
python3 tarland_sitl_branches.py --target rover         # everything, with the rover as the target
python3 tarland_sitl_branches.py -s follow_loss -v      # one scenario, every tick printed
python3 tarland_sitl_branches.py --edge "HOLD->ABORT" --step
python3 tarland_sitl_branches.py --fake                 # check the script itself, no simulator
```
Output per scenario: CSV + timeline PNG (height, xy error, state, age, transitions, muted spans) + trajectory PNG;
at the end a 17-edge coverage matrix and `summary.json`.

## Touchdown on the rover
SITL cannot make the copter ride on the rover (no contact model), so the rover is stopped at ground contact
and the horizontal error is measured at that moment. On a real moving platform, zeroing the horizontal
velocity at contact lets the platform slide away; matching the platform velocity (a `TLND_TD_MODE`) is
likely needed. That is not implemented yet and cannot be validated in SITL.
