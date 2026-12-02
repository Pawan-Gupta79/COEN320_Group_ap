# Test scenarios for the report

Branch `report-tests` = `angad-exp5` + the post-demo fixes + a timing log (`TimingLog.h`) in Radar, ComputerSystem and Display.
Each run writes one CSV per task to `/tmp` on the target (`cycle,aircraft,exec_ms`) and prints
best / avg / worst when the process exits:

- `/tmp/group_ap_timing_radar.csv`: Radar poll of all aircraft + shared memory write (includes waiting for each aircraft to answer)
- `/tmp/group_ap_timing_computer.csv`: snapshot + collision check + send to Display
- `/tmp/group_ap_timing_display.csv`: snapshot + render + print one frame

The CSVs are overwritten on every run, so **copy them after each scenario** (e.g. into `results/s4/`).

## Running one scenario

Copy the `.txt` files to the target (e.g. `/tmp`), then in three terminals:

1. `Display` (or `Display --plain` in the Momentics console)
2. `ATC_Computer`
3. `Lab4_ATC_ARCH64 /tmp/s1_low_no_conflict.txt`

Save the console output of all three (copy/paste into a text file is fine), plus the three CSVs.

## Scenarios and what the model predicts

Predictions come from `make_scenarios.py` (same conflict test as `checkAxes`, look-ahead 180 s).
Times are seconds after the Radar starts, give or take 1-2 s.

| File | Aircraft | Runs about | What it shows | Predicted warnings |
|---|---|---|---|---|
| `s1_low_no_conflict.txt` | 3 | 3 min | Low load, separate flight levels | none |
| `s2_same_track.txt` | 6 | 1 min | Same as `group_ap_planes.txt`: two streams on one track | 1-3 @3, 1-5 @5, 3-5 @5, 2-4 @8, 2-6 @10, 4-6 @10 |
| `s3_head_on.txt` | 3 | 4 min | Predictive warning + operator actions (below) | 1-2 @0 (conflict is 96-104 s ahead) |
| `s4_medium_20.txt` | 20 | 4 min | Medium load | 7-10 @9, 5-10 @41 |
| `s5_high_50.txt` | 50 | 5 min | High load | 2-15 @14, 5-18 @17 |
| `s6_overload_110.txt` | 110 | 6 min | Overload: more than `MAX_PLANES` = 100, one new aircraft per second | 25 pairs, at most 12 at once |

### Operator steps for s3 (type into ATC_Computer)

1. At the start: check the warning `Aircraft 1 and 2` shows on both ATC_Computer and Display.
2. `info 1`: check it prints position and velocity.
3. `lookahead 60` (type it within the first ~20 s): the warning should clear (conflict is more than 60 s away), then come back at about t = 36 s, when the conflict is 60 s away.
4. After it comes back: `alt 2 33000`: the warning should clear on the next cycle, and aircraft 2's altitude on the Display should read 33000.
5. Check `group_ap_operator_log.txt` has the commands with time stamps.

### What to look for in s6 (break point)

- Does the Radar CSV time go above 1000 ms as the aircraft count rises? That is the point where the 1 s period is missed.
- Does the aircraft count shown on the Display stop at 100 while more aircraft are entering?
- Any error messages (name_attach / name_open failures, thread creation failures).

## Also check (post-demo fixes)

- `group_ap_history_log.txt` (working directory of ATC_Computer) gets one entry every 30 s of radar time.
- The Display plan view redraws every 5 s, but a new collision warning redraws it at once.
- Fault test (any scenario): kill the Radar with Ctrl-C mid-run. After about 5 s, ATC_Computer should print `radar data has not changed` and the Display should show `RADAR DATA STALE`.

If time is short, run **s2, s3 and s6** first: they cover conflict detection, operator commands and the break point.
