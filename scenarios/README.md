# Test scenarios for the report

Branch `report-tests` = `angad-exp5` (the demo code) + a timing log (`TimingLog.h`) in Radar, ComputerSystem and Display.
Each run writes one CSV per task to `/tmp` on the target (`cycle,aircraft,exec_ms`) and prints
best / avg / worst when the process exits:

- `/tmp/group_ap_timing_radar.csv`: Radar poll of all aircraft + shared memory write
- `/tmp/group_ap_timing_computer.csv`: snapshot + collision check + send to Display
- `/tmp/group_ap_timing_display.csv`: snapshot + render + print one frame

The CSVs are overwritten on every run, so copy them after each scenario.

## Running one scenario

Copy the `.txt` files to `/tmp` on the target, set the Lab4_ATC program argument to the file, then start:

1. `Display`
2. `ATC_Computer`
3. `Lab4_ATC_ARCH64 /tmp/<scenario>.txt`

Save the console output of all three plus the three CSVs.

## Scenarios and what the model predicts

Predictions come from `make_scenarios.py` (same conflict test as `checkAxes`, look-ahead 180 s).
Times are seconds after the Radar starts, give or take 1-2 s.

| File | Aircraft | Runs about | What it shows | Predicted warnings |
|---|---|---|---|---|
| `s1_low_no_conflict.txt` | 3 | 3 min | Low load, separate flight levels | none |
| `s2_same_track.txt` | 6 | 1 min | Same as `group_ap_planes.txt` | 1-3 @3, 1-5 @5, 3-5 @5, 2-4 @8, 2-6 @10, 4-6 @10 |
| `s3_head_on.txt` | 3 | 4 min | Predictive warning + operator commands | 1-2 @0 |
| `s4_medium_20.txt` | 20 | 4 min | Medium load | 7-10 @9, 5-10 @41 |
| `s5_high_50.txt` | 50 | 5 min | High load | 2-15 @14, 5-18 @17, 10-25 @24, 3-39 @38, 17-41 @40, 39-44 @43 |
| `s6_overload_110.txt` | 110 | 6 min | More than `MAX_PLANES` = 100 | 32 pairs, at most 14 at once |

### Operator steps for s3 (type into ATC_Computer)

1. `info 1` (any time in the first 20 s)
2. `lookahead 60` before t = 30: the warning clears, then returns at about t = 36
3. After it returns: `alt 2 33000`: the warning clears
