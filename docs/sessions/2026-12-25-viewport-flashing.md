# Session 2026-12-25: viewport flashing and full scans (#9)

Branch `fix/9-lidar-full-scan-default`.

## Problem
With a picoScan150 in the scene, the viewport flashed black in RTX Real-Time 2.0 and Minimal. Measured by capturing the
composited window (the viewport's own render product never goes black):

| Drone scene, Real-Time 2.0, partial scans | Black frames |
| --- | --- |
| Baseline | 20-24 of 120 |
| Timeline paused | 0 |
| Lidar render product paused (twice) | 0 |
| Drone motion callback off, lidar on | 21 of 120 |

SICK's asset ships `omni:sensor:Core:accumulateOutputs` false (partial scans) and our default kept it. Setting it true
(`--full-scan`) stops the flashing. Why partial scans blank the viewport is not known (closed-source renderer).

## Changed
- `tools/fuelsight_lidar.py`: `add_picoscan(full_scan=True)` and `--full-scan` are the default. `--no-full-scan` opts out;
  commands that pass `--full-scan` still work. The drone, bench and `sim-drone` scenes pass the value through.
- Commands and docs no longer mention `--full-scan`; `docs/architecture.md` describes the new default.

## Verified (lab PC, default arguments, Real-Time 2.0)
- Bench: 0 black frames of 240. `lidar-check`: 15.00 Hz, 276 deg FOV, 0.5 deg step. 15 FAIL, 9 PASS; the FAILs are the
  known range and LaserScan-angle problems.
- Drone: 0 black frames of 240. Points at 15.0 Hz sim time at 4, 6 and 8 m; **none at 2 m** (roadmap issue 6).
- `bash tools/lint.sh` passes.

## Not verified
- `sim-drone` (fails at startup, roadmap issue 2), `--no-full-scan` after the change, `--mount horizontal`.

## Also learned
- **RTX Interactive (Path Tracing) all but stops sim time** (0-0.02 s per 100 app updates, 2 s in Real-Time 2.0), so the
  lidar and odometry stop too.
- **Don't toggle render settings in a live app you want to keep.** After switching render mode, multi-tick and the lidar's
  render product at runtime, a later scene reload ended in a GPU crash (`ERROR_DEVICE_LOST`). Cause not proven.
- The motion BVH flags tried did not take effect (roadmap issue 5).
