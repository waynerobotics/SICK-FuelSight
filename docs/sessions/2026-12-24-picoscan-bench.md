# Session 2026-12-24: picoScan150 Pro-1 bench scene (#3)

Branch `feat/3-picoscan-bench`, issue #3. The plan was approved at the start of the session; what was built follows.

## Before
- Re-ran the live drone scene on the lab PC: it still works (`sim-live tools/live/drone.py --mount horizontal
  --full-scan`, points at ~7.8 Hz wall time under a load of ~44, setpoint (2, 0, 2.5) reached).
- Read SICK's PICS150-01000 Pro-1 data sheet and the LiDAR white paper (`docs/picoScan/`). Dumped SICK's RTX asset
  from the asset server and compared the two. The asset already has the Pro-1 as `Product=picoScan150Pro` with all
  11 Dynamic Sensing Profiles; its housing matches the data sheet's dimensions. Differences: 905 vs 940 nm,
  divergence 0 vs 0.27°, 1 vs 3 returns.

## Added / changed
- `tools/fuelsight_lidar.py`:
  - data sheet constants `PICS150_PRO1` and `PROFILES` (Hz, resolution, typical ranges);
  - `DATASHEET_OVERRIDES` (wavelength 940 nm, 3 returns), applied by `--datasheet`;
  - `lidar_attributes(args)`;
  - `add_picoscan(..., attributes=)`.
- The drone scenes (`fuelsight_drone.py`, `sim_drone.py`) pass `attributes=lidar_attributes(args)` through, so the
  shared `--datasheet` flag works there too.
- `tools/fuelsight_lidar_bench.py` + `tools/live/lidar.py`: `LidarBenchScene`. The sensor sits on a stand with its
  scan plane at `--height`. Targets:
  - near-range ladder 0.05–5 m;
  - 10 m ring over the back (FOV edges + blind sector);
  - panels at 10–80 m.

  Publishes `/fuelsight/lidar/{scan,points}`, `/clock`, `/tf_static bench → picoscan150`. At start-up it prints
  the asset attributes next to the data sheet values.
- `tools/lidar_check.py` + pixi task `lidar-check` (default env): PASS/FAIL/INFO/NOTE per data sheet item. Exits 1 on
  any FAIL.
- `docs/picoScan/README.md`: the spec tables, the sim-vs-data-sheet tables and SICK links. The PDFs are git-ignored.
- Architecture, roadmap, CLAUDE.md commands.

## Verified (lab PC, isaac-stream + sim-live; ROS side in the default env)
- `sim-live tools/live/lidar.py --full-scan` builds in ~1.3 s. SICK's housing (case + rear system plug) is on the
  stage and visible. Its world bbox is 60 × 60 × 82 mm around the emitter at 0.5 m.
- `lidar-check`, Profile01: 12 PASS, 14 FAIL.
  - PASS: rate, frame, FOV, blind sector, step, LaserScan bins, systematic error, 5 m post, 10 m panel.
  - FAIL: LaserScan angles, posts at 4 m and closer, panels at 15 m and beyond within the typical range.
- `lidar-check --profile Profile09_15Hz_0p05deg`: 5520 rays, 0.05° step; 4 m and 5 m posts at 100 %, nothing at
  3 m or closer; 15 m panel detected, 20 m at 3–7 %.
- `--datasheet`: wavelength 940 and 3 returns are applied, and the output is unchanged in kind.
- drone → lidar → stop: each scene closes cleanly. The drone still publishes with `--datasheet`.
- `bash tools/lint.sh` OK; `pixi lock --check` up to date (only a task was added).

## Found (all in the roadmap as follow-ups)
- **Near range:** nothing at 3 m or closer on any profile. This is open issue 1, now measured on a clean bench.
- **Effective range:** ~15 m on plain surfaces. Remission needs SimReady non-visual materials, and visual albedo
  changes nothing: unbinding the material made no difference.
- **LaserScan angles:** wrong (±179.75°, 0.651°). The helper assumes a 359.5° FOV for this solid-state asset.
- **Divergence:** setting both h and v divergence makes the lidar publish nothing, with no error. That's why it's
  not in `DATASHEET_OVERRIDES`.
- **Random detection:** returns drop out from scan to scan (~70 % of ring rays at 10 m), and the 5 m post's rate
  varies from 30 to 100 % between runs. `lidar-check` uses a detection threshold (`--min-detect`, default 50 %).
- **Import order:** the first `import` of a module before reloading its dependencies binds stale names (it hit
  `tools/live/lidar.py`, fixed there). `drone.py` has the same order.
- **Gotcha:** a scratch file named `inspect.py` next to a script shadows the stdlib `inspect` module (rclpy imports
  it). Run scratch scripts with `python -I`.

## Not verified
- I didn't look at the WebRTC stream myself. The housing's visibility was checked on the stage (USD visibility and
  bbox), not on screen.
- No comparison with the real sensor (`sick_scan_xd`).
