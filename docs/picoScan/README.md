# SICK picoScan150 Pro-1 (PICS150-01000, part no. 1134610)

The 2D lidar on the drone (and later the Go2). In sim it is SICK's own RTX asset on NVIDIA's asset server,
`/Isaac/Sensors/SICK/picoScan100/SICK_picoScan100.usd`, Product variant `picoScan150Pro`. The bench scene shows it
alone among known targets: `sim-live tools/live/lidar.py`, then `pixi run lidar-check` (see below).

The PDFs aren't committed; they are git-ignored here (`docs/picoScan/*.pdf`). Get them from SICK:
- Data sheet "PICS150-01000 Pro-1" (2026-11-20): <https://www.sick.com/1134610> (also CAD, operating instructions).
- White paper "LiDAR sensor functionality and variants" (8022040, 2018-07): background on HDDM+ and multi-echo; no
  picoScan numbers.

The numbers below are in code as `fuelsight_sim.lidar.PICS150_PRO1` and `PROFILES`.

## Data sheet (what matters for sim)
| Item | Value |
| --- | --- |
| Aperture | 276° (−138° … +138°) |
| Working range | 0.05 m … 120 m (120 m only on reflectors with range extension) |
| Typical range, 10 klx | 75 m @ 90 % remission, 40 m @ 10 % (Profile01; see the profile table) |
| Light source | infrared, 940 nm |
| Spot divergence | 4.8 mrad (0.27°) horizontal and vertical; 8 mm spot on the front screen |
| Echoes | 3 |
| Systematic error | ±20 mm typ., ±30 mm max |
| Statistical error | ≤ 2 mm (1 σ, 0.05 m … 5 m) |
| Scan field flatness | ±1° |
| Data output | 30° segments at ≤ 25 Hz, 60° at ≥ 30 Hz; latency ≤ 10 ms / ≤ 15 ms |
| Weight | 220 g without system plug |
| Size (L × W × H) | 60 × 60 × 82 mm; transmission axis 19.03 mm below the top |
| Interfaces | Ethernet: UDP (Compact, MSGPACK), TCP (LMDscandata), native ROS 2 (DDS); IMU, PTP |

### Dynamic Sensing Profiles (asset `Profile` variants)
Typical range at 10 klx, "Standard" sensitivity.

| Asset variant | Scan | Resolution | 10 % | 90 % |
| --- | --- | --- | --- | --- |
| `Profile01_15Hz_0p5deg` (default) | 15 Hz | 0.5° | 40 m | 75 m |
| `Profile02_15Hz_0p33deg` | 15 Hz | 0.33° | 40 m | 75 m |
| `Profile03_20Hz_0p1deg` | 20 Hz | 0.1° | 27 m | 45 m |
| `Profile04_20Hz_0p25deg` | 20 Hz | 0.25° | 34 m | 65 m |
| `Profile05_25Hz_0p25deg` | 25 Hz | 0.25° | 33 m | 62 m |
| `Profile06_30Hz_0p1deg` | 30 Hz | 0.1° | 25 m | 30 m |
| `Profile07_40Hz_0p25deg` | 40 Hz | 0.25° | 29 m | 55 m |
| `Profile08_50Hz_0p25deg` | 50 Hz | 0.25° | 27 m | 52 m |
| `Profile09_15Hz_0p05deg` | 15 Hz | 0.05° | 25 m | 25 m |
| `Profile10_40Hz_0p125deg` | 40 Hz | 0.125° | 24 m | 30 m |
| `Profile11_15Hz_1p0deg` | 15 Hz | 1° | 40 m | 75 m |

## Sim vs data sheet (Isaac Sim 6.2, asset `modelVersion` 1.2.0, measured 2026-12-24)
Asset attributes (printed by the bench at start-up):

| Item | Asset | Data sheet | `--datasheet` |
| --- | --- | --- | --- |
| Housing | 60.2 × 60.0 × 82.1 mm, rear system plug, no collision/mass | 60 × 60 × 82 mm, 220 g | – |
| Emitter below housing top | 18.8 mm | 19.03 mm | – |
| FOV / rays (Profile01) | ±138°, 552 rays, 15 Hz | ±138°, 0.5°, 15 Hz | – |
| `nearRangeM` / `farRangeM` | 0.05 / 75 (Profile09: 25) | 0.05 / 75 typical | – |
| `minReflectance` @ `minReflectionRangeM` | 0.1 @ 40 m | 10 % @ 40 m | – |
| `rangeAccuracyM` | 0.02 | ±20 mm | – |
| `waveLengthNm` | 905 | 940 | 940 |
| `maxReturns` | 1 | 3 echoes | 3 |
| `divergenceHor/VerDeg` | 0 / 0 | 0.27 / 0.27 | not set: with both set, the lidar publishes nothing (no log error); either alone works |
| `minDistBetweenEchosM` | 0.4 | – | – |

Measured on the bench with `lidar-check`:

| Check | Profile01 | Profile09 | Matches data sheet? |
| --- | --- | --- | --- |
| Rate (sim time) | 15.00 Hz | 15.00 Hz | yes |
| FOV, blind sector | −137.5 … 138.0°, 0 returns behind | −137.95 … 138.0° | yes |
| Angular step | 0.500° | 0.050° | yes |
| Systematic error (10 m ring) | −0.0 … +0.1 mm | −0.2 mm | yes |
| Range noise (same ray, 10 m) | 7.5 mm std | 18.4 mm std | n/a (spec is for 0.05 … 5 m) |
| Closest detected post | 4–5 m (5 m: 30–63 %, 4 m: 17–27 % of scans) | 4 m (100 %) | **no**: nothing at 3 m or closer |
| Detection on plain surfaces | 10 m: 100 %, 15 m: 17–20 %, 20 m+: 0 % | 15 m: 100 %, 20 m: 3–7 % | **no**: data sheet 40 m @ 10 % |
| Remission (10 % vs 90 % albedo) | no difference | no difference | not modelled (see below) |
| LaserScan metadata | 552 bins over ±179.75°, step 0.651° | 5520 bins, ±179.98° | **no**: the bins are right, the angles are wrong |
| Detection | random from scan to scan (~70 % of ring rays at 10 m) | ~73 % | – |

Notes:
- **Remission** comes from SimReady non-visual materials (`omni:simready:nonvisual:*`), not from visual albedo.
  Unbinding the panels' PreviewSurface material changed nothing. The bench doesn't set non-visual materials yet.
- **LaserScan angles:** Isaac's ROS LaserScan helper reads this solid-state asset as `horizontalFov 359.5`,
  `azimuthRange ±179.75` (Kit log), so `angle_min`/`increment` are wrong. Use the PointCloud2, which is right.
- **Full scans:** the ROS helper's `fullScan` is deprecated and ignored in 6.2. The scenes set
  `accumulateOutputs`, which is what makes one message per rotation. SICK's asset ships it off (`--no-full-scan`).
- **Housing:** SICK ships two system-plug variants. The rear one is visible and the bottom one is hidden, which
  matches the data sheet ("assembled to the rear").
