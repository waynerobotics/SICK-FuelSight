# Roadmap

Update this at the end of every session. Newest decisions win; history lives in `sessions/`.

## Open issues (fix before relying on the lidar for landing)
1. **RTX picoScan150 drops returns closer than ~3.5 m.** Measured 2026-12-21 with a probe box under the drone (lidar
   pointing down): detected at 4.0 m, not at 3.0 m or 1.5 m. The box still blocks the floor behind it, so the hit
   happens and then gets discarded. The OmniLidar has `nearRangeM` 0.05, `minDistBetweenEchosM` 0.4,
   `minReflectance` 0.1 @ `minReflectionRangeM` 40. Isaac's changelog says near-hit handling depends on
   `minDistBetweenEchos`. The real sensor measures from 0.05 m, so the sim is wrong for anything close (landing, the
   dog). Next: try overriding these attributes through `Lidar.create(attributes=...)`, test other Profiles, compare
   with `SICK_picoScan150.json` in `extsDeprecated/isaacsim.sensors.rtx`, then ask NVIDIA/SICK.
2. **Standalone `sim-drone` fails at startup:** `ModuleNotFoundError: isaacsim.core.experimental`. Isaac Lab's
   `launch_simulation` app doesn't load those extensions. This predates 2026-12-21 (the committed version fails the
   same way). Fix by enabling the extensions after launch, or by switching the imports to what Isaac Lab loads.
3. **Sim speed on the shared lab PC:** 0.36× real time on 2026-12-21. Even an empty stage only reached 24 fps, while
   another account's jobs held the load average at ~31 on 32 cores. Check `uptime` before judging performance.
4. **The Python Server prints its auth token to stdout at startup.** Don't save `isaac-stream` output where other
   accounts can read it. Delete `~/.local/state/fuelsight/isaac_live_token` to rotate the token (it's recreated on the
   next start).

## Process (from 2026-12-24)
Work goes issue → `<type>/<issue>-<slug>` branch → PR into `main` (see `CONTRIBUTING.md`). The open issues and next steps
below should each become a GitHub issue; once they exist, put the issue number next to each item here.

To do once (maintainer): merge the `chore/issue-pr-workflow` PR, then apply the repository settings at the end of
`CONTRIBUTING.md` (squash-only, ruleset on `main` requiring `lint` + `ros-build`).

Follow-up issues found while adding CI:
- shellcheck warnings SC2155 in `scripts/sim_activate.sh` (lint runs at `--severity=error` until fixed).
- `ruff format` would reformat 15 files; decide on formatting, then add `ruff format --check` to `tools/lint.sh`.
- `docs/picoScan/` (SICK datasheet + whitepaper PDFs, 2.3 MB) is untracked: commit, git-ignore, or link instead.
- Optional: `.github/CODEOWNERS` with the maintainer's handle; the Claude GitHub app for `@claude` on issues/PRs.

## Next steps (in order)
1. Fix or explain the lidar near-range cutoff (issue 1).
2. Multirotor dynamics in the live path: check whether the Isaac Lab Multirotor can run inside the open app; fix
   standalone `sim-drone` (issue 2).
3. **Dock scene:** Go2 + drone on one stage, fixed joint between trunk and drone body, toggled from ROS
   (`tools/live/dock.py`). Needs `build()` split into setup + `spawn(stage)`.
4. **picoScan150 on the Go2** (mast mount) using `fuelsight_lidar.add_picoscan`.
5. **ROS side:** a mapping consumer (e.g. accumulate `/fuelsight/drone/points` in `odom`) and an rviz2 config.

## TODO(x650): measurements needed (never invent these)
In `X650_SPEC`, `tools/fuelsight_drone.py`:
- all-up mass (battery, Pixhawk, picoScan150, mount)
- arm length (motor to centre)
- max thrust per motor (thrust table / stand test)
- prop torque-to-thrust ratio
- picoScan150 mount position in `base_link`

## Done
- 2026-12-24: CI (lint, ROS build), issue forms, PR template, issue → branch → PR workflow for people and Claude.
- 2026-12-21:
  - Repo cleanup: `main` = Isaac 6.2, `isaac-5.1` tag, stream logs ignored.
  - Shared docs.
  - Live drone + picoScan150 scene with PointCloud2 verified in ROS.
  - sim-live stale-reload fix.
- 2026-12-20: ROS bridge fix, WebRTC streaming, sim-live, live Go2.
