<!-- Title: conventional commit, e.g. `feat(sim): picoScan150 mast mount on the Go2`. It becomes the squash commit. -->

Closes #

## What changed

## How it was verified
<!-- Commands and results. CI can't run Isaac Sim: for sim changes, paste the lab PC output (sim-check table,
     topics seen in ROS). Say what was NOT verified and why. -->

## Checklist
- [ ] Solves one issue; unrelated changes are in their own issue/PR
- [ ] CI is green (`lint`, `ros-build`); `bash tools/lint.sh` passes locally
- [ ] `pixi.lock` is committed if `pixi.toml` changed
- [ ] Session note in `docs/sessions/` and `docs/roadmap.md` updated (Claude sessions, or any behaviour change)
- [ ] CLAUDE.md rules hold (sim env never sources ROS, RTX picoScan only in Isaac Sim, no invented `TODO(x650)` numbers, no tokens in logs)
