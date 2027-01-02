# FuelSight docs (shared context for people and Claude sessions)

**Start of a session:** read this file, [architecture.md](architecture.md) and [roadmap.md](roadmap.md). `CLAUDE.md` in
the repo root has the hard rules; these docs explain how the pieces fit.

**Roadmap updates:** `roadmap.md` changes only when someone asks for a roadmap update, or when a confirmed change that
differs from it is ready to commit. Then the update goes in the same commit as the code. It is not updated at the end
of a session. What changed and how it was verified go in the PR body. The exact rule is in `CLAUDE.md`.
Workflow: [../CONTRIBUTING.md](../CONTRIBUTING.md).

| File | What it holds |
| --- | --- |
| [architecture.md](architecture.md) | How Isaac Sim, the sim-live Python Server, the scenes, ROS and the lab PC fit together; how to add a robot or sensor |
| [ros-conventions.md](ros-conventions.md) | How we write ROS packages and launch files, and how we name things |
| [roadmap.md](roadmap.md) | Ordered next steps, open issues, `TODO(x650)` measurements. The only place for plans and decisions; history is in GitHub |
| [picoScan/](picoScan/README.md) | SICK picoScan150 Pro-1 data sheet numbers, and how the sim compares with them |

Branches: `main` is the Isaac Sim 6.2 / Isaac Lab 3.0 setup. It only changes through reviewed PRs; work happens on
`<type>/<issue>-<slug>` branches. The old Isaac Sim 5.1 setup is the `isaac-5.1` tag. Never
run it on the lab PC (RTX 5080).
