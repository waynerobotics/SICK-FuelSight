# FuelSight docs (shared context for people and Claude sessions)

**Start of a session:** read this file, [architecture.md](architecture.md), [roadmap.md](roadmap.md) and the newest
note in [sessions/](sessions/). `CLAUDE.md` in the repo root has the hard rules; these docs explain how the pieces fit.

**When a change goes to GitHub:** add `sessions/YYYY-MM-DD-<topic>.md` (what changed, what was verified, what broke) and
update `roadmap.md`. Commit both together with the code they describe, on the issue branch. The PR links the issue and
the note. Claude does this only when told to run the pipeline (see `CLAUDE.md`), not at the end of every session.
Workflow: [../CONTRIBUTING.md](../CONTRIBUTING.md).

| File | What it holds |
| --- | --- |
| [architecture.md](architecture.md) | How Isaac Sim, the sim-live Python Server, the scenes, ROS and the lab PC fit together; how to add a robot or sensor |
| [ros-conventions.md](ros-conventions.md) | How we write ROS packages and launch files, and how we name things |
| [roadmap.md](roadmap.md) | Ordered next steps, open issues, `TODO(x650)` measurements |
| [sessions/](sessions/) | One dated note per working session |
| [plans/](plans/) | Approved implementation plans |
| [picoScan/](picoScan/README.md) | SICK picoScan150 Pro-1 data sheet numbers, and how the sim compares with them |

Branches: `main` is the Isaac Sim 6.2 / Isaac Lab 3.0 setup. It only changes through reviewed PRs; work happens on
`<type>/<issue>-<slug>` branches. The old Isaac Sim 5.1 setup is the `isaac-5.1` tag. Never
run it on the lab PC (RTX 5080).
