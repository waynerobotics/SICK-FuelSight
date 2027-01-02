# CLAUDE.md

Guidance for working in this repo (SICK FuelSight: Unitree Go2 X + Holybro X650 + SICK picoScan150).

## Target stack

| Layer | Version | Where |
| --- | --- | --- |
| ROS 2 | Jazzy (RoboStack), Python 3.12, CycloneDDS | pixi env `default` |
| Isaac Sim | 6.2.0.0 (pip wheels), Python 3.12 | pixi env `sim` |
| Isaac Lab | 3.0.0 (`isaaclab[isaacsim,rsl-rl]`, bundles `isaaclab_contrib`) | pixi env `sim` |
| torch | 2.11.0 + CUDA 12.8 (torchvision 0.26.0, torchaudio 2.11.0) | pixi env `sim` |
| Lidar | SICK picoScan150Pro (real: `sick_scan_xd`; sim: SICK's RTX `picoScan100` asset, `Product` variant) | both |
| Lab PC | Ubuntu 24.04, RTX 5080 16 GB, driver 595.112.13 | hardware test machine |

## Shared context

- At the start of a session read `docs/README.md` (it points to `docs/architecture.md` and `docs/roadmap.md`). The
  roadmap is the shared context between sessions.
- **The roadmap changes in only two cases.** (1) The person asks for a roadmap update. (2) A change the person
  confirmed differs from the roadmap and is ready to commit: then update `docs/roadmap.md` to match, in the same
  commit as the code. Don't touch it at the end of a session, for ideas that were only discussed, or for anything else.

## Decisions and scope

- **Discussed isn't decided.** A decision is confirmed only when the person says so directly. If their reply doesn't
  clearly accept or reject it, ask again. Don't treat silence, or a reply about something else, as a yes.
- **Say which is which.** In replies, separate what is implemented, what is confirmed but not done, and what is only a
  proposal. Say so when an idea is Claude's own suggestion.
- **Only confirmed decisions go in files, commits, issues and PRs**, including the roadmap and other docs. Before
  committing or updating a PR, check that the person confirmed everything in it.
- **Edit files only when asked to.** A question gets an answer, not an edit.
- **Edit only the files the request needs.** If something else should change too, don't change it. List it as a next step
  in the summary for the person to confirm. If the work can't continue without it, ask with the question dialog
  (`AskUserQuestion`) and wait for the answer.

## Workflow: issue → branch → PR

All changes reach `main` through a PR that the maintainer reviews and merges. Details: `CONTRIBUTING.md`.

**Nothing in this section runs automatically.** Sessions usually start with discussion. When the person decides to
implement something, make only that change in the working tree.

- **Go-ahead:** the person says "execute pipeline", or clearly allows the entire GitHub workflow. That covers every step
  below without asking again at each one. A request for one step (e.g. "make an issue") covers only that step.
- **Say what is being pushed:** before pushing, write a note in the chat that lists every changed file and what changed in
  it. Leave out anything the person hasn't confirmed, and say that it was left out.

The pipeline:

- **Start from an issue.** Ask which issue the session is for. If there isn't one, draft it (title, area, goal, "done
  when") and open it with `gh issue create` if `gh` is logged in. Otherwise give the draft to the person to open, and
  get the number before branching.
- **Branch** from an up-to-date `main`: `<type>/<issue>-<slug>` (e.g. `fix/12-lidar-near-range`). One issue per
  branch. If you find other problems, note them as new issue drafts instead of fixing them on this branch. They go in
  the roadmap only if the person asks.
- **Commits:** Conventional Commits, `type(scope): summary` (scopes `sim`, `ros`, `lidar`, `go2`, `drone`, `ci`,
  `docs`). If the change differs from the roadmap, the roadmap update goes in the same commit (see Shared context).
- **Never** commit to `main`, merge a PR, force-push a branch someone else pushed, or change repo settings.
- **Before handing over:** run `bash tools/lint.sh`. Run the checks the change affects (`ros-check`, `sim-check`,
  `sim-live ...`) and put the results in the PR body, under "How it was verified". Say what wasn't verified.
- **PR:** fill in `.github/pull_request_template.md`, with `Closes #<issue>`. If `gh` is logged in and pushing works,
  push the branch and run `gh pr create` (as a draft until verified). Otherwise (the lab PC: no key, no `gh` login),
  end the session with the branch name and the PR title and body, ready to paste. The person pushes and opens the PR.

## Rules

- **pixi environments stay separate.** The `sim` env never sources ROS (`/opt/ros`, `install/setup.bash`).
  `scripts/sim_activate.sh` unsets `ROS_DISTRO` so Isaac's bridge auto-configures its bundled Jazzy libs, and
  `FUELSIGHT_KIT_ROS` pins the bridge distro to jazzy. Don't add `ROS_DISTRO` or ROS paths to the sim env.
- ROS and sim run in **separate terminals** with the **same `ROS_DOMAIN_ID`**. Sim uses Fast DDS and ROS
  uses CycloneDDS; they talk over DDS.
- **Lidar in Isaac Sim = SICK's RTX picoScan150 model only.** It is the reference for lidar behaviour in sim, so
  prefer it whenever the GPU is available. Use the experimental RTX API
  (`isaacsim.sensors.experimental.rtx.Lidar.create(config="picoScan100", variant={"Product": ..., "Profile": ...})`)
  with the frame id `picoscan150`. No ray-cast or generic stand-in lidars in Isaac Sim.
- **Generic lidars are allowed in Gazebo**, to develop the pipeline (motion, TF, mapping) without the GPU. Configure them
  from the data sheet numbers (`PICS150_PRO1`, `PROFILES` in `tools/fuelsight_sim/lidar.py`) and keep the topics and frame id
  the same as in Isaac Sim. Don't draw conclusions about the picoScan150 itself (range, noise, returns from vegetation)
  from them: those need Isaac Sim or the real sensor.
- **Never change the lab PC's NVIDIA driver**, and never run the Isaac Sim 5.1 setup (the `isaac-5.1` tag) on it.
- NVIDIA's EULA is accepted by a person (`pixi run -e sim isaac-configure`). Never auto-accept it.
- X650 airframe numbers may be estimates, in Isaac Sim and in Gazebo. Mark each one `estimate:` with where it came
  from, and replace it when it's measured. Unknown values stay `TODO(x650)` in `tools/fuelsight_sim/drone.py`.
- Quaternions: Isaac Lab 3.0 uses **xyzw**, while Isaac Sim's experimental APIs use **wxyz**. Isaac Lab data
  properties return `ProxyArray`; use `.torch`.
- Full Kit apps (`isaac-sim`, `isaac-stream`) start through `tools/kit_launch.py`, not the bare `isaacsim` CLI. It
  works around a Kit fast-importer bug that otherwise breaks `isaacsim.core.experimental.prims`, the RTX lidar and
  ~40 other extensions. Don't disable the fast importer instead: that crashes the app.
- **No private data in the repo:** no tokens, keys or passwords, no IP addresses (except 127.0.0.1, 0.0.0.0 and the
  picoScan150 factory default 192.168.0.1), no `/home/<user>` paths, and no names or personal details of people,
  machines or accounts. Write placeholders instead (`<lab PC IP>`, `<user>`). This covers code, docs, logs pasted into
  docs, commits, issues and PRs. `tools/check_private.py` checks for them (in `tools/lint.sh`); see `CONTRIBUTING.md`.
- The sim-live Python Server listens on 127.0.0.1 only and needs the token in `~/.local/state/fuelsight/` (the lab PC
  is multi-user). Keep it that way; never pass the token on a command line.
- **ROS code follows `docs/ros-conventions.md`.** Launch files are Python. Every argument, include and node is a named
  variable defined above `return LaunchDescription([...])`, and the returned list holds only those names.
- **Write for newcomers:** people join this project often. Prefer plain, explicit code over clever code, and update the
  package's README when its launch arguments, topics or parameters change.
- `display.launch.py` is only for a launch file dedicated to showing a robot's URDF, to verify it. It lives in that
  robot's package and starts `foxglove_bridge` by default. Launch files for anything else get a different name.
- Avoid deprecated 6.2 APIs (`isaacsim.core.api` World/objects, `isaacsim.sensors.rtx` commands). Use
  `isaacsim.core.experimental.*`, `isaacsim.core.simulation_manager`, `isaacsim.ros2.nodes` graph helpers.

## Commands

```bash
pixi run build                         # ROS workspace (src/ + Unitree msgs)
pixi run ros-check [--no-sim]          # ROS-side self-test / receive sim topics
pixi run -e sim sim-check [--ros-seconds 60]
pixi run -e sim sim-drone | sim-go2 | isaac-sim | isaac-stream
pixi run -e sim sim-live tools/live/go2.py [args] # run a scene inside the open isaac-stream (no restart)
pixi run -e sim sim-live tools/live/drone.py [--mount horizontal] # kinematic drone + picoScan150
pixi run -e sim sim-live tools/live/lidar.py [--lidar-profile P] [--datasheet] # picoScan150 Pro-1 bench
pixi run lidar-check [--profile P]     # bench output vs the data sheet (docs/picoScan/README.md)
pixi run test-unit                     # tests/unit: no Isaac Sim (CI runs it; launch-file tests need `build`)
pixi run -e sim sim-test               # tests/sim: Isaac Sim tests (RTX GPU; lab PC)
ros2 launch fuelsight_bringup bringup.launch.py mode:=sim [rviz:=false] # ROS terminal (source install/setup.bash): mapping + rviz
pixi run -e sim go2-train | go2-play   # isaaclab train/play, rsl_rl, Isaac-Velocity-Rough-UnitreeGo2
pixi lock                              # after editing pixi.toml; commit pixi.lock with it
bash tools/lint.sh                     # ruff + private-data check + shellcheck, same as CI (needs only pixi)
```

## Layout

- `tools/`: commands only: sim and check scripts (`sim_check.py`, `sim_drone.py`, `sim_go2.py`, `ros_check.py`,
  `lidar_check.py`, `check_private.py`, `isaac_stream.sh`).
- `tools/fuelsight_sim/`: the shared sim code, as a Python package (`from fuelsight_sim.lidar import add_picoscan`).
  `lidar.py` is the picoScan150 helper every scene uses plus the PICS150-01000 Pro-1 data sheet numbers
  (`PICS150_PRO1`, `PROFILES`); `scene.py` is what every scene shares (new stage, `Scene.close()`, `replace_scene`);
  `drone.py`, `go2.py`, `lidar_bench.py` are the scenes. Top-level imports stay stdlib only. A new module goes in
  `MODULES` in `__init__.py`, after the modules it imports from.
- `tools/live/`: scripts for `sim-live`. They run inside the open Isaac Sim (top-level `await`, injected `argv`), so they
  never own the app loop. Each one calls `fuelsight_sim.reload_all()` and then
  `FUELSIGHT_SCENE = await replace_scene(globals(), Scene(args))`, so the next script can close the scene. Scene logic
  that both a standalone script and a live script use goes in `fuelsight_sim/` (e.g. `go2.py`).
- `tests/unit/`: pytest, no Isaac Sim (CI). `tests/sim/`: pytest inside one headless Isaac Sim (lab PC).
- `.github/`: CI (`workflows/ci.yml`: lint, ROS build and unit tests; no Isaac Sim), issue forms, PR template.
- `docs/`: shared context (architecture, ROS conventions, roadmap). `docs/roadmap.md` is the only place for plans and
  decisions; history lives in GitHub (issues, PRs, git log).
- `scripts/`: pixi activation scripts.
- `src/`: this repo's ROS packages: `fuelsight_picoscan` (sick_scan_xd config, lidar xacro), `fuelsight_mapping`
  (octomap for now), `fuelsight_dog` (Go2 URDF/meshes from Unitree, per-link TF),
  `fuelsight_drone` (simplified X650 URDF),
  `fuelsight_bringup` (launch + rviz, `mode:=sim|real`). See `docs/architecture.md`. `external/` holds vcs-imported deps (`deps.repos`); `third_party/` holds fetched sources. Both are git-ignored.
