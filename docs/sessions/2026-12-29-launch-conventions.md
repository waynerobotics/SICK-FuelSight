# Session 2026-12-29: launch file layout and ROS conventions

Branch `refactor/13-launch-conventions` (#13). Preparation for more contributors, and for the Gazebo work.

## Changed
- All five launch files: every argument, include and node is a named variable, and the returned list holds only names.
- `fuelsight_dog`: the preview's standing pose moved from the launch file to `config/standing_pose.yaml`.
- `package.xml` of `fuelsight_bringup`, `fuelsight_mapping` and `fuelsight_picoscan`: added the missing
  `ament_index_python`.
- New `docs/ros-conventions.md`. `README.md` has a "New here?" section, and the `fuelsight_dog`, `fuelsight_drone` and
  `fuelsight_mapping` READMEs list their launch arguments.
- Lidar rule: generic lidars are allowed in Gazebo for pipeline work. In Isaac Sim it is still SICK's RTX model only.
- `CLAUDE.md` (2026-12-30): a "Decisions and scope" section (only confirmed decisions go into files and PRs, and edits stay
  within the request). The GitHub workflow runs only on the person's go-ahead ("execute pipeline"), with a note of what
  is being pushed. `docs/README.md` matches.

## Decided (2026-12-30)
- Gazebo uses the X650, starting from PX4's `x500` model and settings. Its unmeasured values may be estimated. Isaac Sim
  still gets no invented X650 numbers.

## Verified (lab PC)
- Each launch file before and after the change: same arguments, nodes, command lines, parameters and topics. Covered:
  Go2 (preview and `use_sim_time`), X650, mapping, bringup `sim` and `real` (`rviz:=false`; no sensor connected).
- The five packages build; `bash tools/lint.sh` passes.

## Not verified
- rviz in `bringup.launch.py`, the real sensor, and anything against a running Isaac Sim (another account had the GPU).

## Reviewed, not changed
- `tools/`: the findings are in the roadmap, each for its own issue. They need Isaac Sim to verify.
