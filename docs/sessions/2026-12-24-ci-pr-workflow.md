# Session 2026-12-24: CI and the issue → branch → PR workflow

Branch `chore/issue-pr-workflow` (bootstrap: there was no issue to number it with, because the workflow didn't exist
yet).

## Before
No `.github/`: no CI, no issue or PR templates. Every commit went straight to `main`. `gh` isn't logged in on the lab
PC and it has no push key, so Claude can't open issues or PRs from there.

## Added
- `.github/workflows/ci.yml`. `lint` runs `pixi lock --check` and `tools/lint.sh`. `ros-build` installs the `default`
  env (locked, cached from `main`), runs `pixi run build` and `pixi run ros-check --no-sim`. There's no sim job:
  GitHub's runners have no RTX GPU, and the EULA needs a person.
- `tools/lint.sh` + `ruff.toml`: ruff `E9,F` (with `argv` declared as a builtin for sim-live scripts) and shellcheck
  at error severity. Tools are pinned and fetched with `pixi exec`, so `pixi.lock` is unchanged.
- Issue forms (Bug / Feature / Task, blank issues off), a PR template, `dependabot.yml` for Actions.
- `CONTRIBUTING.md`: the flow, branch and commit naming, what CI covers, and the repo settings to apply by hand.
- `CLAUDE.md`: a "Workflow" section. Claude starts from an issue, works on its branch, never commits to `main` or
  merges, and hands over the PR text when it can't push.

## Verified
- `bash tools/lint.sh` passes on the current tree. Before the config, ruff flagged only the injected `argv` (F821).
- `pixi lock --check`: up to date. All `.github` YAML parses; `actionlint` is clean on `ci.yml`.
- **Not verified:** the workflow hasn't run on GitHub yet. The first PR is its first run. The `ros-build` job may
  need its disk cleanup step adjusted if the runner runs out of space.
