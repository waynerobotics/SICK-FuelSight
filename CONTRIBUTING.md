# Contributing: issue → branch → PR → main

Every change reaches `main` through a reviewed pull request. People and Claude sessions follow the same flow, so the
reason for each change (issue), the change itself (PR diff) and its verification (PR body) stay linked.

## The flow

1. **Issue.** Open one with a template (Bug / Feature / Task). It says what is wrong or wanted and when it's done.
   Small fixes (typos, a broken link) may skip the issue, but they still go through a PR.
2. **Branch** from an up-to-date `main`, one branch per issue:
   `<type>/<issue>-<short-slug>`, e.g. `fix/12-lidar-near-range`, `feat/15-go2-mast-lidar`, `docs/18-dock-plan`.
   Types: `feat`, `fix`, `docs`, `refactor`, `test`, `ci`, `chore`.
3. **Commits** use [Conventional Commits](https://www.conventionalcommits.org/): `type(scope): summary`. Scopes:
   `sim`, `ros`, `lidar`, `go2`, `drone`, `ci`, `docs`. Keep the branch on its issue; open a new issue for other
   work you find along the way.
4. **PR into `main`.** Fill in the template. `Closes #<issue>` in the body closes the issue on merge. Open it as a
   draft while work is in progress.
5. **Review and merge** (the maintainer). Squash-merge: the PR title becomes the commit on `main`. The branch is
   then deleted.

## Code style

- ROS packages and launch files: [docs/ros-conventions.md](docs/ros-conventions.md).
- Python: 120 columns, checked by ruff (`bash tools/lint.sh`).
- Write for someone who is new to the project: plain, explicit code, and a README that matches what the package does.

## Verification

CI (`.github/workflows/ci.yml`) runs on every PR:

| Job | What it checks |
| --- | --- |
| `lint` | `pixi lock --check` (lockfile matches `pixi.toml`), then `tools/lint.sh`: ruff (syntax errors, pyflakes), the private-data check and shellcheck |
| `ros-build` | Installs the `default` env from the lockfile, `pixi run build`, `pixi run ros-check --no-sim`, `pixi run test-unit` |

CI can't run Isaac Sim: GitHub's runners have no RTX GPU, and a person has to accept NVIDIA's EULA. For changes to
the `sim` env, `tools/`, or the scenes, run the relevant check on the lab PC (`sim-test`, `sim-check`, `sim-live ...`,
`ros-check`) and paste the result in the PR's "How it was verified" section.

Tests: `tests/unit/` is plain pytest (`pixi run test-unit`). Put a test there whenever the code can run without Isaac
Sim: math, parsing, checks on synthetic data. `tests/sim/` runs inside one headless Isaac Sim
(`pixi run -e sim sim-test`). Keep those few and aimed at what only the simulator can show: the lidar returns, the
scenes' topics and frames. A known simulator bug gets a `pytest.mark.xfail(strict=True, raises=AssertionError)` test,
so the fix shows up as a failure to clean up.

Run lint before pushing: `bash tools/lint.sh` (needs only pixi).

## Private data

Tokens, keys, IP addresses, `/home/<user>` paths and names or other personal details of people and machines never go in
the repo: not in code, docs, pasted logs, commits, issues or PRs. Write a placeholder such as `<lab PC IP>` instead.
`tools/check_private.py` looks for them and runs in `tools/lint.sh`, so CI fails on them. It prints only where a
finding is, never the text itself.

- Turn on the pre-commit hook once per clone, so a commit is stopped before it's made:
  `git config core.hooksPath tools/git-hooks`.
- Names, machine names and anything else the check can't guess go in `~/.config/fuelsight/private-words`, one per
  line. That file stays outside the repo. Your own user name and host name are checked without it.
- A line with `private-ok` in it is skipped. Use it only for text that is meant to be public.
- If something private was already pushed, deleting it in a new commit isn't enough: it's still in the history. Revoke
  or rotate it (a token, a key), then tell the maintainer.
- `isaac-stream` prints `***` instead of the sim-live token, makes a new token on every start, and keeps Kit's log
  files (which still record the token) readable only by you. Never paste a Kit log file into an issue or PR without
  checking it with `python tools/check_private.py <file>` and removing the token line.

## Claude sessions

Claude follows the same flow. The rules are in [CLAUDE.md](CLAUDE.md#workflow-issue--branch--pr). In short: it works on an
issue branch, never commits to `main`, never merges, and changes `docs/roadmap.md` only when asked to or when the
change differs from it (then in the same commit as the code).
On the lab PC, `gh` isn't logged in and there's no push key. Claude commits locally there and hands over the issue and
PR text, and a person pushes and opens the PR.

## Repository settings (admin, once)

These can't be set from files in the repo. In GitHub → Settings:

- **General → Pull Requests:** allow squash merging only; enable "Always suggest updating pull request branches" and
  "Automatically delete head branches".
- **Rules → Rulesets → New branch ruleset** for `main` (the default branch):
  - Restrict deletions; block force pushes.
  - Require a pull request before merging. With a single maintainer, set required approvals to **0**: GitHub
    doesn't let a PR's author approve it, and the maintainer pushes Claude's branches too. Raise it once there is a
    second reviewer.
  - Require conversation resolution before merging.
  - Require status checks to pass: `lint` and `ros-build` (they appear in the list after CI has run once).
- Optional: add `.github/CODEOWNERS` with the maintainer's GitHub handle, so they're requested as reviewer
  automatically.
