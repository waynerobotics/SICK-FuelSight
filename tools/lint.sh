#!/usr/bin/env bash
# The lint checks CI runs. Run them before pushing: `bash tools/lint.sh`.
#
# Needs only pixi: `pixi exec` fetches pinned ruff and shellcheck into a cache, so neither
# pixi environment has to be installed (and pixi.lock is untouched).
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

echo "[lint] ruff (config: ruff.toml)"
pixi exec --spec "ruff==0.17.8" ruff check --no-cache .

echo "[lint] private data (tools/check_private.py)"
pixi exec --spec "python=3.12" python -I tools/check_private.py

echo "[lint] shellcheck"
# Errors only for now; the existing warnings (SC2155 in scripts/sim_activate.sh) are a separate issue.
pixi exec --spec "shellcheck==0.11.0" shellcheck --severity=error scripts/*.sh tools/*.sh tools/git-hooks/*

echo "[lint] OK"
