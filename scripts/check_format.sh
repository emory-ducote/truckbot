#!/usr/bin/env bash
# Verify formatting + lint for the whole repo. Exits non-zero on any drift.
# Run ./scripts/format.sh to fix most failures.
set -euo pipefail
cd "$(dirname "$0")/.."

black --check --diff .

ruff check .

# Tracked + untracked (but not ignored) first-party C++ sources.
git ls-files --cached --others --exclude-standard -z -- '*.cpp' '*.cc' '*.h' '*.hpp' \
    | grep -zv '^src/rplidar_ros/' \
    | xargs -0 clang-format --dry-run --Werror

./scripts/check_cppcheck.sh
