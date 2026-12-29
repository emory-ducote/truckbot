#!/usr/bin/env bash
# Reformat first-party code in place: clang-format (C++) + black (Python),
# then auto-fix the safe ruff findings. Third-party src/rplidar_ros/,
# build/, install/ and log/ are excluded (see .clang-format / pyproject.toml).
set -euo pipefail
cd "$(dirname "$0")/.."

# Tracked + untracked (but not ignored) first-party C++ sources.
git ls-files --cached --others --exclude-standard -z -- '*.cpp' '*.cc' '*.h' '*.hpp' \
    | grep -zv '^src/rplidar_ros/' \
    | xargs -0 clang-format -i

black .

ruff check --fix .
