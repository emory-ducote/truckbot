#!/usr/bin/env bash
# cppcheck lint for first-party C++ only (src/rplidar_ros/ is third-party).
# clang-format owns style; cppcheck here is error/warning checks only.
set -euo pipefail
cd "$(dirname "$0")/.."

includes=()
for dir in src/*/include; do
    [ -d "$dir" ] && includes+=(-I "$dir")
done

# shellcheck disable=SC2046
cppcheck --enable=warning --error-exitcode=1 --quiet \
    --suppress=missingInclude \
    --suppress=missingIncludeSystem \
    --suppress=unknownMacro \
    --suppress='syntaxError:src/navigation/test/test_vehicle_pose.cpp' \
    "${includes[@]}" \
    $(git ls-files --cached --others --exclude-standard -- '*.cpp' \
        | grep -v '^src/rplidar_ros/')
