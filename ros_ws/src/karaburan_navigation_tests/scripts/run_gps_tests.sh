#!/usr/bin/env bash
set -eo pipefail

prefix="$(ros2 pkg prefix karaburan_simulation)"
repository_root="$(dirname "$(dirname "$(dirname "$prefix")")")"
report_root="${1:-$repository_root/test-results-$(date +%Y%m%d%H%M%S)}"
shift || true
mkdir -p "$report_root"
# Full routes are deliberately opt-in. The normal suite calls the bounded smoke mode.
ros2 run karaburan_navigation_tests gps_test_suite \
  --mode full --output "$report_root" "$@"
