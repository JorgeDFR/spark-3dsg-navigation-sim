#!/usr/bin/env bash
set -euo pipefail
fail() {
  printf 'Core test preflight: %s\n' "$1" >&2
  exit 1
}

if [[ $(id -un) != spark || $(id -u) == 0 || $(id -u) != "$EXPECT_UID" || $(id -g) != "$EXPECT_GID" ]]; then
  fail "expected spark with UID:GID ${EXPECT_UID}:${EXPECT_GID}, found $(id)"
fi
for input in /home/spark/data "$SIM_ROOT"/{config,data/scenes,data/worlds,examples,scenarios}; do
  if ! awk -v mount="$input" '$5 == mount && $6 ~ /(^|,)ro(,|$)/ { found = 1 } END { exit !found }' /proc/self/mountinfo; then
    fail "expected a read-only mount at $input"
  fi
done
probe=$(mktemp -p /home/spark/output .write-test.XXXXXX) || fail "cannot create a file in /home/spark/output"
trap 'rm -f "$probe"' EXIT
owner=$(stat -c '%u:%g' "$probe")
[[ $owner == "${EXPECT_UID}:${EXPECT_GID}" ]] || fail "output file owner was $owner, expected ${EXPECT_UID}:${EXPECT_GID}"
rm "$probe"
trap - EXIT
ros2 launch spark_navigation_sim executor_only.launch.py --show-args
test_dir=$(mktemp -d -p /home/spark/output core-tests.XXXXXX)
exec python3 -m pytest --basetemp="$test_dir/results" -p no:cacheprovider -q tests/unit tests/contracts tests/integration
