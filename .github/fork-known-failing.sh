#!/usr/bin/env bash
# For fork-tests.yml: succeeds when every test that failed in a `cargo test` log is listed in
# tests/KNOWN_FAILING_TESTS. `fork-known-failing.sh <nextest prefix> <log>`
set -euo pipefail
prefix=$1 log=$2
failed=$(sed -nE 's/^test (.+) \.\.\. FAILED$/\1/p' "$log" | sort -u)
counted=$(sed -nE 's/^test result: FAILED\. .* ([0-9]+) failed;.*/\1/p' "$log" | tail -n 1)
named=$(grep -c . <<<"$failed" || true)
# A build error, a crash of the test program or a line that did not parse is a failure of its own.
if [ -z "$counted" ] || [ "$counted" != "$named" ]; then
  echo "The log names $named failed tests, its last result says '${counted}'." && exit 1
fi
new=0
while read -r name; do
  if awk -v t="$prefix$name" '$1 == t { found = 1 } END { exit !found }' tests/KNOWN_FAILING_TESTS; then
    echo "known failing: $name"
  else
    echo "FAILED: $name" && new=1
  fi
done <<<"$failed"
exit "$new"
