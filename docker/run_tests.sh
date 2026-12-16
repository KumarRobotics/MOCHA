#!/bin/bash
# Run the upstream unit tests (colcon test) and print a one-line verdict.
cd /ws || exit 1
OUT="${MOCHA_TEST_DIR:-$(mktemp -d)}"
colcon test --parallel-workers 1 --event-handlers console_direct+ \
    --test-result-base "$OUT" --packages-select mocha_core
SUMMARY=$(colcon test-result --test-result-base "$OUT" --verbose)
echo "$SUMMARY"
LAST=$(echo "$SUMMARY" | tail -n 1)
echo "[demo] colcon test-result: $LAST"
if echo "$LAST" | grep -q "0 errors, 0 failures"; then
    echo "[demo] RESULT: PASS"
    exit 0
fi
echo "[demo] RESULT: FAIL"
exit 1
