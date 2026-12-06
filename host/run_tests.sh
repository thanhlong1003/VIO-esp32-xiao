#!/usr/bin/env bash
# Builds and runs every host test (no hardware, no ESP-IDF). Exit code 0 = all passed.
# Used by CI; run it before flashing a change to the VO library.
set -uo pipefail
cd "$(dirname "$0")"
./build_host.sh >/dev/null || exit 1

fail=0
run() {
    local name="$1"; shift
    if out=$("$@" 2>&1); then
        printf 'PASS  %-38s %s\n' "$name" "$(echo "$out" | grep -m1 'home error')"
    else
        printf 'FAIL  %-38s\n%s\n' "$name" "$out"
        fail=1
    fi
}

run "mavlink round trip"                    ./build/mavlink_test
run "mission, down-looking, 66 deg"         ./build/synthetic_test 90 66
run "mission, 45 deg tilt"                  ./build/synthetic_test 45 66
run "mission, 100 deg lens"                 ./build/synthetic_test 90 100
run "mission, camera rotated 90"            env PVO_ROT=90 ./build/synthetic_test 90 66
run "mission, camera rotated 180, 45 tilt"  env PVO_ROT=180 ./build/synthetic_test 45 66
run "hand-held square, no FC"               ./build/synthetic_test 90 66 nofc square
run "mission, 3 frames dropped every 2 s"   env PVO_DROP=3 ./build/synthetic_test 90 66

# A wrong rotation setting must be caught (path error), or the test checks nothing.
if ./build/synthetic_test 90 66 >/dev/null 2>&1 && ! env PVO_ROT=0 PVO_ROT_TRUE=90 ./build/synthetic_test 90 66 >/dev/null 2>&1; then
    echo "PASS  wrong camera rotation is detected"
else
    echo "FAIL  wrong camera rotation is not detected"; fail=1
fi

if command -v python3 >/dev/null && python3 -c 'import pymavlink' 2>/dev/null; then
    run "encoder/parser vs pymavlink"       python3 mavlink_crosscheck.py
else
    echo "SKIP  encoder/parser vs pymavlink      (pip install pymavlink)"
fi
exit $fail
