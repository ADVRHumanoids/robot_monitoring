#!/bin/bash
# Run the GUI test scripts against the mock lab (mock/mockctl up), on a
# virtual X display when xvfb-run is installed (screenshots then look like
# the real app), offscreen otherwise (buttons and dialogs draw flat).
#
#   xbot2_gui/tests/gui/run.sh [path/to/xbot2_gui] [test.qml ...]
#
# Each test gets a fresh settings folder, so your own settings are not used
# or changed. Screenshots land in $OUT (default: a temporary folder).

set -u

HERE="$(cd "$(dirname "$0")" && pwd)"
BIN="${1:-$HERE/../../../build/desktop_611_relwithdebinfo/xbot2_gui/xbot2_gui}"
shift || true
MOCK_PORT="${MOCK_PORT:-18080}"
DEAD_PORT="${DEAD_PORT:-18099}"
OUT="${OUT:-$(mktemp -d -t xbot2_gui_tests.XXXXXX)}"
TESTS=("$@")
[ ${#TESTS[@]} -eq 0 ] && TESTS=("$HERE"/tst_*.qml)

if ! curl -s -m 3 "http://127.0.0.1:$MOCK_PORT/version" > /dev/null; then
    echo "mock server not answering on port $MOCK_PORT (start it with mock/mockctl up)"
    exit 2
fi

failed=0
for test in "${TESTS[@]}"; do
    name="$(basename "$test" .qml)"
    cfg="$(mktemp -d)"
    mkdir -p "$cfg/iit-hhcm" "$OUT/$name"
    # tests named *disconnected* start pointed at a closed port
    port="$MOCK_PORT"
    [[ "$name" == *disconnected* ]] && port="$DEAD_PORT"
    printf '[client]\nhostname=127.0.0.1\nport=%s\n' "$port" > "$cfg/iit-hhcm/XBot2 UI.conf"

    if command -v xvfb-run > /dev/null; then
        display=(env QT_QPA_PLATFORM=xcb xvfb-run -a -s "-screen 0 1600x1000x24")
    else
        display=(env QT_QPA_PLATFORM=offscreen)
    fi
    XDG_CONFIG_HOME="$cfg" timeout 150 "${display[@]}" \
        "$BIN" --test "$test" "out:$OUT/$name" "mock:$MOCK_PORT" > "$OUT/$name.log" 2>&1
    rc=$?
    rm -rf "$cfg"

    if [ $rc -eq 0 ]; then
        echo "PASS $name"
    else
        echo "FAIL $name (exit $rc, log: $OUT/$name.log)"
        grep -A8 "TEST FAILED\|TEST ERROR" "$OUT/$name.log" | sed 's/^/    /'
        failed=1
    fi
done

echo "screenshots and logs: $OUT"
exit $failed
