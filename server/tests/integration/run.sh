#!/bin/bash
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export GUI_REPO=$(cd "$HERE/../../.." && pwd)
: "${CONCERT_LAUNCHER_REPO:?Set CONCERT_LAUNCHER_REPO to the concert_launcher checkout to test}"
export CONCERT_TEST_IMAGE=gui-launcher-concert-base
export GUI_TEST_STATE=$(mktemp -d /tmp/gui-launcher-test.XXXXXX)
COMPOSE=(docker compose -p gui-launcher-test
    -f "$CONCERT_LAUNCHER_REPO/tests/integration/docker-compose.yml"
    -f "$HERE/compose.yml")
cleanup() {
    "${COMPOSE[@]}" down --volumes --remove-orphans >/dev/null 2>&1 || true
    rm -rf "$GUI_TEST_STATE"
}
trap cleanup EXIT
ssh-keygen -q -t ed25519 -N '' -f "$GUI_TEST_STATE/id_ed25519"
chmod 600 "$GUI_TEST_STATE/id_ed25519"
docker build -t "$CONCERT_TEST_IMAGE" -f "$CONCERT_LAUNCHER_REPO/tests/integration/runner/Dockerfile" "$CONCERT_LAUNCHER_REPO"
"${COMPOSE[@]}" build
"${COMPOSE[@]}" run --rm runner "$@"
