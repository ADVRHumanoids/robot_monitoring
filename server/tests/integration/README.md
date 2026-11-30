# GUI launcher failure tests

This laboratory tests the actual GUI launcher HTTP routes, background tasks,
and protobuf WebSocket broadcasts against two OpenSSH/tmux hosts. It reuses
concert_launcher's TCP fault proxies. No ROS installation or physical remote
machine is required. Docker Engine, Compose v2 and ssh-keygen are required.

From the xbot2_gui_server repository:

```bash
CONCERT_LAUNCHER_REPO=/path/to/concert_launcher server/tests/integration/run.sh
```

Point at the hardened concert_launcher checkout, not an older installed copy.
The script builds both libraries from their local sources, creates ephemeral SSH
keys and a separate Compose project, and removes containers/volumes/keys on exit.
It publishes no host ports. Extra arguments replace the default pytest command.

The scenario runs with default paths, a shared YAML runtime directory, and a
GUI-configured directory with a process override. Custom directories live outside
`/tmp` and include spaces, quotes and literal dollar signs. It connects a real aiohttp test client to the server's HTTP and
WebSocket routes and requests the existing UDP-over-WebSocket status tunnel.
It verifies:

- both hosts report live Running status and emit process stdout;
- losing host A's SSH path produces unknown status without interrupting B;
- an HTTP stop request for A returns failure while A is unreachable;
- HTTP stop/start for B continues working during the outage;
- A's status and stdout resume without restarting the server or explicitly
  reconnecting the launcher;
- stop/start for A works again after reconnection;
- application cleanup terminates monitor/watch tasks and releases connections.

Fast regression tests additionally inject stalled sends, failed log delivery,
unexpected stream EOF, failed status polls, malformed/stale status, noisy
stdout, command event failures, overlapping unrelated commands, cancellation,
and cache-write failure:

```bash
PYTHONPATH=/path/to/concert_launcher/src python3 -m pytest \
  server/tests/test_launcher_resilience.py server/tests/test_ws_udp_tunnel.py -q
```

The full server test suite needs the normal ROS dependencies and local HTTP
socket permission. Docker-only tests are excluded from normal collection unless
the lab's `CONCERT_TEST_SSH_A` environment variable is present.

## Runtime behavior

Status workers poll each host independently and the broadcaster sends cached
status at its regular rate. Initial, failed, and stale status is unknown. Default
launcher configuration bounds are `status_timeout: 5`, `status_stale_after: 10`,
`send_timeout: 2`, and `command_timeout: 300` (seconds). Output watchers retry
with capped backoff, reset backoff after receiving data, and resume at the next
log line. Truncated logs reset the cursor when detected; tail follows filenames
across deletion/recreation. Stdout is best effort rather than durable delivery:
client send errors and output throttling can discard lines. Each process has an
independent bandwidth budget.

Status workers, output watchers and command graphs own separate SSH connections.
Overlapping dependency graphs serialize command mutations; unrelated graphs can
accept commands independently. Event delivery errors cannot abort operations.
WebSocket clients receive concurrently with bounded sends; failed/slow clients
are removed. Reconnected clients can subscribe again. No remote operation can
succeed while its target remains unreachable; callers receive failure and may
retry after recovery.

## Generated files configuration

Prefer the same launcher YAML for GUI and CLI:

```yaml
context:
  session: robot
  runtime_dir: /var/tmp/concert-runtime
```

Alternatively, for GUI-only/dynamic process definitions, set this in the server
configuration:

```yaml
launcher:
  runtime_dir: /var/tmp/concert-runtime
```

The GUI option sets its effective `context.runtime_dir`; a process-level
`runtime_dir` takes precedence. The library's shared `RuntimePaths` resolver is
used by command clients, status workers, stdout watchers and the GUI's log cursor
probe. It covers helpers, upload staging files, stdout and operation markers.
`/tmp` remains the default. Paths are absolute on each execution target and are
used literally. Stop processes before changing the setting; existing files are
not moved. GUI `cache_path` is persistent server metadata and remains separately
configurable.
