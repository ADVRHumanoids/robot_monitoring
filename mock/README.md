# XBot2 GUI mock laboratory

A runnable development deployment of the actual Python GUI server, its bundled
Vue monitor, Concert Launcher, and real ROS 2 Jazzy interfaces. Hardware behavior
is simulated; HTTP, protobuf WebSockets, UDP, DDS, SSH, tmux, process status,
stdout, and dependency execution use their production implementations.

```text
Browser / native GUI
        | HTTP, WebSocket, UDP (localhost:18080)
   gui container — production server + ROS 2 handlers
        | SSH                         | SSH
   robot container              perception container
   mock@robot                   mock@perception
   ├─ robot (ROS 2 mock core)    ├─ sensors (ROS diagnostics)
   └─ logger                    └─ planner
        └────────── ROS 2 DDS ─────────┘
```

## Start and verify

Requirements: Docker Engine, Docker Compose v2 with additional build contexts,
and a checkout of the current `concert_launcher` alongside the workspace. The
host needs no ROS, Python packages, SSH configuration, Node.js, or robot assets.
The first build downloads Ubuntu/ROS and Python dependencies.

From this repository:

```bash
# Optional when the checkout is not automatically found:
export CONCERT_LAUNCHER_REPO=/home/alaurenzi/code/concert_launcher
mock/mockctl up
mock/mockctl verify
mock/mockctl verify-outage  # pause robot, check isolation, recover automatically
```

Open <http://127.0.0.1:18080/monitor/>. It is the existing read-only web monitor;
use the commands below or the HTTP API to change the simulated system.
`up` leaves the environment running and waits for healthy joint telemetry.
`verify` exercises two remote hosts, running processes, stdout and status streams,
robot metadata, joint trajectory commands, plugin start/stop, filter and motor
controls, parameter write/read, diagnostics fault injection/recovery, protobuf
WebSockets, process stop/start, and the bundled monitor HTML. It leaves the core
processes running and joint 1 at approximately 0.6 rad.

Configuration overrides are environment variables (use the same values for all
commands, or invoke Compose directly with your own env file):

```bash
MOCK_PORT=18081 MOCK_ROS_DOMAIN_ID=78 mock/mockctl up
```

The default project is `xbot2-mock`, the private bridge network uses ROS domain
77, and only the GUI's TCP/UDP port is published, bound to 127.0.0.1. SSH has no
host-published port. Change `MOCK_BIND` only if remote clients need access: the
production server's command API has no authentication. No host Docker socket,
host network, privileged mode, or robot device is mounted into containers.

## Operate and inject failures

```bash
mock/mockctl status
mock/mockctl process logger stop
mock/mockctl process logger start
mock/mockctl process self_check start  # finite process, exits successfully
mock/mockctl fault on                 # robot fault; freezes simulated movement
mock/mockctl fault off
mock/mockctl fault on --perception    # perception diagnostic error
mock/mockctl fault off --perception
mock/mockctl outage robot             # pause host: SSH and telemetry disappear
mock/mockctl recover robot            # unpause: SSH monitoring resumes
mock/mockctl seed                     # start any missing demo processes
mock/mockctl logs --tail=100 gui
mock/mockctl ps
mock/mockctl down                     # remove containers, retain keys/cache
mock/mockctl reset                    # also remove this lab's keys/cache volumes
```

Recover paused machines before teardown. Changing `MOCK_PORT` or ROS domain
requires `up` again. Restarting/recreating a remote host removes its tmux
processes; use `seed` afterward. A GUI restart starts the default process graph.
A transport outage uses pause/unpause, preserving processes so automatic SSH
reconnection can be observed. The GUI health check becomes unhealthy if robot
joint samples are more than three seconds old, then recovers on fresh data.

## ROS 2 contract

`interfaces/xbot_msgs` contains a wire-compatible subset copied from the adjacent
workspace's `xbot_msgs/msg` and `srv` definitions, compiled with ROSIDL inside the
image. It has no physical XBot dependency. Update these definitions together with
the real package if the production contract changes. Do not source this mock
overlay in a real robot workspace.

The robot publishes:

- `/xbotcore/robot_description`: transient-local URDF, six revolute joints with
  primitive geometry and limits, no external mesh paths.
- `/xbotcore/joint_states`: 50 Hz sensed/reference position, velocity, effort,
  impedance, motor/brake flags and temperatures; streamed by the GUI at 30 Hz.
- `/xbotcore/statistics`, `/xbotcore/joint_device_info`, `/xbotcore/fault`,
  temperatures, battery voltage and current.
- `/diagnostics_agg`: independent robot and perception diagnostics at 1 Hz.

It consumes `/xbotcore/command` and implements plugin discovery/switch/abort,
joint enable/filter profiles, motor/brake controls, tunable parameter discovery
and updates. `/mock/inject_fault` and `/mock/perception_fault` are `SetBool`
services. A fault freezes motion and prevents plugin starts until cleared.
Uncommanded joints animate; explicit position commands hold their final target.
The tunables `mock/amplitude` (0–2 rad) and `mock/frequency` (0–1 Hz) update that
animation. Parameters use a JSON object mapping names to numeric values:

```bash
curl -s -X POST http://127.0.0.1:18080/parameters/set_value \
  -H 'Content-Type: application/json' -d '{"mock/amplitude":0.4}'
curl -s -X PUT 'http://127.0.0.1:18080/joint_command/goto/joint_2?qref=0.5&time=1'
curl -s http://127.0.0.1:18080/mock/health
```

`gui.py` composes the production joint, joint-device, plugin, launcher,
parameter, diagnostics and server-statistics handlers with fail-fast startup.
It avoids optional ROS 1/hardware-only extensions (EtherCAT CLI, CartesIO,
Horizon, cameras/video, sonar/point clouds and speech). These are not simulated
by this laboratory. The native Qt client is not built into the image; its
supported core HTTP/UDP/WebSocket APIs are exposed. This is a software
integration environment, not a physics or control fidelity simulator.

All code/configuration is copied into the image. Re-run `up` after source edits;
there are no mutable source mounts. Keys and launcher cache are in dedicated
Compose volumes. Process output and helper files live inside the disposable
remote machines under `/home/mock/runtime`.
