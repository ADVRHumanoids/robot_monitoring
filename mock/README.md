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
   ├─ logger                    └─ planner
   └─ teleop (stopped)
        └────────── ROS 2 DDS ─────────┘
```

`teleop` and `planner` share the `base_motion` resource, so only one of them
can run at a time. `planner` runs from the start, so `teleop` starts out
blocked.

## Start and verify

Requirements: Docker Engine, Docker Compose v2 with additional build contexts,
and a checkout of the current `concert_launcher` alongside the workspace. The
host needs no ROS, Python packages, SSH configuration, Node.js, or robot assets.
The first build downloads Ubuntu/ROS and Python dependencies. Compose also pulls
the MediaMTX image with FFmpeg for the mock camera.

From this repository:

```bash
# Optional when the sibling checkout is not found:
export CONCERT_LAUNCHER_REPO=/path/to/concert_launcher
mock/mockctl up
mock/mockctl verify
mock/mockctl verify-outage  # disconnect and reconnect both machines in turn
```

Open <http://127.0.0.1:18080/monitor/>. It is the existing read-only web monitor;
use the commands below or the HTTP API to change the simulated system.
`up` leaves the environment running and waits for healthy joint telemetry.
`verify` exercises two remote hosts, running processes, stdout and status streams,
robot metadata, joint trajectory commands, plugin start/stop, filter and motor
controls, parameter write/read, diagnostics fault injection/recovery, protobuf
WebSockets, process stop/start, and the bundled monitor HTML. It leaves the core
processes running and the last joint at approximately 0.6 rad.

Configuration overrides are environment variables (use the same values for all
commands, or invoke Compose directly with your own env file):

```bash
MOCK_PORT=18081 MOCK_ROS_DOMAIN_ID=78 mock/mockctl up
MOCK_NUM_JOINTS=12 mock/mockctl up
```

Set `MOCK_NUM_JOINTS` to a positive integer. The default is six. Run `up` again
to apply a new count to the robot and GUI server. The smoke check reads the
running lab's configuration.

The default project is `xbot2-mock`. The private bridge network uses ROS domain
77. The GUI's TCP/UDP port and both camera ports bind to 127.0.0.1 by default.
The production command API is unauthenticated. Keep the GUI binding local for testing.
The robot and perception containers need `NET_ADMIN` to toggle their own
network interfaces. Set `COMPOSE_PROJECT_NAME`, `MOCK_IMAGE`, `MOCK_PORT`,
`MOCK_ROS_DOMAIN_ID`, `MOCK_RTSP_PORT`, and `MOCK_CAMERA_API_PORT` to run a second
lab alongside the first.

## Mock camera in Joy

`mock/mockctl up` starts a moving 720p H.264 test pattern at
`rtsp://127.0.0.1:8554/mock-camera`. MediaMTX lists the stream at
`http://127.0.0.1:9997/v3/paths/list`.

In the desktop GUI, open **Joy**, expand the task card, and use **localhost**
under **Video sources**. Click **Refresh**, select `mock-camera`, and turn on
**Video**. With the 3D view open, the feed appears as an overlay at the bottom.
Joy's stream selector uses RTSP port 8554 and accepts a custom discovery port
as `host:port`.

```bash
curl -fsS http://127.0.0.1:9997/v3/paths/list
ffplay -rtsp_transport tcp rtsp://127.0.0.1:8554/mock-camera
```

## Operate and inject failures

```bash
mock/mockctl status
mock/mockctl process logger stop
mock/mockctl process logger start
mock/mockctl process self_check start  # finite process, exits successfully
mock/mockctl process teleop start      # refused while planner holds base_motion
mock/mockctl process planner stop      # frees base_motion: teleop can start
mock/mockctl fault on                 # robot fault; freezes simulated movement
mock/mockctl fault off
mock/mockctl fault on --perception    # perception diagnostic error
mock/mockctl fault off --perception
mock/mockctl outage robot             # take the robot network interface down
mock/mockctl recover robot            # bring the interface back up
mock/mockctl verify-outage perception # run the automatic check on one machine
mock/mockctl seed                     # start any missing demo processes
mock/mockctl logs --tail=100 gui
mock/mockctl ps
mock/mockctl down                     # remove containers, retain keys/cache
mock/mockctl reset                    # also remove this lab's keys/cache volumes
```

During an outage, the chosen machine's SSH and ROS 2 DDS traffic stops while its
tmux processes keep running. The Process page shows the disconnected machine's
processes as unknown. Robot health becomes unavailable after three seconds
without fresh joint samples. Perception outages leave robot health available.
`verify-outage` checks the other machine's status during the outage, then
confirms that the original tmux processes, stdout and ROS telemetry are
available after reconnecting.

Changing `MOCK_PORT` or the ROS domain requires `up` again. Restarting a remote
host removes its tmux processes. Run `seed` to start them again. If a remote
container was recreated, restart `gui` through Compose to refresh the SSH host
keys and start the default process graph.

## ROS 2 contract

`interfaces/xbot_msgs` contains a wire-compatible subset copied from the adjacent
workspace's `xbot_msgs/msg` and `srv` definitions, compiled with ROSIDL inside the
image. It has no physical XBot dependency. Update these definitions together with
the real package if the production contract changes. Do not source this mock
overlay in a real robot workspace.

The robot publishes:

- `/xbotcore/robot_description`: transient-local URDF, configurable revolute joints with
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
The lab covers the core HTTP, UDP and WebSocket APIs used by the bundled
monitor and the separately distributed Qt client. The mock robot uses
synthetic telemetry and a simple position model.

ROS and GUI code/configuration is copied into the mock image. Re-run `up` after
source edits. The camera configuration is mounted read-only. Keys and launcher
cache are in dedicated Compose volumes. Process output and helper files live
inside the disposable remote machines under `/home/mock/runtime`.
