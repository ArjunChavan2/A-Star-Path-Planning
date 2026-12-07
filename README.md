# Project 1 — A* Search

EECS 367 Project 1 in Python (stdlib only): a small ROS-like pub/sub system exposed through a
rosbridge-style TCP/JSON gateway on `127.0.0.1:9095`, a from-scratch binary min-heap served as
`/heapify` and `/heap_sort`, and an A* planner over a 2D occupancy grid served as `/plan_path`.
The spec is `spec/PROJECT1_ASTAR.md`; the wire protocol is `spec/ROSBRIDGE_PROTOCOL.md`.

## How it runs

```
make build   # python3 -m py_compile src/*.py (offline, noninteractive)
make run     # python3 src/main.py, foreground, listens on 127.0.0.1:9095; Ctrl-C / SIGTERM stops it cleanly
make map     # second terminal, while `make run` is up: publishes maps/student_map.json on /map, then exits
make test    # python3 tests/run_tests.py
make clean   # removes src/__pycache__ and tests/__pycache__
```

`make run` starts one process: `src/main.py` creates a single `Registry` and `MapStore`, registers
the in-process nodes below against the registry, starts the asyncio TCP gateway, and waits for
SIGINT/SIGTERM. Everything runs on one asyncio event loop; the internal nodes do not connect to
their own socket. Logs go to stderr so they stay off the protocol stream. If something else
already holds port 9095, `make run` exits with `address already in use`.

`make map` runs `tools/map_to_rosbridge.py`, an ordinary external client: it validates the JSON,
connects to 9095, advertises `/map`, publishes the map three times (best effort, since the
protocol has no advertise acknowledgement), unadvertises, and exits. It fails with a hint if
`maps/student_map.json` is missing.

Topics and services (newline-delimited JSON, one message per line, lines up to 4 MiB):

| Name | Kind | Provided by | Payload |
|---|---|---|---|
| `/map` | topic, subscribed | `map_node.py` | OccupancyGrid-like `{header, info, data}` |
| `/path` | topic, published | `plan_path_service.py` | `{header: {frame_id: "map"}, poses: [...]}` |
| `/heapify` | service | `heap_service.py` | `{values}` -> `{heap}` |
| `/heap_sort` | service | `heap_service.py` | `{numbers}` -> `{sorted}` (ascending) |
| `/plan_path` | service | `plan_path_service.py` | `{start, goal, tolerance}` -> `{plan: {header, poses}}` |

Data flow, `/map` publish to `/path` publish:

1. A client publishes on `/map`. `gateway.py` hands it to `registry.py`, which delivers it to every
   subscriber, including `map_node.py`'s in-process subscriber.
2. `map_node.py` checks the shape (positive int width/height, positive resolution, numeric origin,
   `len(data) == width * height`, int cells). A bad map is dropped silently; a good one replaces
   the current map in `map_store.py`. Nothing is persisted between runs.
3. A client calls `/plan_path` with start and goal `PoseStamped`s. `plan_path_service.py` extracts
   the x/y positions (failure `"malformed start/goal"`) and checks a map exists (`"no map"`).
4. `astar.py` converts world to cell with `floor((world - origin) / resolution)`, rejects
   out-of-bounds or blocked endpoints (a cell is free when `0 <= value < 50`), and runs 4-connected,
   unit-cost A* with a Manhattan heuristic, using `heap.MinHeap` as the open set. `tolerance` is
   accepted and ignored.
5. On success the cells become cell-center poses (`origin + (cell + 0.5) * resolution`). The plan
   is published on `/path`, then returned as `{"plan": {...}}` in the `service_response`. On failure
   the response has `result: false`, empty `values`, and status `"unreachable or invalid endpoint"`.

## Layout

- `src/main.py` — `make run` entry point; wires registry, map store, nodes, and gateway; handles signals.
- `src/gateway.py` — asyncio TCP server for the wire protocol; 5 s timeout on calls routed to TCP service providers.
- `src/registry.py` — in-process topic/service registry with per-connection cleanup; no networking.
- `src/heap.py` — from-scratch binary min-heap (`MinHeap`, `build_heap`, `heap_sort`, shared `glb_sift_down`); no `heapq`.
- `src/heap_service.py` — registers `/heapify` and `/heap_sort` on top of `heap.py`.
- `src/map_store.py` — stores the current grid; bounds, free/blocked, and world/cell conversions.
- `src/map_node.py` — subscribes to `/map`, validates, and feeds `map_store.py`.
- `src/astar.py` — A* over `map_store.py`, returning grid cells from start to goal.
- `src/mbot_bridge.py` — MBot Bridge websocket client (stdlib) and the `/mbot/*` services; see "Driving a real MBot".
- `src/plan_path_service.py` — registers `/plan_path`, converts cells to poses, publishes `/path`.
- `tools/map_to_rosbridge.py` — starter-kit client used by `make map` (`--host`, `--port` options).
- `tools/visualizer/` — local debugging UI, not graded (see below).
- `maps/student_map.json` — our 4x3 map published by `make map`.
- `tests/` — unit and wire-level tests; see Testing.
- `spec/` — project spec, protocol, module guides, submission rules.
- `agent-notes/`, `prompts/` — agent workflow scaffolding and its audit/test notes; not part of the runtime.

## Testing

```
make test                          # runs tests/run_tests.py: unittest discovery over tests/test_*.py
python3 tests/test_heap.py         # every tests/test_*.py also runs on its own
```

Tests that start a gateway serve it on a free OS port (`tests/client_helper.py` picks it, and each
such test sets `gateway.PORT` to it), never 9095. The autograder runs the tests while its own
`make run` holds 9095, so they must pass with that port taken. `make test` must run
`tests/run_tests.py`; the grader checks for it (`tests/README.md`, rule 1).

## Submitting

From the project root, list the entries by name. Never tar `.`: GNU tar adds a `.` member that the
grader rejects as unsafe.

```
tar czf submission.tar.gz \
  --exclude='__pycache__' --exclude='*.pyc' --exclude='.DS_Store' --exclude='gateway.log' \
  Makefile README.md .gitignore src tests tools/map_to_rosbridge.py maps \
  spec/PROJECT1_ASTAR.md spec/ROSBRIDGE_PROTOCOL.md
tar tzf submission.tar.gz | grep -qx Makefile && echo "Makefile at archive root: OK"
```

Full grader rules and the failures behind them: `spec/submission_layout.md`.

## Status

Complete. Scored 100% on the autograder (2026-10-27).

## Driving a real MBot (MBot Bridge)

The gateway can navigate a real MBot Omni through its MBot Bridge (websocket, JSON frames, default
`ws://<robot>:5005`). The bridge spec is `mbot_websocket_spec.md` in the course Drive folder (not copied into this repo). The
planner never touches LCM or ROS: it reads `SLAM_MAP` and `SLAM_POSE`, plans with the same A*, and
publishes the result as a `path2D_t` on `CONTROLLER_PATH`, which the robot's onboard controller follows.

Prerequisites: the MBot Bridge server is running on the robot, SLAM is running (otherwise the bridge
answers `No data on channel`), and this computer can reach the robot's bridge port.

```
./launch_mbot_docker.bash [ROBOT_HOST [BRIDGE_PORT]]   # e.g. ./launch_mbot_docker.bash 192.168.3.1 5005
```

The script runs `make build`, starts `make run` (gateway on 9095) in the background, warns if the
robot's port is unreachable, and runs the visualizer in the foreground. Ctrl-C stops both. Open
http://127.0.0.1:8800 and use the **MBot Bridge** panel:

1. Enter the robot's IP address or domain name and the bridge port, then **Connect**. This reads
   `SLAM_POSE` to prove the bridge answers, and shows the robot's pose (pin A).
2. **Load robot map** fetches `SLAM_MAP` and publishes it on `/map`. Free cells become free, occupied
   cells obstacles, and unknown cells are treated as obstacles, so the planner never routes through
   unseen space.
   Free cells within the **Robot radius** (meters, default 0.15 in the form) of an obstacle or unknown
   cell are padded, drawn pinkish, and also blocked, so the planned path keeps the robot's body clear
   of walls. Padding around the robot's current position is lifted so it can still plan when standing
   near a wall. Measure your robot's radius and set it; 0.15 m is a guess, not a spec value.
3. Switch Click mode to "Set goal (B)" and click a free cell.
4. **Navigate to goal (B)** does not turn the robot first. It fetches a fresh pose and map, then plans
   from the robot's actual position on a **cost map**: beyond the padding, cost fades out over **Cost map
   fade** meters (default 0.30), so the route keeps to the middle of free space instead of hugging the
   red edge. This search is the bridge's own (8-connected, cost-weighted); the graded `astar.py` and
   `/plan_path` stay unit-cost, and a fade of 0 uses them. The path is shortened to the waypoints where the route must turn
   (a shortcut must stay 10 cm outside the padding), and publishes it. The robot's own position is
   not sent as a waypoint (the controller dithers on a waypoint it already stands on); each waypoint's
   theta is its direction of travel. The heading arrow shows the robot's theta live.
   The default **Smooth single path** rounds the corners and puts a waypoint every 0.6 m along the planned
   path (field "Smooth path: waypoint every"), then sends it all at once with each waypoint's theta along the
   path; a rounded corner that would leave clear space is left sharp. The older **One waypoint at a time**
   mode (kept, selectable): it publishes the next
   waypoint only once the robot is within 15 cm of the current one (10 cm for the goal), because the
   real controller ignored a multi-waypoint route and drove straight through an obstacle. This needs the
   pose polling; "Full route in one path" sends everything at once. **Path tolerance** (default 0.10 m) sets how far the waypoints may stray from the planned path: smaller
   means more waypoints that hug the blue path, 0 means the fewest corners. A shortcut is never taken
   through the padding. Two switches help track down a robot that jitters while driving: untick **Poll robot pose while
   driving** (no traffic to the robot during the drive), or set **Waypoints sent** to "Goal only" (one
   waypoint, sent only when the straight line to the goal is clear of padded obstacles). The grid
   draws x to the right and y up with θ counter-clockwise from +x (right-handed), the map frame.
5. **Stop** publishes zero velocity on `MBOT_VEL_CMD`. Whether that cancels a path already in progress
   is unverified in the spec, so keep the robot's own stop at hand.

The same operations are plain services on the gateway (port 9095), so any client can use them:

| Service | Args | Result |
|---|---|---|
| `/mbot/connect` | `{host, port}` | `{pose}`; remembers the bridge for the calls below |
| `/mbot/get_pose` | `{}` | `{pose: {x, y, theta}}` |
| `/mbot/get_map` | `{radius?}` | `{map}`; also published on `/map`; `radius` = robot radius in meters (default 0) |
| `/mbot/navigate` | `{goal: {x, y}, radius?, decay?}` | `{plan, waypoints, pose, spacing}`; same `radius` padding; `decay` = cost fade in meters (default 0.30, 0 = plain A*) |
| `/mbot/send_waypoint` | `{x, y, theta?}` | `{}`; publishes a one-waypoint path (navigate with `send: false` only plans) |
| `/mbot/stop` | `{}` | `{}` |

Failures come back as `result: false` with the reason in `status` (cannot connect, bridge `error`
replies, not connected, no path). Robot calls block the gateway for up to 5 s each, which is fine for
one operator. Limits: the spec leaves open whether map cell coordinates are corners or centers; this
code uses centers (at most half a cell, 2.5 cm at 0.05 m/cell). The int8 cell convention (negative
free, 0 unknown, positive occupied) is the spec's "usual" one and has not been checked against a real
robot. `tests/test_mbot_bridge.py` covers the client against a fake bridge; nothing here has been run
on a real robot yet.

### Behavior-tree navigation (replans and recovers)

Pick **Behavior tree** under *Waypoints sent* and press Navigate. The runtime (`src/mbot_nav.py`) then drives the
robot itself and the page only shows what it reports: the current path, the one waypoint it is steering for
(about 0.5 m ahead), plans, recoveries and the last event. Each half-second it ticks this tree:

```
Fallback
|- at_goal                    within 0.10 m of the goal -> done
|- Sequence
|  |- Fallback(plan_ok, replan)   path still clear on the freshly fetched SLAM_MAP? else cost-map A*
|  |                              at the robot radius, then 75 % and 50 % of it
|  |- progressing                 moved >= 5 cm in the last 6 s
|  `- follow                      send one waypoint ahead on the path
`- recover                      stop, back up 10 cm, mark the cell ahead as blocked, fetch the map, replan
```

- **New obstacles:** the bridge has no lidar channel, so these are changes in `SLAM_MAP`, which is re-read every 2 s.
- **Walls the map never shows:** found when the robot stops moving; the spot ahead is blocked by hand and the route
  goes around it. After 3 recoveries, or 3 failed plans on fresh maps, it gives up and says why. Stop ends it at once.
- **Services:** `/mbot/nav_start {host, port, goal, radius?, decay?, lookahead?, backup_m?}`, `/mbot/nav_status`, `/mbot/nav_stop`.
- **Not verified on a robot:** whether the backing-up velocity command overrides the controller's path (set
  `backup_m` to 0 to skip it), and how the controller copes with a waypoint that moves every few seconds.
- **Tests:** `tests/test_mbot_nav.py` runs the tree on a simulated robot (clear map, a wall appearing on the map, a
  wall missing from the map, an unreachable goal, a robot that never moves, operator stop).

## Debugging tools

`tools/visualizer/` is a browser UI that talks to the real gateway (browsers cannot open raw TCP
sockets, so `server.py` bridges HTTP to `127.0.0.1:9095`). It does not reimplement anything.

```
make run                              # terminal 1
python3 tools/visualizer/server.py    # terminal 2, serves http://127.0.0.1:8800
```

Load `maps/student_map.json` or import your own `/map`-shaped JSON. Pick a click mode (toggle wall,
with click-drag painting; set start; set goal), click cells, then Plan Path. It publishes the map, calls `/plan_path`, draws
the returned path, and shows the raw request/response JSON in a wire log. It can also call
`/heapify` and `/heap_sort`. The "Restart gateway" button kills whatever process holds port 9095
(even one from another project) and starts a fresh `make run`, logging to
`tools/visualizer/gateway.log`.

## Where to read more

| File | What it is for |
|---|---|
| `spec/PROJECT1_ASTAR.md` | The assignment: required Make targets, services, map format, A* rules, grading |
| `spec/ROSBRIDGE_PROTOCOL.md` | The TCP/JSON wire protocol every client and the gateway speak |
| `spec/MAP_GUIDE.md` | How `map_store.py` and `map_node.py` receive, validate, and convert maps |
| `spec/HEAP_GUIDE.md` | How `heap.py` and `heap_service.py` work and who uses them |
| `spec/submission_layout.md` | Packaging `submission.tar.gz` and the grader's test rules |
| `agent-notes/AUDIT.md`, `agent-notes/TEST_RESULTS.md` | Audit and test report for map handling |
