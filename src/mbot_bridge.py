"""MBot Bridge client and the /mbot/* services built on it (stdlib only).

Speaks the MBot Bridge websocket protocol (JSON text frames on ws://<host>:<port>,
default port 5005) to a real MBot Omni: reads SLAM_MAP and SLAM_POSE, publishes a
path2D_t on CONTROLLER_PATH, and can publish a zero twist2D_t on MBOT_VEL_CMD.
Like the reference client, every call opens a fresh connection and closes it.

Services (all in-process, registered on the shared Registry):
    /mbot/connect    {host, port}  -> {pose}     remember the bridge, verify it answers
    /mbot/get_pose   {}            -> {pose}
    /mbot/get_map    {radius?}     -> {map}      also publishes it on /map
    /mbot/navigate   {goal: {x, y}, radius?, decay?, tol?, spacing?, goal_only?, send?} -> {plan, waypoints}  fresh pose+map, A*, send path starting from the robot's pose and heading
    (spacing = smooth path: round corners, then a waypoint every this many meters, default 0 = corners only; tol = how far waypoints may stray from the planned path, default 0.10, 0 = fewest waypoints; decay = meters over which cost fades outside the padding, default 0.30, 0 = plain A*; radius = robot radius in meters, default 0: obstacles and unknown space are padded by it)
    /mbot/send_waypoint {x, y, theta?} -> {}  publish a one-waypoint path (the page steps through a route with it)
    /mbot/stop       {}            -> {}         publish zero velocity (see README caveat)

shortcut: handlers block the event loop while talking to the robot (<= 5 s timeout
per socket operation); fine for one operator, move to run_in_executor for more.
"""
from __future__ import annotations

import base64
import heapq
import hashlib
import json
from collections import deque
import math
import os
import socket
import struct
from typing import Any

from registry import Registry

DEFAULT_PORT = 5005
TIMEOUT_S = 5.0
_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
_IDENTITY = {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}


class BridgeError(Exception):
    pass


class _WebSocket:
    """Just enough RFC 6455 for one JSON request/reply: handshake, masked text frames out."""

    def __init__(self, host: str, port: int) -> None:
        try:
            self._sock = socket.create_connection((host, port), timeout=TIMEOUT_S)
        except OSError as exc:
            raise BridgeError(f"cannot connect to {host}:{port}: {exc}") from exc
        self._sock.settimeout(TIMEOUT_S)
        self._buf = b""
        try:
            key = base64.b64encode(os.urandom(16)).decode()
            self._sock.sendall(
                f"GET / HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\n"
                f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n".encode()
            )
            head = self._read_until(b"\r\n\r\n").decode("latin-1")
            accept = base64.b64encode(hashlib.sha1((key + _WS_GUID).encode()).digest()).decode()
            if " 101 " not in head.split("\r\n")[0] or accept not in head:
                raise BridgeError(f"{host}:{port} is not a websocket server (bad handshake)")
        except (OSError, BridgeError) as exc:
            self._sock.close()
            raise exc if isinstance(exc, BridgeError) else BridgeError(f"handshake failed: {exc}") from exc

    def close(self) -> None:
        self._sock.close()

    def _read_until(self, marker: bytes) -> bytes:
        while marker not in self._buf:
            chunk = self._sock.recv(65536)
            if not chunk:
                raise BridgeError("connection closed during handshake")
            self._buf += chunk
        head, _, self._buf = self._buf.partition(marker)
        return head

    def _read_exact(self, n: int) -> bytes:
        while len(self._buf) < n:
            chunk = self._sock.recv(65536)
            if not chunk:
                raise BridgeError("connection closed by robot")
            self._buf += chunk
        out, self._buf = self._buf[:n], self._buf[n:]
        return out

    def _send_frame(self, opcode: int, payload: bytes) -> None:
        n = len(payload)
        head = bytes([0x80 | opcode])
        if n < 126:
            head += bytes([0x80 | n])
        elif n < 65536:
            head += bytes([0x80 | 126]) + struct.pack(">H", n)
        else:
            head += bytes([0x80 | 127]) + struct.pack(">Q", n)
        mask = os.urandom(4)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self._sock.sendall(head + mask + masked)

    def send_json(self, obj: dict) -> None:
        self._send_frame(0x1, json.dumps(obj).encode())

    def recv_json(self) -> dict:
        text = b""
        while True:
            b0, b1 = self._read_exact(2)
            opcode, n = b0 & 0x0F, b1 & 0x7F
            if n == 126:
                n = struct.unpack(">H", self._read_exact(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", self._read_exact(8))[0]
            payload = self._read_exact(n)  # server frames are unmasked
            if opcode == 0x8:
                raise BridgeError("robot closed the connection")
            if opcode == 0x9:
                self._send_frame(0xA, payload)
            elif opcode in (0x1, 0x0):
                text += payload
                if b0 & 0x80:
                    try:
                        return json.loads(text.decode())
                    except ValueError as exc:
                        raise BridgeError(f"non-JSON reply from bridge: {exc}") from exc


def _request(host: str, port: int, channel: str, dtype: str) -> dict:
    ws = _WebSocket(host, port)
    try:
        ws.send_json({"type": "request", "channel": channel, "dtype": dtype, "as_bytes": False})
        try:
            reply = ws.recv_json()
        except OSError as exc:  # includes socket.timeout
            raise BridgeError(f"no reply on {channel}: {exc}") from exc
    finally:
        ws.close()
    if reply.get("type") == "error":
        raise BridgeError(f"{channel}: {reply.get('data')}")
    if reply.get("type") != "response" or not isinstance(reply.get("data"), dict):
        raise BridgeError(f"unexpected reply on {channel}: {str(reply)[:200]}")
    return reply["data"]


def publish(host: str, port: int, channel: str, dtype: str, data: dict) -> None:
    ws = _WebSocket(host, port)  # no ack exists for publish; a clean send is all we can know
    try:
        ws.send_json({"type": "publish", "channel": channel, "dtype": dtype, "data": data})
    except OSError as exc:
        raise BridgeError(f"publish on {channel} failed: {exc}") from exc
    finally:
        ws.close()


def get_pose(host: str, port: int) -> dict:
    d = _request(host, port, "SLAM_POSE", "pose2D_t")
    try:
        return {"x": float(d["x"]), "y": float(d["y"]), "theta": float(d["theta"])}
    except (KeyError, TypeError, ValueError) as exc:
        raise BridgeError(f"malformed SLAM_POSE: {d}") from exc


INFLATED = 99  # free cell the robot body would touch; blocked for planning (>= 50), drawn distinctly


def inflate(data: list[int], w: int, h: int, res: float, radius: float,
            around: tuple[float, float] | None = None, origin: tuple[float, float] = (0.0, 0.0)) -> list[int]:
    """Block every free cell within `radius` m of an obstacle or unknown cell (robot-radius padding).

    Only blocked cells that touch a free cell are stamped, so a mostly-unknown map stays cheap.
    Cells within `radius` of `around` (the robot's own pose, world x/y) keep their original state,
    or the robot standing near a wall could not plan at all.
    shortcut: round disc in 4-connected cell offsets, no distance transform; fine at 0.05 m/cell.
    """
    r = radius / res
    if r <= 0:
        return data
    reach = math.ceil(r)
    disc = [(dx, dy) for dy in range(-reach, reach + 1) for dx in range(-reach, reach + 1) if dx * dx + dy * dy <= r * r]
    out = list(data)
    for i, c in enumerate(data):
        if c == 0:
            continue
        x, y = i % w, i // w
        if not any(0 <= nx < w and 0 <= ny < h and data[ny * w + nx] == 0
                   for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1))):
            continue
        for dx, dy in disc:
            nx, ny = x + dx, y + dy
            if 0 <= nx < w and 0 <= ny < h and out[ny * w + nx] == 0:
                out[ny * w + nx] = INFLATED
    if around is not None:
        ax, ay = math.floor((around[0] - origin[0]) / res), math.floor((around[1] - origin[1]) / res)
        for dx, dy in disc:
            nx, ny = ax + dx, ay + dy
            if 0 <= nx < w and 0 <= ny < h and data[ny * w + nx] == 0:
                out[ny * w + nx] = 0
    return out


COST_WEIGHT = 8.0      # a step right at the edge of the padding costs 1 + 8*(close to 1) times a step in open space
COST_MARGIN_M = 0.10   # shortcuts between waypoints must stay at least this far outside the padding


def cost_distance(grid: dict, decay: float) -> tuple[list[int], int]:
    """Cells from the nearest blocked (padded, unknown or occupied) cell: 0 = blocked, 1..D free and
    near, D+1 = farther than `decay` meters. Returns (distances, D). 4-connected breadth-first search.
    shortcut: Manhattan distance in cells, slightly over-measures diagonally; fine at 0.05 m/cell."""
    info = grid["info"]
    w, h, res, data = info["width"], info["height"], info["resolution"], grid["data"]
    depth = max(1, math.ceil(decay / res))
    dist = [depth + 1] * (w * h)
    queue: deque[int] = deque()
    for i, c in enumerate(data):
        if c != 0:
            dist[i] = 0
            x, y = i % w, i // w
            if any(0 <= nx < w and 0 <= ny < h and data[ny * w + nx] == 0
                   for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1))):
                queue.append(i)
    while queue:
        i = queue.popleft()
        if dist[i] >= depth:
            continue
        x, y = i % w, i // w
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if 0 <= nx < w and 0 <= ny < h:
                j = ny * w + nx
                if data[j] == 0 and dist[j] > dist[i] + 1:
                    dist[j] = dist[i] + 1
                    queue.append(j)
    return dist, depth


def plan_with_costs(grid: dict, start: tuple[float, float], goal: tuple[float, float],
                    dist: list[int], depth: int) -> list[tuple[float, float]]:
    """A* on the padded grid, 8-connected, where each step costs its length times (1 + COST_WEIGHT * how
    close the cell is to blocked space): routes keep to the middle of free space instead of hugging the
    padding. Returns cell-center world points start -> goal; raises BridgeError if there is none."""
    info = grid["info"]
    w, h, res = info["width"], info["height"], info["resolution"]
    ox, oy = info["origin"]["position"]["x"], info["origin"]["position"]["y"]
    data = grid["data"]
    cell = lambda p: (math.floor((p[0] - ox) / res), math.floor((p[1] - oy) / res))
    (sx, sy), (gx, gy) = cell(start), cell(goal)
    for name, (cx, cy) in (("start", (sx, sy)), ("goal", (gx, gy))):
        if not (0 <= cx < w and 0 <= cy < h and data[cy * w + cx] == 0):
            raise BridgeError(f"no path sent: the {name} is in blocked or unknown space")

    def free(x: int, y: int) -> bool:
        return 0 <= x < w and 0 <= y < h and data[y * w + x] == 0

    def hcost(x: int, y: int) -> float:  # octile distance, never above the true cost
        dx, dy = abs(x - gx), abs(y - gy)
        return (dx + dy) + (math.sqrt(2) - 2) * min(dx, dy)

    best = {(sx, sy): 0.0}
    came: dict[tuple[int, int], tuple[int, int]] = {}
    heap = [(hcost(sx, sy), 0.0, sx, sy)]
    while heap:
        _, g, x, y = heapq.heappop(heap)
        if (x, y) == (gx, gy):
            out = [(x, y)]
            while out[-1] in came:
                out.append(came[out[-1]])
            return [(ox + (cx + 0.5) * res, oy + (cy + 0.5) * res) for cx, cy in reversed(out)]
        if g > best.get((x, y), math.inf):
            continue
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                nx, ny = x + dx, y + dy
                if (dx or dy) and free(nx, ny) and (not (dx and dy) or (free(x + dx, y) and free(x, y + dy))):
                    near = max(0, depth + 1 - dist[ny * w + nx]) / (depth + 1)
                    ng = g + math.hypot(dx, dy) * (1 + COST_WEIGHT * near)
                    if ng < best.get((nx, ny), math.inf):
                        best[(nx, ny)] = ng
                        came[(nx, ny)] = (x, y)
                        heapq.heappush(heap, (ng + hcost(nx, ny), ng, nx, ny))
    raise BridgeError("no path sent: unreachable or invalid endpoint")


def get_map(host: str, port: int, radius: float = 0.0, around: tuple[float, float] | None = None) -> dict:
    """Fetch SLAM_MAP as an OccupancyGrid-like dict in this project's /map format.

    MBot cells are int8: negative free, 0 unknown, positive occupied. Free -> 0, unknown -> -1
    (blocked: never plan through what the robot has not seen), occupied -> 100. With radius > 0,
    free cells within that many meters of a blocked cell become INFLATED (see inflate()).
    """
    d = _request(host, port, "SLAM_MAP", "occupancy_grid_t")
    try:
        w, h = int(d["width"]), int(d["height"])
        res, ox, oy = float(d["meters_per_cell"]), float(d["origin_x"]), float(d["origin_y"])
        raw = base64.b64decode(d["cells"])
    except (KeyError, TypeError, ValueError) as exc:
        raise BridgeError(f"malformed SLAM_MAP: {exc}") from exc
    if w <= 0 or h <= 0 or res <= 0 or len(raw) != w * h:
        raise BridgeError(f"inconsistent SLAM_MAP ({w}x{h}, {len(raw)} cells, {res} m/cell)")
    return {
        "header": {"frame_id": "map"},
        "info": {"resolution": res, "width": w, "height": h,
                 "origin": {"position": {"x": ox, "y": oy, "z": 0.0}, "orientation": _IDENTITY}},
        "data": inflate([0 if b >= 128 else (-1 if b == 0 else 100) for b in raw], w, h, res, radius,
                        around, (ox, oy)),
    }


def _line_clear(grid: dict, a: tuple[float, float], b: tuple[float, float]) -> bool:
    """True if the straight segment a->b stays on free cells of `grid` (padding already blocked).

    shortcut: samples every 1/5 cell instead of an exact supercover, but refuses to slip through a
    diagonal gap between two blocked cells; fine at robot scale, upgrade if paths clip corners.
    """
    info = grid["info"]
    res, ox, oy, w = info["resolution"], info["origin"]["position"]["x"], info["origin"]["position"]["y"], info["width"]
    data = grid["data"]

    def free(cx: int, cy: int) -> bool:
        return 0 <= cx < w and 0 <= cy < info["height"] and 0 <= data[cy * w + cx] < 50

    steps = max(1, math.ceil(math.dist(a, b) / res * 5))
    prev = None
    for i in range(steps + 1):
        t = i / steps
        cell = (math.floor((a[0] + (b[0] - a[0]) * t - ox) / res), math.floor((a[1] + (b[1] - a[1]) * t - oy) / res))
        if not free(*cell):
            return False
        if prev and prev != cell and cell[0] != prev[0] and cell[1] != prev[1]:
            if not (free(cell[0], prev[1]) and free(prev[0], cell[1])):
                return False
        prev = cell
    return True


def pull_string(pts: list[tuple[float, float]], grid: dict) -> list[tuple[float, float]]:
    """Keep a point only where the route must turn: jump to the farthest later point in clear line of sight.

    On the padded map a clear line keeps the robot's radius off every obstacle, so waypoints end up
    as far apart as the map allows (instead of one every cell at each staircase corner).
    """
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not _line_clear(grid, pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def simplify(pts: list[tuple[float, float]], grid: dict, tol: float) -> list[tuple[float, float]]:
    """Douglas-Peucker: drop points within `tol` meters of the straight line between kept ones, so the
    waypoints stay within `tol` of the planned path. A span is also split if its straight line is not
    clear on `grid`, so a shortcut never cuts through padding."""
    keep, stack = {0, len(pts) - 1}, [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        (ax, ay), (bx, by) = pts[i], pts[j]
        norm = math.dist(pts[i], pts[j]) or 1e-9
        far, k = max(((abs((bx - ax) * (ay - y) - (ax - x) * (by - ay)) / norm, n)
                      for n, (x, y) in enumerate(pts[i + 1:j], i + 1)))
        if far > tol or not _line_clear(grid, pts[i], pts[j]):
            keep.add(k)
            stack += [(i, k), (k, j)]
    return [pts[n] for n in sorted(keep)]


def smooth_resample(pts: list[tuple[float, float]], grid: dict | None, spacing: float) -> list[tuple[float, float]]:
    """Round the corners of the polyline (two Chaikin passes; skipped if that would leave clear space on
    `grid`) and resample it every `spacing` meters, ending exactly on the last point. The result is a
    smooth, evenly spaced path for the controller to follow in one go."""
    def clear(poly: list[tuple[float, float]]) -> bool:
        return grid is None or all(_line_clear(grid, a, b) for a, b in zip(poly, poly[1:]))

    poly = pts
    for _ in range(2):
        nxt = [poly[0]]
        for (ax, ay), (bx, by) in zip(poly, poly[1:]):
            nxt += [(0.75 * ax + 0.25 * bx, 0.75 * ay + 0.25 * by), (0.25 * ax + 0.75 * bx, 0.25 * ay + 0.75 * by)]
        nxt.append(poly[-1])
        poly = nxt
    if not clear(poly):
        poly = pts
    out, carry = [poly[0]], 0.0  # carry = distance walked since the last emitted point
    for a, b in zip(poly, poly[1:]):
        seg = math.dist(a, b)
        pos = spacing - carry
        while pos <= seg:
            t = pos / seg
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
            pos += spacing
        carry = seg - (pos - spacing)
    if math.dist(out[-1], poly[-1]) < spacing / 2 and len(out) > 1:
        out.pop()  # no tiny last hop: the goal replaces the previous point
    out.append(poly[-1])
    return out


def poses_to_waypoints(poses: list[dict], grid: dict | None = None, start: dict | None = None,
                       tol: float = 0.0, spacing: float = 0.0) -> list[dict]:
    """Planner poses -> path2D_t waypoints: line-of-sight pulled when `grid` is given, collinear points
    dropped (`tol` > 0: waypoints stay within tol meters of the planned path; 0: fewest corners).
    `start` is the robot's real pose: it replaces the first (cell-center) point, so bearings
    are measured from where the robot really is, but that point is NOT sent: a waypoint at the robot's
    own position made the real controller dither (a one-waypoint path to the goal drives fine). Each
    waypoint's theta is the direction of travel along its segment (the last repeats the previous)."""
    pts = [(p["pose"]["position"]["x"], p["pose"]["position"]["y"]) for p in poses]
    if grid is not None:
        pts = simplify(pts, grid, tol) if tol > 0 else pull_string(pts, grid)
    keep = [pts[0]]
    for prev, cur, nxt in zip(pts, pts[1:], pts[2:]):
        if abs((cur[0] - prev[0]) * (nxt[1] - cur[1]) - (cur[1] - prev[1]) * (nxt[0] - cur[0])) > 1e-9:
            keep.append(cur)
    if len(pts) > 1:
        keep.append(pts[-1])
    if start is not None:
        keep[0] = (start["x"], start["y"])
    if spacing > 0 and len(keep) > 1:
        keep = smooth_resample(keep, grid, spacing)
    thetas = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(keep, keep[1:])] or [0.0]
    thetas.append(thetas[-1])
    out = [{"x": x, "y": y, "theta": t} for (x, y), t in zip(keep, thetas)]
    return out[1:] if start is not None and len(out) > 1 else out


def send_path(host: str, port: int, waypoints: list[dict]) -> None:
    publish(host, port, "CONTROLLER_PATH", "path2D_t", {"path_length": len(waypoints), "path": waypoints})


def stop(host: str, port: int) -> None:
    publish(host, port, "MBOT_VEL_CMD", "twist2D_t", {"vx": 0, "vy": 0, "wz": 0})


def parse_xy(value: Any) -> tuple[float, float] | None:
    try:
        x, y = float(value["x"]), float(value["y"])
    except (KeyError, TypeError, ValueError):
        return None
    return (x, y) if math.isfinite(x) and math.isfinite(y) else None


def _pose_stamped(x: float, y: float) -> dict:
    return {"header": {"frame_id": "map"},
            "pose": {"position": {"x": x, "y": y, "z": 0.0}, "orientation": _IDENTITY}}


def register(registry: Registry) -> None:
    target: dict[str, Any] = {}  # {"host", "port"} once /mbot/connect succeeded

    def guarded(fn):
        def handler(args: Any) -> tuple[bool, dict, str]:
            try:
                return True, fn(args or {}), ""
            except BridgeError as exc:
                return False, {}, str(exc)
        return handler

    def connect(args: dict) -> dict:
        host, port = args.get("host"), args.get("port", DEFAULT_PORT)
        if not isinstance(host, str) or not host.strip() or any(c in host for c in " /\\\r\n"):
            raise BridgeError("invalid host")
        if isinstance(port, str) and port.strip().isdigit():
            port = int(port)
        if not isinstance(port, int) or isinstance(port, bool) or not 1 <= port <= 65535:
            raise BridgeError("invalid port")
        pose = get_pose(host.strip(), port)  # proves the bridge is up and SLAM is publishing
        target.update(host=host.strip(), port=port)
        return {"pose": pose}

    def need_target() -> tuple[str, int]:
        if not target:
            raise BridgeError("not connected: call /mbot/connect first")
        return target["host"], target["port"]

    def radius_of(args: dict) -> float:
        try:
            radius = float(args.get("radius", 0.0))
        except (TypeError, ValueError):
            raise BridgeError("invalid radius") from None
        if not 0.0 <= radius <= 2.0:  # NaN fails this too
            raise BridgeError("invalid radius (meters, 0 to 2)")
        return radius

    def fetch_map(args: dict) -> dict:
        grid = get_map(*need_target(), radius_of(args))
        registry.publish("/map", grid)  # map_node stores it for /plan_path
        return {"map": grid}

    def navigate(args: dict) -> dict:
        goal = parse_xy(args.get("goal"))
        if goal is None:
            raise BridgeError("malformed goal")
        radius = radius_of(args)
        host, port = need_target()
        pose = get_pose(host, port)
        grid = get_map(host, port, radius, (pose["x"], pose["y"]))
        registry.publish("/map", grid)
        try:
            decay = float(args.get("decay", 0.30))
        except (TypeError, ValueError):
            raise BridgeError("invalid decay") from None
        if not 0.0 <= decay <= 2.0:
            raise BridgeError("invalid decay (meters, 0 to 2; 0 = plain unit-cost A*)")
        clear = grid
        if decay > 0:  # cost map: plan away from obstacles, and only cut corners that keep COST_MARGIN_M clear
            dist, depth = cost_distance(grid, decay)
            pts = plan_with_costs(grid, (pose["x"], pose["y"]), goal, dist, depth)
            plan = {"header": {"frame_id": "map"}, "poses": [_pose_stamped(x, y) for x, y in pts]}
            registry.publish("/path", plan)
            values = {"plan": plan}
            margin = math.ceil(COST_MARGIN_M / grid["info"]["resolution"])
            clear = dict(grid, data=[INFLATED if (c == 0 and d <= margin) else c for c, d in zip(grid["data"], dist)])
        else:
            ok, values, status = registry.call_service_sync(
                "/plan_path", {"start": _pose_stamped(pose["x"], pose["y"]),
                               "goal": _pose_stamped(*goal), "tolerance": 0.0})
            if not ok:
                raise BridgeError(f"no path sent: {status}")
        try:
            tol = float(args.get("tol", 0.10))
        except (TypeError, ValueError):
            tol = -1.0
        if not 0.0 <= tol <= 2.0:
            raise BridgeError("invalid tol (meters, 0 to 2; 0 = fewest waypoints)")
        try:
            spacing = float(args.get("spacing", 0.0))
        except (TypeError, ValueError):
            spacing = -1.0
        if not 0.0 <= spacing <= 2.0:
            raise BridgeError("invalid spacing (meters, 0 to 2; 0 = corners only)")
        waypoints = poses_to_waypoints(values["plan"]["poses"], clear, pose, tol, spacing)
        if args.get("goal_only"):  # diagnostic: one waypoint, but only if the straight line is clear of padded obstacles
            if not _line_clear(grid, (pose["x"], pose["y"]), goal):
                raise BridgeError("no path sent: a straight line to the goal is blocked; send the full route instead")
            waypoints = [{"x": goal[0], "y": goal[1], "theta": math.atan2(goal[1] - pose["y"], goal[0] - pose["x"])}]
        if args.get("send", True):  # False: the page sends the waypoints one at a time (/mbot/send_waypoint)
            send_path(host, port, waypoints)
        gaps = [math.dist((a["x"], a["y"]), (b["x"], b["y"])) for a, b in zip(waypoints, waypoints[1:])]
        spacing = {"min": min(gaps), "max": max(gaps), "mean": sum(gaps) / len(gaps)} if gaps else None
        return {"plan": values["plan"], "waypoints": waypoints, "pose": pose, "spacing": spacing}

    def send_waypoint(args: dict) -> dict:
        xy = parse_xy(args)
        try:
            theta = float(args.get("theta", 0.0))
        except (TypeError, ValueError):
            theta = math.nan
        if xy is None or not math.isfinite(theta):
            raise BridgeError("malformed waypoint")
        send_path(*need_target(), [{"x": xy[0], "y": xy[1], "theta": theta}])
        return {}

    registry.register_handler("/mbot/connect", guarded(connect))
    registry.register_handler("/mbot/send_waypoint", guarded(send_waypoint))
    registry.register_handler("/mbot/get_pose", guarded(lambda _: {"pose": get_pose(*need_target())}))
    registry.register_handler("/mbot/get_map", guarded(fetch_map))
    registry.register_handler("/mbot/navigate", guarded(navigate))
    registry.register_handler("/mbot/stop", guarded(lambda _: stop(*need_target()) or {}))
