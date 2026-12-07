"""Behavior-tree navigation for the MBot: replans on new obstacles and bad maps, recovers when stuck.

A background thread ticks this tree about twice a second (the robot I/O is injected, so tests run it on a
simulated robot):

    Fallback
    |- at_goal                          success when within goal_tol of the goal
    |- Sequence
    |  |- Fallback(plan_ok, replan)     plan_ok: the path is still clear on the freshly fetched SLAM_MAP;
    |  |                                replan: cost-map A* at the robot radius, then 75 % and 50 % of it
    |  |- progressing                   the robot moved >= stuck_move in the last stuck_s seconds
    |  `- follow                        send ONE waypoint `lookahead` m ahead on the path (the real controller
    |                                   follows a single waypoint reliably, and ignores multi-waypoint routes)
    `- recover                          stop, back up a little, mark the cell ahead as blocked, force a replan

There is no lidar channel on the bridge, so "new obstacle" means a change in SLAM_MAP, which SLAM keeps
updating; a wall the map never shows is found when the robot stops moving, and is then added to the map by hand.

Services: /mbot/nav_start {host, port, goal, radius?, decay?, lookahead?, backup_m?}, /mbot/nav_status {},
/mbot/nav_stop {}. Only A* is used for planning; shortcut: no RRT-Connect fallback yet, add one as a further
branch under Fallback(plan_ok, replan) once Motion-Planning's rrt.py exists.
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from typing import Any, Callable

import mbot_bridge
from mbot_bridge import BridgeError, cost_distance, inflate, plan_with_costs
from registry import Registry

SUCCESS, FAILURE, RUNNING = "success", "failure", "running"
BLOCKED = 100


def sequence(*kids: Callable[[], str]) -> Callable[[], str]:
    def tick() -> str:
        for kid in kids:
            result = kid()
            if result != SUCCESS:
                return result
        return SUCCESS
    return tick


def fallback(*kids: Callable[[], str]) -> Callable[[], str]:
    def tick() -> str:
        for kid in kids:
            result = kid()
            if result != FAILURE:
                return result
        return FAILURE
    return tick


class BridgeIo:
    """The real robot, over the MBot Bridge."""

    def __init__(self, host: str, port: int) -> None:
        self.host, self.port = host, port

    def get_pose(self) -> dict:
        return mbot_bridge.get_pose(self.host, self.port)

    def get_raw_grid(self) -> dict:
        return mbot_bridge.get_map(self.host, self.port, 0.0)  # unpadded: 0 free, -1 unknown, 100 occupied

    def send_waypoint(self, x: float, y: float, theta: float) -> None:
        mbot_bridge.send_path(self.host, self.port, [{"x": x, "y": y, "theta": theta}])

    def stop(self) -> None:
        mbot_bridge.stop(self.host, self.port)

    def back_up(self, meters: float) -> None:
        # UNVERIFIED on the real robot: whether a velocity command overrides the controller's path.
        speed = 0.10
        for _ in range(int(meters / speed * 10)):
            mbot_bridge.publish(self.host, self.port, "MBOT_VEL_CMD", "twist2D_t", {"vx": -speed, "vy": 0, "wz": 0})
            time.sleep(0.1)
        self.stop()


class Navigator:
    def __init__(self, io: Any, goal: tuple[float, float], radius: float = 0.15, decay: float = 0.30,
                 lookahead: float = 0.5, goal_tol: float = 0.10, backup_m: float = 0.10, map_every: float = 2.0,
                 stuck_s: float = 6.0, stuck_move: float = 0.05, max_recoveries: int = 3, max_noplan: int = 3,
                 timeout_s: float = 300.0, period: float = 0.5, resend_s: float = 2.0, block_r: float = 0.20,
                 clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep) -> None:
        self.io, self.goal, self.radius, self.decay = io, goal, radius, decay
        self.lookahead, self.goal_tol, self.backup_m, self.map_every = lookahead, goal_tol, backup_m, map_every
        self.stuck_s, self.stuck_move, self.max_recoveries, self.max_noplan = stuck_s, stuck_move, max_recoveries, max_noplan
        self.timeout_s, self.period, self.resend_s, self.block_r = timeout_s, period, resend_s, block_r
        self.clock, self.sleep = clock, sleep
        self.lock, self._stop = threading.RLock(), threading.Event()
        self.state, self.message = "running", ""
        self.pose: dict | None = None
        self.raw: dict | None = None
        self.map_t = -math.inf
        self._padded: dict[tuple[float, float], dict] = {}
        self.path: list[tuple[float, float]] | None = None
        self.path_radius = radius
        self.pi = 0
        self.carrot: tuple[float, float] | None = None
        self.sent: tuple[float, float, float] | None = None  # x, y, time
        self.blocked: list[tuple[float, float]] = []
        self.history: deque = deque()
        self.follow_since: float | None = None  # when the current stretch of driving began
        self.checked_map = -math.inf
        self.plan_failed_map = -math.inf
        self.recoveries = self.replans = self.noplan = 0
        self.events: list[str] = []
        self.tree: dict[str, str] = {}
        self.t0 = clock()
        self._snapshot()
        node = self._node
        self.root = fallback(
            node("at_goal", self.at_goal),
            sequence(fallback(node("plan_ok", self.plan_ok), node("replan", self.replan)),
                     node("progressing", self.progressing), node("follow", self.follow)),
            node("recover", self.recover))

    # -- helpers ----------------------------------------------------------------------------------------

    def _node(self, name: str, fn: Callable[[], str]) -> Callable[[], str]:
        def run() -> str:
            self.tree[name] = result = fn()
            return result
        return run

    def log(self, text: str) -> None:
        self.events.append(f"{self.clock() - self.t0:6.1f}s  {text}")
        del self.events[:-60]

    def _finish(self, state: str, message: str) -> None:
        self.state, self.message = state, message
        self.log(f"{state}: {message}")

    def padded(self, radius: float) -> dict:
        """The latest map with hand-marked blocked disks and `radius` padding (cached per map fetch)."""
        key = (self.map_t, radius)
        if key not in self._padded:
            self._padded = {key: self._build(radius)}
        return self._padded[key]

    def _build(self, radius: float) -> dict:
        info = self.raw["info"]
        w, h, res = info["width"], info["height"], info["resolution"]
        ox, oy = info["origin"]["position"]["x"], info["origin"]["position"]["y"]
        data = list(self.raw["data"])
        reach = math.ceil(self.block_r / res)
        for bx, by in self.blocked:
            cx, cy = math.floor((bx - ox) / res), math.floor((by - oy) / res)
            for dy in range(-reach, reach + 1):
                for dx in range(-reach, reach + 1):
                    x, y = cx + dx, cy + dy
                    if dx * dx + dy * dy <= (self.block_r / res) ** 2 and 0 <= x < w and 0 <= y < h:
                        data[y * w + x] = BLOCKED
        around = (self.pose["x"], self.pose["y"]) if self.pose else None
        return dict(self.raw, data=inflate(data, w, h, res, radius, around, (ox, oy)))

    def _free(self, grid: dict, p: tuple[float, float]) -> bool:
        info = grid["info"]
        res, w = info["resolution"], info["width"]
        x = math.floor((p[0] - info["origin"]["position"]["x"]) / res)
        y = math.floor((p[1] - info["origin"]["position"]["y"]) / res)
        return 0 <= x < w and 0 <= y < info["height"] and grid["data"][y * w + x] == 0

    # -- the tree's leaves --------------------------------------------------------------------------------

    def at_goal(self) -> str:
        if math.dist((self.pose["x"], self.pose["y"]), self.goal) < self.goal_tol:
            self._finish("succeeded", "reached the goal")
            return SUCCESS
        return FAILURE

    def plan_ok(self) -> str:
        if self.path is None:
            return FAILURE
        if self.checked_map != self.map_t:  # the map was refreshed: is the rest of the path still clear?
            self.checked_map = self.map_t
            grid = self.padded(self.path_radius)
            blocked = next((p for p in self.path[self.pi:] if not self._free(grid, p)), None)
            if blocked is not None:
                self.log(f"path blocked at ({blocked[0]:.2f}, {blocked[1]:.2f}) on the new map")
                self.path = None
                return FAILURE
        return SUCCESS

    def replan(self) -> str:
        if self.plan_failed_map == self.map_t:  # nothing new to plan on yet
            return FAILURE
        start = (self.pose["x"], self.pose["y"])
        for r in (self.radius, self.radius * 0.75, self.radius * 0.5):
            grid = self.padded(r)
            try:
                dist, depth = cost_distance(grid, self.decay)
                self.path = plan_with_costs(grid, start, self.goal, dist, depth)
            except BridgeError:
                continue
            self.path_radius, self.pi, self.replans, self.noplan = r, 0, self.replans + 1, 0
            self.sent = None
            self.log(f"plan {self.replans}: {len(self.path)} cells at radius {r:.2f} m")
            return SUCCESS
        self.plan_failed_map = self.map_t
        self.noplan += 1
        self.log(f"no path on this map ({self.noplan}/{self.max_noplan})")
        return FAILURE

    def progressing(self) -> str:
        now = self.clock()
        if self.follow_since is None:
            self.follow_since = now
        if now - self.follow_since < self.stuck_s:  # too soon to say
            return SUCCESS
        moved = max(math.dist((x, y), (self.pose["x"], self.pose["y"])) for t, x, y in self.history if now - t <= self.stuck_s)
        if moved >= self.stuck_move:
            return SUCCESS
        self.log(f"stuck: moved {moved:.2f} m in {self.stuck_s:.0f} s")
        return FAILURE

    def follow(self) -> str:
        px, py = self.pose["x"], self.pose["y"]
        window = range(self.pi, min(len(self.path), self.pi + 40))
        self.pi = min(window, key=lambda i: math.dist(self.path[i], (px, py)))
        carrot, left = self.path[-1], self.lookahead  # past the end of the path: the goal itself
        for a, b in zip(self.path[self.pi:], self.path[self.pi + 1:]):
            seg = math.dist(a, b)
            if seg >= left:
                carrot = (a[0] + (b[0] - a[0]) * left / seg, a[1] + (b[1] - a[1]) * left / seg)
                break
            left -= seg
        if math.dist(carrot, self.path[-1]) < 0.1:
            carrot = self.goal
        self.carrot, now = carrot, self.clock()
        if self.sent is None or math.dist(carrot, self.sent[:2]) >= 0.15 or now - self.sent[2] >= self.resend_s:
            self.io.send_waypoint(carrot[0], carrot[1], math.atan2(carrot[1] - py, carrot[0] - px))
            self.sent = (carrot[0], carrot[1], now)
        return RUNNING

    def recover(self) -> str:
        self.io.stop()
        if self.path is None:  # no plan: wait for a newer map, give up after max_noplan tries
            if self.noplan >= self.max_noplan:
                self._finish("failed", "no path to the goal on the current map")
            return RUNNING
        self.recoveries += 1
        if self.recoveries > self.max_recoveries:
            self._finish("failed", f"still stuck after {self.max_recoveries} recoveries, giving up")
            return FAILURE
        px, py = self.pose["x"], self.pose["y"]
        ahead = self.carrot or self.goal  # the robot was heading for the carrot: something unseen is on the way
        d = max(math.dist(ahead, (px, py)), 1e-6)
        mark = (px + (ahead[0] - px) / d * 0.35, py + (ahead[1] - py) / d * 0.35)  # clear of the robot's own cell
        self.blocked.append(mark)
        self.log(f"recovery {self.recoveries}: marked ({mark[0]:.2f}, {mark[1]:.2f}) blocked, backing up {self.backup_m:.2f} m")
        if self.backup_m > 0:
            self.io.back_up(self.backup_m)
        self.path, self.map_t, self.plan_failed_map = None, -math.inf, -math.inf  # fetch a fresh map, replan
        self.follow_since = None
        self.history.clear()
        return RUNNING

    # -- running ------------------------------------------------------------------------------------------

    def tick(self) -> None:
        pose = self.io.get_pose()  # robot I/O first, outside the lock (each call can block for seconds)
        now = self.clock()
        raw = self.io.get_raw_grid() if self.raw is None or now - self.map_t >= self.map_every else None
        with self.lock:
            self.pose = pose
            if raw is not None:
                self.raw, self.map_t = raw, now
            self.history.append((now, self.pose["x"], self.pose["y"]))
            while self.history and now - self.history[0][0] > self.stuck_s * 2:
                self.history.popleft()
            self.root()  # shortcut: leaves still send waypoints / stop / back up under the lock; status() reads a snapshot, so that cannot freeze it
            self._snapshot()

    def request_stop(self) -> None:
        self._stop.set()

    def run(self) -> None:
        fails = 0
        while self.state == "running" and not self._stop.is_set():
            try:
                self.tick()
                fails = 0
            except BridgeError as exc:
                fails += 1
                with self.lock:
                    self.log(f"bridge error: {exc}")
                    if fails >= 3:
                        self._finish("failed", "lost contact with the robot")
            except Exception as exc:  # a bug must not leave the robot driving with state "running"
                with self.lock:
                    self.log(f"internal error: {exc!r}")
                    self._finish("failed", f"internal error: {exc!r}")
            with self.lock:
                if self.state == "running" and self.clock() - self.t0 > self.timeout_s:
                    self._finish("failed", f"timed out after {self.timeout_s:.0f} s")
                self._snapshot()
            if self.state == "running":
                self.sleep(self.period)
        with self.lock:
            if self.state == "running":
                self._finish("stopped", "stopped by the operator")
            self._snapshot()
        try:
            self.io.stop()
        except Exception:  # best effort: the run is over either way
            pass

    def status(self) -> dict:
        return self._snap  # never takes the lock: the tick thread swaps in a fresh dict

    def _snapshot(self) -> None:
        with self.lock:
            self._snap = {"state": self.state, "message": self.message, "pose": self.pose, "goal": list(self.goal),
                    "path": [list(p) for p in self.path or []], "carrot": self.carrot and list(self.carrot),
                    "blocked": [list(b) for b in self.blocked], "replans": self.replans,
                    "recoveries": self.recoveries, "tree": dict(self.tree), "events": list(self.events[-30:])}


def parse_port(value: Any) -> int:
    if isinstance(value, str) and value.isdigit():
        value = int(value)
    if not isinstance(value, int) or isinstance(value, bool) or not 1 <= value <= 65535:
        raise BridgeError("invalid port")
    return value


def register(registry: Registry) -> None:
    current: dict[str, Any] = {}

    def number(args: dict, key: str, default: float, lo: float, hi: float) -> float:
        try:
            value = float(args.get(key, default))
        except (TypeError, ValueError):
            raise BridgeError(f"invalid {key}") from None
        if not lo <= value <= hi:  # NaN fails this too
            raise BridgeError(f"invalid {key} ({lo} to {hi})")
        return value

    def start(args: dict) -> tuple[bool, dict, str]:
        try:
            nav = current.get("nav")
            if nav and nav.state == "running":
                raise BridgeError("already navigating: call /mbot/nav_stop first")
            host, port = args.get("host"), args.get("port", mbot_bridge.DEFAULT_PORT)
            if not isinstance(host, str) or not host.strip() or any(c in host for c in " /\\\r\n"):
                raise BridgeError("invalid host")
            port = parse_port(port)
            goal = mbot_bridge.parse_xy(args.get("goal"))
            if goal is None:
                raise BridgeError("malformed goal")
            nav = Navigator(BridgeIo(host.strip(), port), goal, radius=number(args, "radius", 0.15, 0.0, 2.0),
                            decay=number(args, "decay", 0.30, 0.0, 2.0), lookahead=number(args, "lookahead", 0.5, 0.2, 2.0),
                            backup_m=number(args, "backup_m", 0.10, 0.0, 0.5))
            nav.io.get_pose()  # fail now, not in the thread, if the bridge is down
        except BridgeError as exc:
            return False, {}, str(exc)
        current["nav"] = nav
        threading.Thread(target=nav.run, daemon=True).start()
        return True, {}, ""

    def status(_: Any) -> tuple[bool, dict, str]:
        nav = current.get("nav")
        return True, nav.status() if nav else {"state": "idle"}, ""

    def stop(_: Any) -> tuple[bool, dict, str]:
        if current.get("nav"):
            current["nav"].request_stop()
        return True, {}, ""

    registry.register_handler("/mbot/nav_start", start)
    registry.register_handler("/mbot/nav_status", status)
    registry.register_handler("/mbot/nav_stop", stop)
