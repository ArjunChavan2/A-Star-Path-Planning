"""Behavior-tree navigation on a simulated robot: no network, no sleeping (a fake clock drives the sim)."""
from __future__ import annotations

import math
import os
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from mbot_bridge import BridgeError  # noqa: E402
from mbot_nav import Navigator, parse_port, register  # noqa: E402
from registry import Registry  # noqa: E402

RES, N, ORIGIN = 0.05, 160, -2.0  # an 8 m x 8 m map centered on the start


def empty() -> list[int]:
    data = [0] * (N * N)
    for i in range(N):  # outer wall
        data[i] = data[(N - 1) * N + i] = data[i * N] = data[i * N + N - 1] = 100
    return data


def box(data: list[int], x0: float, x1: float, y0: float, y1: float) -> None:
    for y in range(int((y0 - ORIGIN) / RES), int((y1 - ORIGIN) / RES) + 1):
        for x in range(int((x0 - ORIGIN) / RES), int((x1 - ORIGIN) / RES) + 1):
            data[y * N + x] = 100


class Sim:
    """A robot driving at 0.2 m/s toward the last waypoint it was sent, stopped by the TRUE map."""

    def __init__(self, shown: list[int], true: list[int] | None = None, dead: bool = False) -> None:
        self.shown, self.true, self.dead = shown, true or shown, dead
        self.x = self.y = 0.0
        self.target: tuple[float, float] | None = None
        self.t = 0.0
        self.changes: list = []  # (time, fn(shown)) applied once the clock passes time
        self.backups = 0

    def get_pose(self) -> dict:
        return {"x": self.x, "y": self.y, "theta": 0.0}

    def get_raw_grid(self) -> dict:
        return {"info": {"resolution": RES, "width": N, "height": N,
                         "origin": {"position": {"x": ORIGIN, "y": ORIGIN, "z": 0.0}}}, "data": list(self.shown)}

    def send_waypoint(self, x: float, y: float, theta: float) -> None:
        self.target = (x, y)

    def stop(self) -> None:
        self.target = None

    def back_up(self, meters: float) -> None:
        self.backups += 1

    def advance(self, dt: float) -> None:
        self.t += dt
        for change in [c for c in self.changes if c[0] <= self.t]:
            self.changes.remove(change)
            change[1](self.shown)
        if self.target and not self.dead:
            d = math.dist(self.target, (self.x, self.y))
            step = min(0.2 * dt, d)
            nx, ny = (self.x + (self.target[0] - self.x) / d * step, self.y + (self.target[1] - self.y) / d * step) if d else (self.x, self.y)
            cell = (math.floor((ny - ORIGIN) / RES)) * N + math.floor((nx - ORIGIN) / RES)
            if self.true[cell] == 0:
                self.x, self.y = nx, ny


def run(sim: Sim, goal: tuple[float, float], **kw) -> Navigator:
    def sleep(dt: float) -> None:
        sim.advance(dt)
    nav = Navigator(sim, goal, clock=lambda: sim.t, sleep=sleep, stuck_s=3.0, timeout_s=200.0, **kw)
    nav.run()
    return nav


class NavTest(unittest.TestCase):
    def test_clear_map_reaches_goal(self):
        sim = Sim(empty())
        nav = run(sim, (2.5, 0.0))
        self.assertEqual(nav.state, "succeeded", nav.events[-5:])
        self.assertLess(math.dist((sim.x, sim.y), (2.5, 0.0)), 0.15)
        self.assertEqual(nav.replans, 1)

    def test_obstacle_appearing_on_the_map_triggers_a_replan(self):
        data = empty()
        sim = Sim(data)
        sim.changes.append((6.0, lambda d: box(d, 1.4, 1.6, -1.0, 1.0)))  # wall across the route after it started
        nav = run(sim, (2.5, 0.0))
        self.assertEqual(nav.state, "succeeded", nav.events[-8:])
        self.assertGreaterEqual(nav.replans, 2)
        self.assertTrue(any("blocked" in e for e in nav.events))

    def test_wall_missing_from_the_map_is_found_by_getting_stuck(self):
        true = empty()
        box(true, 1.4, 1.6, -0.15, 0.15)  # the map does not show this
        sim = Sim(empty(), true)
        nav = run(sim, (2.5, 0.0))
        self.assertEqual(nav.state, "succeeded", nav.events[-8:])
        self.assertGreaterEqual(nav.recoveries, 1)
        self.assertGreaterEqual(sim.backups, 1)

    def test_goal_inside_a_wall_fails_without_driving(self):
        data = empty()
        box(data, 1.9, 2.1, -0.2, 0.2)
        sim = Sim(data)
        nav = run(sim, (2.0, 0.0))
        self.assertEqual(nav.state, "failed")
        self.assertIn("no path", nav.message)
        self.assertEqual((sim.x, sim.y), (0.0, 0.0))

    def test_a_robot_that_never_moves_gives_up(self):
        sim = Sim(empty(), dead=True)
        nav = run(sim, (2.5, 0.0))
        self.assertEqual(nav.state, "failed")
        self.assertIn("stuck", nav.message)

    def test_operator_stop(self):
        sim = Sim(empty())
        nav = Navigator(sim, (2.5, 0.0), clock=lambda: sim.t, sleep=lambda dt: (sim.advance(dt), nav.request_stop()))
        nav.run()
        self.assertEqual(nav.state, "stopped")

    def test_unexpected_error_fails_the_run_and_stops_the_robot(self):
        class Broken(Sim):
            def get_raw_grid(self):
                raise ValueError("boom")
        sim = Broken(empty())
        stops = []
        sim.stop = lambda: stops.append(1)
        nav = run(sim, (2.5, 0.0))
        self.assertEqual(nav.state, "failed")
        self.assertIn("internal error", nav.message)
        self.assertTrue(stops)

    def test_status_does_not_wait_for_a_stalled_robot(self):
        release = threading.Event()
        sim = Sim(empty())
        sim.get_pose = lambda: (release.wait(5), {"x": 0.0, "y": 0.0, "theta": 0.0})[1]
        nav = Navigator(sim, (2.5, 0.0), clock=lambda: sim.t)
        worker = threading.Thread(target=nav.tick)
        worker.start()
        time.sleep(0.1)
        t = time.monotonic()
        self.assertEqual(nav.status()["state"], "running")
        self.assertLess(time.monotonic() - t, 0.5)
        release.set()
        worker.join()

    def test_parse_port(self):
        for bad in (True, 0, 70000, "abc", -5, 1.5):
            with self.assertRaises(BridgeError, msg=repr(bad)):
                parse_port(bad)
        self.assertEqual(parse_port(5005), 5005)
        self.assertEqual(parse_port("5005"), 5005)

    def test_nav_services_validate_without_touching_a_robot(self):
        reg = Registry()
        register(reg)
        self.assertEqual(reg.call_service_sync("/mbot/nav_status", {}), (True, {"state": "idle"}, ""))
        self.assertTrue(reg.call_service_sync("/mbot/nav_stop", {})[0])
        good = {"host": "127.0.0.1", "port": 5005, "goal": {"x": 1, "y": 0}}
        for bad in ({"host": "a b"}, {"host": ""}, {"port": 0}, {"port": "abc"}, {"goal": {"x": "n"}},
                    {"goal": None}, {"radius": 99}, {"radius": float("nan")}):
            ok, _, status = reg.call_service_sync("/mbot/nav_start", {**good, **bad})
            self.assertFalse(ok, bad)
            self.assertTrue(status, bad)


if __name__ == "__main__":
    unittest.main()
