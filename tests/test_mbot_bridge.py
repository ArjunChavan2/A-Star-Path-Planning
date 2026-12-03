"""MBot Bridge client against a fake websocket bridge on a free port (never 9095, never 5005)."""
from __future__ import annotations

import base64
import hashlib
import json
import math
import os
import socket
import struct
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

import mbot_bridge  # noqa: E402
from map_node import register as register_map_node  # noqa: E402
from map_store import MapStore  # noqa: E402
from plan_path_service import register as register_plan  # noqa: E402
from registry import Registry  # noqa: E402

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def _recv_exact(conn: socket.socket, n: int) -> bytes:
    out = b""
    while len(out) < n:
        chunk = conn.recv(n - len(out))
        if not chunk:
            raise ConnectionError
        out += chunk
    return out


def _read_client_frame(conn: socket.socket) -> dict:
    b0, b1 = _recv_exact(conn, 2)
    assert b1 & 0x80, "client frames must be masked"
    n = b1 & 0x7F
    if n == 126:
        n = struct.unpack(">H", _recv_exact(conn, 2))[0]
    elif n == 127:
        n = struct.unpack(">Q", _recv_exact(conn, 8))[0]
    mask = _recv_exact(conn, 4)
    payload = bytes(b ^ mask[i % 4] for i, b in enumerate(_recv_exact(conn, n)))
    return json.loads(payload)


def _server_frame(obj: dict) -> bytes:
    p = json.dumps(obj).encode()  # unmasked, 64-bit length so the client's big-frame path runs
    return bytes([0x81, 127]) + struct.pack(">Q", len(p)) + p


class FakeBridge:
    """Replies to requests from `channels`; records publishes in `published`."""

    def __init__(self, channels: dict[str, object], on_publish=None) -> None:
        self.channels, self.published, self.on_publish = channels, [], on_publish
        self._srv = socket.socket()
        self._srv.bind(("127.0.0.1", 0))
        self._srv.listen(5)
        self.port = self._srv.getsockname()[1]
        threading.Thread(target=self._serve, daemon=True).start()

    def close(self) -> None:
        self._srv.close()

    def _serve(self) -> None:
        while True:
            try:
                conn, _ = self._srv.accept()
            except OSError:
                return
            threading.Thread(target=self._handle, args=(conn,), daemon=True).start()

    def _handle(self, conn: socket.socket) -> None:
        with conn:
            head = b""
            while b"\r\n\r\n" not in head:
                head += conn.recv(4096)
            key = [l.split(": ")[1] for l in head.decode().split("\r\n") if l.startswith("Sec-WebSocket-Key")][0]
            accept = base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()
            conn.sendall(f"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                         f"Sec-WebSocket-Accept: {accept}\r\n\r\n".encode())
            try:
                msg = _read_client_frame(conn)
            except ConnectionError:
                return
            if msg["type"] == "publish":
                self.published.append(msg)
                if self.on_publish:
                    self.on_publish(self, msg)
            elif msg["channel"] in self.channels:
                conn.sendall(_server_frame({"type": "response", "channel": msg["channel"],
                                            "dtype": msg["dtype"], "data": self.channels[msg["channel"]]}))
            else:
                conn.sendall(_server_frame({"type": "error", "data": f"No data on channel: {msg['channel']}"}))


def _slam_map() -> dict:
    # 4x3, origin (-1, -1), 0.5 m/cell. Row 1 (y index) has an occupied wall at x=1,2 with a gap at x=0 and x=3.
    cells = [-1] * 12
    cells[1 * 4 + 1] = cells[1 * 4 + 2] = 100
    cells[2 * 4 + 3] = 0  # unknown
    raw = bytes(c & 0xFF for c in cells)
    return {"utime": 0, "origin_x": -1.0, "origin_y": -1.0, "meters_per_cell": 0.5, "width": 4, "height": 3,
            "num_cells": 12, "cells": base64.b64encode(raw).decode()}


class MBotBridgeTest(unittest.TestCase):
    def setUp(self) -> None:
        self.bridge = FakeBridge({
            "SLAM_POSE": {"utime": 0, "x": -0.75, "y": -0.75, "theta": 0.0},  # cell (0, 0)
            "SLAM_MAP": _slam_map(),
        })
        self.addCleanup(self.bridge.close)
        self.registry = Registry()
        store = MapStore()
        register_map_node(self.registry, store)
        register_plan(self.registry, store)
        mbot_bridge.register(self.registry)

    def call(self, service: str, args: dict):
        return self.registry.call_service_sync(service, args)

    def connect(self) -> None:
        ok, values, status = self.call("/mbot/connect", {"host": "127.0.0.1", "port": self.bridge.port})
        self.assertTrue(ok, status)
        self.assertEqual(values["pose"]["x"], -0.75)

    def test_requires_connect(self) -> None:
        ok, _, status = self.call("/mbot/get_pose", {})
        self.assertFalse(ok)
        self.assertIn("not connected", status)

    def test_bad_host_and_port(self) -> None:
        self.assertFalse(self.call("/mbot/connect", {"host": "a b", "port": 5005})[0])
        self.assertFalse(self.call("/mbot/connect", {"host": "127.0.0.1", "port": 70000})[0])
        self.assertFalse(self.call("/mbot/connect", {"host": "127.0.0.1", "port": 1})[0])  # nothing listening

    def test_get_map_converts_cells(self) -> None:
        self.connect()
        ok, values, _ = self.call("/mbot/get_map", {})
        self.assertTrue(ok)
        grid = values["map"]
        self.assertEqual((grid["info"]["width"], grid["info"]["height"]), (4, 3))
        self.assertEqual(grid["data"][0], 0)      # free
        self.assertEqual(grid["data"][5], 100)    # occupied
        self.assertEqual(grid["data"][11], -1)    # unknown -> blocked

    def test_navigate_publishes_path(self) -> None:
        self.connect()
        # From cell (0,0) to cell (3,1) (world -0.75,-0.75 -> 0.75,-0.25) around the wall: free row 0 only.
        ok, values, status = self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.25}})
        self.assertTrue(ok, status)
        self.assertTrue(self._wait_published())
        self.assertEqual(len(self.bridge.published), 1)
        msg = self.bridge.published[0]
        self.assertEqual((msg["channel"], msg["dtype"]), ("CONTROLLER_PATH", "path2D_t"))
        path = msg["data"]["path"]
        self.assertEqual(msg["data"]["path_length"], len(path))
        self.assertEqual((path[-1]["x"], path[-1]["y"]), (0.75, -0.25))
        self.assertLess(len(path), len(values["plan"]["poses"]))  # collinear points dropped

    def test_navigate_to_wall_sends_nothing(self) -> None:
        self.connect()
        ok, _, status = self.call("/mbot/navigate", {"goal": {"x": 0.0, "y": -0.25}})  # cell (2,1): occupied
        self.assertFalse(ok)
        self.assertIn("no path sent", status)
        self.assertFalse(self._wait_published(0.3))

    def test_inflate_pads_obstacles_but_not_robot_start(self) -> None:
        # 5x1 corridor: free, free, wall, free, free at 0.5 m/cell.
        data = [0, 0, 100, 0, 0]
        self.assertEqual(mbot_bridge.inflate(data, 5, 1, 0.5, 0.0), data)  # radius 0: untouched
        padded = mbot_bridge.inflate(data, 5, 1, 0.5, 0.5)
        self.assertEqual(padded, [0, 99, 100, 99, 0])
        # robot standing at cell 1 keeps its surroundings usable
        kept = mbot_bridge.inflate(data, 5, 1, 0.5, 0.5, around=(0.75, 0.25), origin=(0.0, 0.0))
        self.assertEqual(kept, [0, 0, 100, 99, 0])
        # unknown space is padded too: the body must not hang over unseen cells
        self.assertEqual(mbot_bridge.inflate([0, 0, -1], 3, 1, 0.5, 0.5), [0, 99, -1])

    def test_radius_blocks_narrow_passage_and_is_validated(self) -> None:
        self.connect()
        # Radius 0.5 m (one cell) pads row 0 beside the wall, closing the only route to the goal.
        ok, _, status = self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.25}, "radius": 0.5})
        self.assertFalse(ok)
        self.assertIn("no path sent", status)
        self.assertFalse(self._wait_published(0.3))
        self.assertFalse(self.call("/mbot/get_map", {"radius": -1})[0])
        self.assertFalse(self.call("/mbot/get_map", {"radius": "big"})[0])
        grid = self.call("/mbot/get_map", {"radius": 0.5})[1]["map"]
        self.assertIn(99, grid["data"])

    def _grid(self, rows: list[str]) -> dict:
        """ASCII grid (top row first, '#' blocked), 1 m/cell, origin 0,0."""
        h, w = len(rows), len(rows[0])
        data = [100 if rows[h - 1 - y][x] == "#" else 0 for y in range(h) for x in range(w)]
        return {"info": {"resolution": 1.0, "width": w, "height": h,
                         "origin": {"position": {"x": 0.0, "y": 0.0}}}, "data": data}

    def test_pull_string_removes_staircase_but_keeps_real_turns(self) -> None:
        open_grid = self._grid(["......"] * 6)
        stairs = [(x + 0.5, y + 0.5) for x, y in [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2), (3, 2), (3, 3)]]
        self.assertEqual(mbot_bridge.pull_string(stairs, open_grid), [stairs[0], stairs[-1]])
        walled = self._grid(["......",
                             ".####.",
                             "......"])
        around = [(0.5, 2.5)] + [(x + 0.5, 2.5) for x in range(1, 6)] + [(5.5, 1.5), (5.5, 0.5)]
        pulled = mbot_bridge.pull_string(around, walled)
        self.assertEqual(pulled[0], around[0])
        self.assertEqual(pulled[-1], around[-1])
        self.assertGreater(len(pulled), 2)  # cannot cut across the wall
        for a, b in zip(pulled, pulled[1:]):
            self.assertTrue(mbot_bridge._line_clear(walled, a, b))

    def test_line_clear_refuses_diagonal_gap(self) -> None:
        grid = self._grid(["#.",
                           ".#"])  # free cells (0,0)... only touching at a corner
        self.assertFalse(mbot_bridge._line_clear(grid, (0.5, 0.5), (1.5, 1.5)))

    def test_goal_only_sends_one_waypoint_when_line_is_clear(self) -> None:
        self.connect()
        ok, values, status = self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.75}, "goal_only": True})
        self.assertTrue(ok, status)  # along the free bottom row
        self.assertTrue(self._wait_published())
        path = self.bridge.published[0]["data"]
        self.assertEqual(path["path_length"], 1)
        self.assertEqual((path["path"][0]["x"], path["path"][0]["y"]), (0.75, -0.75))
        self.assertAlmostEqual(path["path"][0]["theta"], 0.0)  # pose (-0.75, -0.75) -> due +x

    def test_goal_only_refuses_blocked_straight_line(self) -> None:
        self.connect()
        # (3,1) is reachable by A* around the wall, but the straight line crosses it
        ok, _, status = self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.25}, "goal_only": True})
        self.assertFalse(ok)
        self.assertIn("straight line", status)
        self.assertFalse(self._wait_published(0.3))

    def test_navigate_reports_waypoint_spacing(self) -> None:
        self.connect()
        ok, values, status = self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.25}})
        self.assertTrue(ok, status)
        gaps = values["spacing"]
        self.assertGreater(gaps["min"], 0.0)
        self.assertLessEqual(gaps["min"], gaps["mean"])
        self.assertLessEqual(gaps["mean"], gaps["max"])

    def assert_headings_follow_route(self, path: list[dict]) -> None:
        for a, b in zip(path, path[1:]):
            self.assertAlmostEqual(a["theta"], math.atan2(b["y"] - a["y"], b["x"] - a["x"]))
        if len(path) > 1:
            self.assertEqual(path[-1]["theta"], path[-2]["theta"])

    def test_path_starts_at_robot_pose_and_heading_without_turning(self) -> None:
        self.connect()
        self.bridge.channels["SLAM_POSE"] = {"utime": 0, "x": -0.7, "y": -0.7, "theta": 2.0}
        ok, values, status = self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.25}})
        self.assertTrue(ok, status)
        self.assertTrue(self._wait_published())
        self.assertEqual([m["channel"] for m in self.bridge.published], ["CONTROLLER_PATH"])  # no velocity commands
        path = self.bridge.published[0]["data"]["path"]
        self.assertNotEqual((path[0]["x"], path[0]["y"]), (-0.7, -0.7))  # the robot's own spot is not a waypoint
        self.assertEqual((path[-1]["x"], path[-1]["y"]), (0.75, -0.25))
        self.assert_headings_follow_route(path)

    def test_cost_map_keeps_route_off_the_obstacle(self) -> None:
        # 9x9 open grid, one occupied cell at the center: a plain shortest route hugs it, the cost route does not
        w = h = 9
        data = [0] * (w * h)
        data[4 * w + 4] = 100
        grid = {"info": {"resolution": 1.0, "width": w, "height": h,
                         "origin": {"position": {"x": 0.0, "y": 0.0}}}, "data": data}
        dist, depth = mbot_bridge.cost_distance(grid, 3.0)
        self.assertEqual((dist[4 * w + 5], dist[4 * w + 8], depth), (1, 4, 3))  # next to it; beyond the fade
        route = mbot_bridge.plan_with_costs(grid, (0.5, 4.5), (8.5, 4.5), dist, depth)
        self.assertEqual((route[0], route[-1]), ((0.5, 4.5), (8.5, 4.5)))
        closest = min(abs(x - 4.5) + abs(y - 4.5) for x, y in route)
        self.assertGreaterEqual(closest, 3)  # a unit-cost route passes at distance 1
        with self.assertRaises(mbot_bridge.BridgeError):
            mbot_bridge.plan_with_costs(grid, (0.5, 4.5), (4.5, 4.5), dist, depth)  # goal on the obstacle

    def test_decay_zero_uses_plain_astar_and_bad_decay_is_rejected(self) -> None:
        self.connect()
        ok, values, status = self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.25}, "decay": 0})
        self.assertTrue(ok, status)
        self.assertFalse(self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.25}, "decay": -1})[0])

    def test_send_false_plans_without_publishing_and_send_waypoint_sends_one(self) -> None:
        self.connect()
        ok, values, status = self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.25}, "send": False})
        self.assertTrue(ok, status)
        self.assertFalse(self._wait_published(0.3))
        wp = values["waypoints"][0]
        self.assertTrue(self.call("/mbot/send_waypoint", wp)[0])
        self.assertTrue(self._wait_published())
        self.assertEqual(self.bridge.published[0]["data"]["path_length"], 1)
        self.assertFalse(self.call("/mbot/send_waypoint", {"x": "a", "y": 0})[0])

    def test_tolerance_follows_the_planned_path_more_closely(self) -> None:
        w = h = 9  # open 9x9 grid, 1 m cells; a staircase route 2 m off the straight line
        grid = {"info": {"resolution": 1.0, "width": w, "height": h, "origin": {"position": {"x": 0.0, "y": 0.0}}},
                "data": [0] * (w * h)}
        cells = [(0, 0), (0, 1), (0, 2), (0, 3), (1, 3), (2, 3), (3, 3), (4, 3), (4, 4), (4, 5), (4, 6), (5, 6), (6, 6)]
        poses = [mbot_bridge._pose_stamped(x + 0.5, y + 0.5) for x, y in cells]
        few = mbot_bridge.poses_to_waypoints(poses, grid)
        near = mbot_bridge.poses_to_waypoints(poses, grid, tol=0.4)
        self.assertGreater(len(near), len(few))
        for a in cells:  # every planned cell is within tol of the polyline of waypoints
            d = min(abs((b["x"] - n["x"]) * (n["y"] - a[1] - .5) - (n["x"] - a[0] - .5) * (b["y"] - n["y"])) /
                    (math.dist((b["x"], b["y"]), (n["x"], n["y"])) or 1e-9)
                    for b, n in zip(near, near[1:]))
            self.assertLessEqual(d, 0.4 + 1e-9)
        self.connect()
        self.assertFalse(self.call("/mbot/navigate", {"goal": {"x": 0.75, "y": -0.25}, "tol": -1})[0])

    def test_smooth_path_is_evenly_spaced_rounded_and_ends_on_goal(self) -> None:
        grid = {"info": {"resolution": 0.05, "width": 100, "height": 100, "origin": {"position": {"x": 0.0, "y": 0.0}}},
                "data": [0] * 10000}
        corner = [(0.5, 0.5), (3.5, 0.5), (3.5, 3.5)]  # an L: one 90 degree corner
        out = mbot_bridge.smooth_resample(corner, grid, 0.25)
        self.assertEqual((out[0], out[-1]), (corner[0], corner[-1]))
        hops = [math.dist(a, b) for a, b in zip(out, out[1:])]
        self.assertLessEqual(max(hops), 0.25 + 1e-9)
        self.assertGreaterEqual(min(hops), 0.125 - 1e-9)
        self.assertGreater(min(math.dist(p, (3.5, 0.5)) for p in out), 0.3)  # the corner is cut, not touched
        # a wall beside the corner makes the rounded path unsafe: fall back to the sharp corner
        for y in range(16, 20):  # world x 3.05-3.25, y 0.8-1.0: on the rounded corner, off both straight legs
            for x in range(61, 65):
                grid["data"][y * 100 + x] = 100
        sharp = mbot_bridge.smooth_resample(corner, grid, 0.25)
        self.assertLess(min(math.dist(p, (3.5, 0.5)) for p in sharp), 0.13)

    def test_stop_publishes_zero_twist(self) -> None:
        self.connect()
        self.assertTrue(self.call("/mbot/stop", {})[0])
        self.assertTrue(self._wait_published())
        self.assertEqual(self.bridge.published[0]["data"], {"vx": 0, "vy": 0, "wz": 0})

    def test_bridge_error_is_reported(self) -> None:
        self.bridge.channels.pop("SLAM_POSE")
        ok, _, status = self.call("/mbot/connect", {"host": "127.0.0.1", "port": self.bridge.port})
        self.assertFalse(ok)
        self.assertIn("No data on channel", status)

    def _wait_published(self, timeout: float = 2.0, count: int = 1) -> bool:
        import time
        end = time.time() + timeout
        while time.time() < end:
            if len(self.bridge.published) >= count:
                return True
            time.sleep(0.02)
        return False


if __name__ == "__main__":
    unittest.main()
