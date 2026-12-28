"""Simulated room, car and sensors that drive the real Pilot code without hardware.

    python laptop/sim.py [--receiver build/receiver-test.exe] [--seed 1] [--png runs/sim.png]

With --receiver, every command line goes through the compiled ESP32 line decoder
(controller/Receiver.h) and the car obeys what the decoder outputs.
"""
import argparse
import asyncio
import copy
import math
import random
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import nav  # noqa: E402
import vision  # noqa: E402
from link import command_line  # noqa: E402
from pilot import Pilot  # noqa: E402

DT = 0.05  # 20 Hz control loop


class Decoder:
    """The ESP32's Receiver.h, compiled for the host, fed one line per 20 ms tick."""

    def __init__(self, exe):
        self.p = subprocess.Popen([str(Path(exe).resolve()), "--stdin"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def send(self, line):
        self.p.stdin.write(line + "\n")
        self.p.stdin.flush()
        event, steer, gas = self.p.stdout.readline().strip().split(",")
        return event, int(steer), int(gas)

    def close(self):
        self.p.stdin.close()
        self.p.wait(5)


class World:
    def __init__(self, room, people, seed=0, start=None):
        self.room, self.rng = room, random.Random(seed)
        self.noise = np.random.default_rng(seed)
        self.grid = nav.Grid(room)  # walls and furniture only
        self.people = people
        self.pose = tuple(start if start is not None else room["places"]["Home"])
        self.v = self.k = 0.0
        self.k_true = 0.9 / room["car"]["min_turn_radius"]  # real car turns a bit wider than configured
        self.ticks, self.tick_acc = 0, 0.0
        self.cam = vision.Camera(room["camera"], 640, 480)
        self.queue = deque([(0, 0)] * 3)  # 150 ms of Wi-Fi + servo latency
        self.shots = deque()  # camera results still on their way to the pilot
        b = np.linspace(-1, 1, 9)
        # Outline of the real car, corners included.
        hl, hw = room["car"]["length"] / 2, room["car"]["width"] / 2
        self.outline = [(hl * u, s * hw) for u in b for s in (-1, 1)] + [(s * hl, hw * u) for u in b for s in (-1, 1)]
        self.trace, self.collided = [], False

    def apply(self, steer, gas):
        self.queue.append((steer, gas))
        steer, gas = self.queue.popleft()
        self.v += (gas / 1000 * 0.8 - self.v) * min(1, DT / 0.3)
        self.k += (-steer / 1000 * self.k_true - self.k) * min(1, DT / 0.1)
        d = self.v * DT
        yaw_delta = d * self.k
        self.pose = nav.advance(self.pose, d, yaw_delta, self.room["car"]["wheelbase"] / 2)
        self.tick_acc += abs(d) * self.room["car"]["ticks_per_metre"]
        self.ticks += int(self.tick_acc)
        self.tick_acc -= int(self.tick_acc)
        self.trace.append(self.pose)
        for p in self.outline:
            x, y = vision.car_to_world(self.pose, p)
            if self.touches(x, y):
                self.collided = True
        return yaw_delta + self.rng.gauss(0, 0.002)  # gyro reading

    def solid(self, x, y):
        """Wall or furniture at this exact point."""
        w, h = self.room["size"]
        return not (0 < x < w and 0 < y < h) or any(
            f["min"][0] <= x <= f["max"][0] and f["min"][1] <= y <= f["max"][1] for f in self.room["furniture"])

    def camera(self):
        """Person boxes and marker corners as the ESP32-CAM would see them, with pixel noise."""
        boxes, markers = [], {}
        for px, py in self.people:
            foot = vision.world_to_car(self.pose, (px, py))
            a, b = self.cam.pixel((*foot, 0.0)), self.cam.pixel((*foot, 1.7))
            if not a or not b or not (0 <= a[0] < self.cam.w) or self.rng.random() < 0.15:
                continue
            if self.visible_height(foot) < 0.8:  # assumed: a detector needs at least feet to hips in frame
                continue
            half = 0.2 * self.cam.f / max(self.cam.to_cam((*foot, 0.0))[2], 0.1)
            boxes.append((a[0] - half, max(0, b[1]), a[0] + half, a[1] + self.rng.gauss(0, 2)))
        for m in self.room["markers"]:
            pts = [self.cam.pixel((*vision.world_to_car(self.pose, c[:2]), c[2]))
                   for c in vision.marker_corners_world(m, self.room["marker_size"])]
            dist = math.hypot(m["x"] - self.pose[0], m["y"] - self.pose[1])
            facing = math.cos(m["yaw"]) * (self.pose[0] - m["x"]) + math.sin(m["yaw"]) * (self.pose[1] - m["y"]) > 0.3
            if facing and dist < 3.5 and all(p and 0 <= p[0] < self.cam.w and 0 <= p[1] < self.cam.h for p in pts):
                markers[m["id"]] = np.array(pts) + np.array([[self.rng.gauss(0, 0.7) for _ in range(2)] for _ in pts])
        return boxes, markers

    def visible_height(self, foot):
        """Metres of a 1.7 m person between the floor and the top edge of the picture."""
        ray = self.cam.axes @ np.array([0, -self.cam.h / 2 / self.cam.f, 1.0])
        return min(1.7, self.cam.origin[2] + (math.hypot(*foot) - self.cam.origin[0]) * ray[2] / ray[0])

    def ranges(self):
        """Each range sensor's nearest thing inside its 27 degree cone, up to 1.3 m."""
        out = {}
        for name, sensor in self.room["car"]["range_sensors"].items():
            eye = vision.car_to_world(self.pose, (sensor["x"], sensor["y"]))
            cone = [self.pose[2] + sensor["yaw"] + a for a in (-0.235, -0.12, 0.0, 0.12, 0.235)]
            out[name] = next((i * 10 for i in range(0, 130, 2) for a in cone
                              if self.touches(eye[0] + i / 100 * math.cos(a), eye[1] + i / 100 * math.sin(a))), -1)
        return out

    def cutoff(self, gas, ranges):
        """The ESP32 firmware's own stop: no driving toward a range sensor that reads too near."""
        near = any(gas * sensor["x"] > 0 and 0 <= ranges[name] < 1000 * sensor["stop"]
                   for name, sensor in self.room["car"]["range_sensors"].items())
        return 0 if near else gas

    def scan(self):
        """What the LiDAR in room["lidar"] returns: (angles, ranges), 1 cm range noise, inf where nothing is in reach."""
        cfg, s = self.room["lidar"], 100
        w, h = (round(v * s) for v in self.room["size"])
        solid = np.zeros((h, w), bool).view(np.uint8)
        for f in self.room["furniture"]:
            cv2.rectangle(solid, tuple(int(v * s) for v in f["min"]), tuple(int(v * s) for v in f["max"]), 1, -1)
        for px, py in self.people:
            cv2.circle(solid, (int(px * s), int(py * s)), 20, 1, -1)
        half = math.radians(cfg["fov_deg"]) / 2
        angles = np.linspace(-half, half, cfg["rays"], endpoint=cfg["fov_deg"] < 360)
        eye = vision.car_to_world(self.pose, (cfg["x"], cfg["y"]))
        a = self.pose[2] + cfg["yaw"] + angles
        d = np.arange(0.02, cfg["max_range"], 0.02)
        ix = ((eye[0] + np.outer(np.cos(a), d)) * s).astype(int)
        iy = ((eye[1] + np.outer(np.sin(a), d)) * s).astype(int)
        hit = (ix < 0) | (ix >= w) | (iy < 0) | (iy >= h) | solid[iy.clip(0, h - 1), ix.clip(0, w - 1)].astype(bool)
        ranges = np.where(hit.any(1), d[hit.argmax(1)] + self.noise.normal(0, 0.01, len(a)), np.inf)
        return angles, ranges

    def touches(self, x, y):
        return self.solid(x, y) or any(math.hypot(x - px, y - py) < 0.2 for px, py in self.people)


def run(room, people, missions, seed=0, receiver=None, limit=120.0, start=None, start_error=(0.15, -0.1, 0.08),
        event=None, known=None):
    """Drives each named mission in turn. event(world, t) may move people. Returns (world, pilot, log).

    known: the room the pilot is told about, when the real one (room) holds things it has no map of.
    """
    world = World(room, people, seed, start)
    s = world.pose
    pilot = Pilot(known or room, (s[0] + start_error[0], s[1] + start_error[1], s[2] + start_error[2]))
    scans = deque()  # LiDAR scans still on their way to the pilot
    decoder = Decoder(receiver) if receiver else None
    seq, log, t = 0, [], 0.0
    last_ticks = 0
    try:
        if decoder:
            assert decoder.send("ARM")[0] == "ARMED"
        for name in missions:
            pilot.go(name)
            end = t + limit
            while t < end and pilot.goal is not None:
                if event:
                    event(world, t)
                if round(t / DT) % 4 == 0:  # 5 pictures a second, each 250 ms old when its result arrives
                    world.shots.append((t, *world.camera()))
                if world.shots and t - world.shots[0][0] >= 0.25:
                    shot, boxes, markers = world.shots.popleft()
                    pilot.on_camera(world.cam, boxes, markers, shot)
                if room.get("lidar") and round(t / DT) % 2 == 0:  # 10 scans a second, each 100 ms old on arrival
                    scans.append((t, *world.scan()))
                if scans and t - scans[0][0] >= 0.1:
                    shot, angles, dist = scans.popleft()
                    pilot.on_scan(angles, dist, shot)
                ranges = world.ranges()
                pilot.on_range(ranges, t)
                steer, gas = pilot.step(t)
                if decoder:
                    line = command_line(seq, steer, gas)
                    seq += 1
                    reply, steer, gas = decoder.send(line)
                    assert reply == "HINT", reply
                gyro = world.apply(steer, world.cutoff(gas, ranges))
                d = (world.ticks - last_ticks) / room["car"]["ticks_per_metre"]
                last_ticks = world.ticks
                pilot.on_motion(d if world.v >= 0 else -d, gyro, t)
                t += DT
            log.append((name, pilot.status, round(t, 1)))
    finally:
        if decoder:
            decoder.close()
    return world, pilot, log


class Car:
    """Takes the place of link.CarLink, the camera and the LiDAR when server.py runs without hardware."""

    def __init__(self, room):
        real = copy.deepcopy(room)
        real["furniture"].append({"name": "box", "min": UNMAPPED_BOX[:2], "max": UNMAPPED_BOX[2:]})
        self.world = World(real, list(DEFAULT_PEOPLE))
        self.command, self.armed = (0, 0), False
        self.telemetry, self.telemetry_time = None, 0.0

    def drive(self, steer, throttle):
        self.command, self.armed = (steer, throttle), True

    def stop(self):
        self.command, self.armed = (0, 0), False

    def poll(self):
        pass  # telemetry never pauses here

    async def run(self, app):
        """Moves the car 20 times a second and hands the server what its sensors see."""
        world, yaw, step = self.world, 0.0, 0
        while True:
            now = time.monotonic()
            ranges = world.ranges()
            steer, gas = self.command
            gas = world.cutoff(gas, ranges)
            yaw = nav.wrap(yaw + world.apply(steer, gas))
            self.telemetry = {"event": "HINT" if self.armed else "LOCKED", "steer": steer, "throttle": gas,
                              "ticks": world.ticks, "ranges": ranges, "yaw": yaw}
            self.telemetry_time = now
            if step % 4 == 0:
                app.boxes, markers = world.camera()
                app.pilot.on_camera(world.cam, app.boxes, markers, now)
                img = np.full((world.cam.h, world.cam.w, 3), 200, np.uint8)
                for x0, y0, x1, y1 in app.boxes:
                    cv2.rectangle(img, (int(x0), int(y0)), (int(x1), int(y1)), (60, 60, 220), -1)
                cv2.putText(img, "SIMULATED CAMERA", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 0), 2)
                app.frame, app.frame_time = cv2.imencode(".jpg", img)[1].tobytes(), now
            if step % 2 == 0 and world.room.get("lidar"):
                app.on_scan(*world.scan(), age=0.0)
            step += 1
            await asyncio.sleep(max(0.0, now + DT - time.monotonic()))


def draw(room, world, pilot, path):
    s = 100
    w, h = (int(v * s) for v in room["size"])
    img = np.full((h, w, 3), 255, np.uint8)
    flip = lambda x, y: (int(x * s), int(h - y * s))  # noqa: E731
    for f in room["furniture"]:
        cv2.rectangle(img, flip(*f["min"]), flip(*f["max"]), (180, 180, 180), -1)
    for m in room["markers"]:
        cv2.circle(img, flip(m["x"], m["y"]), 6, (200, 120, 0), -1)
    for px, py in world.people:
        cv2.circle(img, flip(px, py), 20, (60, 60, 220), -1)
    for t in pilot.people():
        cv2.circle(img, flip(t["x"], t["y"]), 26, (0, 0, 120), 2)
    pts = np.array([flip(x, y) for x, y, _ in world.trace], np.int32)
    cv2.polylines(img, [pts], False, (40, 160, 40), 2)
    for name, (x, y, _) in room["places"].items():
        cv2.drawMarker(img, flip(x, y), (0, 0, 0), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(img, name, (flip(x, y)[0] + 8, flip(x, y)[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), img)


DEFAULT_PEOPLE = [(1.8, 1.0), (4.2, 2.9), (4.4, 0.6)]
UNMAPPED_BOX = [3.9, 1.5, 4.2, 1.8]  # only the LiDAR finds this one

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--receiver")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--png", default=str(Path(__file__).parent / "runs" / "sim.png"))
    a = ap.parse_args()
    room = nav.load_room()
    world, pilot, log = run(room, DEFAULT_PEOPLE, ["B", "Home"], a.seed, a.receiver)
    draw(room, world, pilot, a.png)
    err = math.hypot(world.pose[0] - pilot.pose[0], world.pose[1] - pilot.pose[1])
    print("legs:", log)
    print(f"people found: {len(pilot.people())}, marker fixes: {pilot.fixes}")
    print(f"pose error at end: {err:.2f} m, collided: {world.collided}, picture: {a.png}")
