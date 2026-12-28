"""The decision loop shared by the real car and the simulator.

Inputs: wheel distance and yaw change, ESP32-CAM detections, the range sensors, LiDAR scans.
Output: (steer, throttle) in -1000..1000 every step, sent to the ESP32 at 20 Hz.
"""
import math
from collections import deque

import cv2
import numpy as np

import nav
import vision


MOVING_NEAR = 1.3  # metres; wait while something moves this near: 1.4 m/s for the 0.7 s from beam to standstill, plus the car


class Pilot:
    def __init__(self, room, start=None):
        self.room, self.grid = room, nav.Grid(room)
        self.known = nav.Grid(room)  # the same map without range-sensor hits
        self.car = room["car"]
        self.walls = self.grid.dist.copy()  # metres to the nearest wall or furniture on the map
        self.slope = np.gradient(self.walls, self.grid.res)[::-1]
        self.matched = -math.inf
        self.k_max = 1 / self.car["min_turn_radius"]
        self.goal = self.follower = None
        self.goal_name, self.status = None, "idle"
        self.steer = self.throttle = 0
        self.last_plan = -math.inf
        self.fixes = 0
        self.set_pose(start if start is not None else room["places"]["Home"])

    # Mission control ---------------------------------------------------------
    def set_pose(self, pose):
        """The operator says where the car is; everything measured from the old pose is void."""
        self.pose = tuple(pose)
        self.tracks = nav.Tracks()
        self.hits = []  # range-sensor obstacles: (x, y, time)
        self.seen = np.full((self.grid.h, self.grid.w), -np.inf)  # when LiDAR last hit something in each map cell
        self.shut = ()  # directions (1, -1) a range sensor blocks right now
        self.trail = deque(maxlen=40)  # (time, pose) for the last 2 s
        self.filter = nav.Filter()
        self.misfits = 0  # marker sightings in a row that do not fit the pose
        self.rolling = 0  # 1 forward, -1 backward, 0 (nearly) standing
        self.past = deque(maxlen=6)  # (time, cells the beams passed through) of the last scans
        self.moving_at = -math.inf  # when something last moved near the car

    def go(self, name):
        self.goal_name, self.goal = name, self.room["places"][name]
        self.follower, self.status, self.last_plan = None, "planning", -math.inf
        self.moved_at = self.progress = None
        self.moves = deque()  # (time, metres) for the last half second

    def stop(self, status="stopped"):
        self.goal = self.follower = None
        self.status, self.steer, self.throttle = status, 0, 0

    # Sensing -----------------------------------------------------------------
    def on_motion(self, distance, yaw_delta=None, now=None):
        """yaw_delta from the car gyro (MPU-6050) when available, else from the steering command."""
        if yaw_delta is None:
            yaw_delta = distance * (-self.steer / 1000 * self.k_max)
        self.rolling = 0 if abs(distance) < 0.002 else math.copysign(1, distance)
        old, self.pose = self.pose, nav.advance(self.pose, distance, yaw_delta, self.grid.rear)
        self.filter.moved(old, self.pose, distance)
        if now is None or self.goal is None:
            return
        if distance:
            self.moved_at = now
        self.moves.append((now, abs(distance)))
        while now - self.moves[0][0] > 0.5:
            self.moves.popleft()
        if sum(m for _, m in self.moves) / 0.5 > self.car["max_speed"]:
            self.stop("stopped: too fast, lower MOTOR_MAX_PERCENT or ESC_MAX_FWD_US")

    def on_camera(self, cam, boxes, markers, shot):
        """boxes: person pixel boxes; markers: {id: 4x2 pixel corners}; shot: when the frame was taken.

        Frames arrive a few hundred ms late, so they are read against the pose the car had then.
        """
        then = min(self.trail, key=lambda e: abs(e[0] - shot))[1] if self.trail else self.pose
        by_id = {m["id"]: m for m in self.room["markers"]}
        for mid, corners in markers.items():
            if mid in by_id:
                seen = vision.locate_marker(cam, corners, by_id[mid], self.room["marker_size"])
                if not seen or math.hypot(*seen[0]) > 3.5:
                    continue
                better = self.filter.marker(then, by_id[mid], *seen)
                if not better:
                    self.misfits += 1
                    if self.misfits >= 10 and self.goal is not None:  # pushed or lifted without the wheels turning
                        self.stop("stopped: position lost")
                    continue
                self.misfits = 0
                self.correct(then, better)
                then = better
                self.fixes += 1

        def visible(x, y):  # well inside the frame (the pose may be a few degrees off), on the floor, at a distance where a person would be detected
            px = cam.pixel((*vision.world_to_car(then, (x, y)), 0.0))
            return (bool(px) and 80 <= px[0] < cam.w - 80 and px[1] < cam.h - 20
                    and self.room["camera"]["nearest_person"] < math.hypot(x - then[0], y - then[1]) < 4.0)

        # Nobody further off than `visible` looks: from this low lens 2 pixels are 0.5 m at 4 m, and a wrong spot would stay.
        self.tracks.update(vision.people_on_floor(cam, then, boxes, 4.0), shot, visible)

    def correct(self, old, new):
        """Apply the correction old -> new, measured in the past, to the current pose and the trail."""
        turn = nav.wrap(new[2] - old[2])
        if math.dist(old[:2], new[:2]) + abs(turn) > 0.05:
            self.past.clear()  # after such a jump everything would seem to have moved

        def move(p):
            x, y = vision.car_to_world(new, vision.world_to_car(old, p))
            return x, y, nav.wrap(p[2] + turn)
        self.pose = move(self.pose)
        self.trail = deque(((t, move(p)) for t, p in self.trail), maxlen=self.trail.maxlen)

    def on_range(self, ranges, now):
        """ranges: {sensor name: mm, -1 nothing near, -2 not working}.

        Remember what the sensors saw until they look at the spot again and it is empty, or for 30 s.
        """
        self.hits = [h for h in self.hits if now - h[2] < 30.0]
        shut = set()
        for name, mm in ranges.items():
            sensor = self.car["range_sensors"][name]
            if mm < -1 or 0 <= mm < 1000 * sensor["stop"]:
                shut.add(1 if sensor["x"] > 0 else -1)
            if mm < -1:
                continue
            eye = (sensor["x"], sensor["y"], sensor["yaw"])
            reach = mm / 1000 if 0 <= mm < 1200 else 1.2

            def seen_through(h):
                x, y = vision.world_to_car(eye, vision.world_to_car(self.pose, h))
                return 0 < x < reach + 0.1 and abs(y) < 0.2 * x + 0.05
            self.hits = [h for h in self.hits if not seen_through(h)]
            if reach < 1.2:
                x, y = vision.car_to_world(self.pose, vision.car_to_world(eye, (reach, 0.0)))
                # A wall, sofa or person already on the map explains the reading.
                if self.known.clearance(x, y) > 0.25:
                    self.hits.append((x, y, now))
        self.shut = tuple(shut)

    def on_scan(self, angles, ranges, shot, free=None):
        """One LiDAR scan from any source (see lidar.py), taken at time `shot`.

        angles: radians, counter-clockwise from the sensor's forward, in order around the scan (either way round).
        ranges: metres; inf where nothing came back, 0 where the reading is not valid.
        free: metres that are surely empty along each ray; without it, everything up to the range.
        Cells the beams pass through are emptied, so something that moved away leaves the map at once.
        """
        cfg, res = self.room["lidar"], self.grid.res
        then = min(self.trail, key=lambda e: abs(e[0] - shot))[1] if self.trail else self.pose
        # The walls correct the pose when no marker is in view. Only for a whole turn: the phone's narrow view is not measured.
        if free is None and shot - self.matched >= 0.5:
            self.matched = shot
            ang, rr = cfg["yaw"] + np.asarray(angles, float), np.asarray(ranges, float)
            use = (rr > 0.2) & (rr < cfg["max_range"])
            fit = self.match(then, cfg["x"] + (rr * np.cos(ang))[use], cfg["y"] + (rr * np.sin(ang))[use]) if use.sum() > 60 else None
            if fit is not None:
                error = np.array([fit[0] - then[0], fit[1] - then[1], nav.wrap(fit[2] - then[2])])
                small = math.hypot(*error[:2]) < 0.25 and abs(error[2]) < 0.15  # it keeps a right pose right, it cannot find a lost one
                better = small and self.filter._update(then, np.eye(3), error, np.diag([0.05 ** 2, 0.05 ** 2, 0.03 ** 2]))
                if better:
                    self.misfits = 0  # the walls confirm the pose, so a marker that does not fit hangs in the wrong place
                    self.correct(then, better)
                    then = better
        eye = vision.car_to_world(then, (cfg["x"], cfg["y"]))
        a = then[2] + cfg["yaw"] + np.asarray(angles, float)
        r = np.asarray(ranges, float)
        # A mast or cable on the car itself is no obstacle: as one, it would sit inside the body for ever.
        px, py = (np.minimum(r, 99) * f(cfg["yaw"] + np.asarray(angles, float)) for f in (np.cos, np.sin))
        own = (r > 0) & (np.abs(px + cfg["x"]) < self.car["length"] / 2 + 0.02) & (np.abs(py + cfg["y"]) < self.car["width"] / 2 + 0.02)
        r = np.where(own, 0.0, r)
        empty = r if free is None else np.where(own, 0.0, free)

        def cells(d):
            return np.stack([(eye[0] + d * np.cos(a)) / res, (eye[1] + d * np.sin(a)) / res], 1).astype(np.int32)
        reach = np.minimum(empty, cfg["max_range"])
        clear = np.zeros(self.seen.shape, np.uint8)
        # Stop one and a half cells short so a beam never erases the thing it has just hit. A lost Wi-Fi packet
        # leaves a hole in the scan: go back to the sensor there, or the hole would count as free space.
        start = cells(np.zeros(1))[:1]
        ends = np.insert(cells(np.maximum(reach - 1.5 * res, 0.0)), np.flatnonzero(np.abs(np.diff(a)) > 0.1) + 1, start, 0)
        cv2.fillPoly(clear, [np.vstack([start, ends])], 1)
        if cfg.get("blind"):  # nearer than this the floor is below the picture, so a low box there is not seen
            cv2.circle(clear, tuple(map(int, start[0])), math.ceil(cfg["blind"] / res), 0, -1)
        self.seen[clear.astype(bool)] = -np.inf
        for t in self.tracks.items:  # the beams pass right through this person: a false detection, or they left
            spot = cv2.circle(np.zeros_like(clear), self.grid.cell(t["x"], t["y"]), round(0.2 / res), 1, -1)
            t["missed"] += bool(np.all(clear[spot > 0]))
        near = (r > 0.05) & (r < cfg["max_range"])
        cx, cy = cells(np.where(near, r, 0.0))[near].T
        inside = (cx >= 0) & (cx < self.grid.w) & (cy >= 0) & (cy < self.grid.h)
        cx, cy = cx[inside], cy[inside]
        # Something now stands where the beams passed half a second ago: it moves, and may be here before the car can stop.
        if self.past and 0.3 < shot - self.past[0][0] < 1.0:
            close = np.hypot((cx + 0.5) * res - then[0], (cy + 0.5) * res - then[1]) < MOVING_NEAR
            if np.count_nonzero(self.past[0][1][cy[close], cx[close]]) >= 2:
                self.moving_at = shot
        # 15 cm of slack, because the pose is a little off and edges flicker.
        slack = np.ones((7, 7), np.uint8)
        self.past.append((shot, cv2.erode(clear, slack, borderType=cv2.BORDER_CONSTANT, borderValue=0)))
        # A wall, sofa or person already on the map explains the rest. Paths keep `clearance` from those, so
        # anything that sticks out further has to be added.
        new = self.known.dist[cy, cx] > self.car["clearance"]
        self.seen[cy[new], cx[new]] = shot

    def match(self, pose, bx, by):
        """The pose near `pose` at which the scan points (car frame) lie on the map's walls and furniture, or None."""
        x, y, yaw = pose
        for i in range(12):
            c, s = math.cos(yaw), math.sin(yaw)
            rx, ry = c * bx - s * by, s * bx + c * by
            ix = ((x + rx) / self.grid.res).astype(int).clip(0, self.grid.w - 1)
            iy = ((y + ry) / self.grid.res).astype(int).clip(0, self.grid.h - 1)
            d = self.walls[iy, ix]
            ok = d < (0.5 if i < 6 else 0.2)  # what stands further from the map is a person or an unknown thing
            gx, gy = self.slope[0][iy, ix][ok], self.slope[1][iy, ix][ok]
            J = np.stack([gx, gy, gy * rx[ok] - gx * ry[ok]], 1)
            dx, dy, dyaw = np.linalg.solve(J.T @ J + np.eye(3), J.T @ d[ok])
            x, y, yaw = x - dx, y - dy, yaw - dyaw
        return (x, y, yaw) if np.mean(d < 0.1) > 0.6 else None

    def people(self):
        return [t for t in self.tracks.items if t["hits"] >= 2]

    # Decision ----------------------------------------------------------------
    def step(self, now):
        self.trail.append((now, self.pose))
        # Every sighting blocks space at once; people() (two or more sightings) is what gets reported.
        people = [(t["x"], t["y"], 0.25) for t in self.tracks.items]
        self.known.set_obstacles(people)
        self.grid.set_obstacles(people + [(x, y, 0.1) for x, y, _ in self.hits], now - self.seen < 30.0)
        if self.goal is None:
            self.steer = self.throttle = 0
            return 0, 0
        if math.hypot(self.goal[0] - self.pose[0], self.goal[1] - self.pose[1]) < 0.25:
            self.stop("arrived")
            return 0, 0
        if self.filter.lost():
            self.stop("stopped: position lost")
            return 0, 0
        f = self.follower
        # Paths keep the full clearance when planned and are dropped at half of it, so a range reading that
        # moves a few centimetres does not restart the plan. The planner may accept a few tight poses near
        # the start; those only have to stay as clear as they were.
        keep = self.grid.body_radius + self.car["clearance"] / 2
        blocked = f and any(self.grid.body_clearance(p) < (self.need if p[:3] in self.tight else keep)
                            for p in f.remaining()[1:12])
        if (f is None or f.done or blocked) and now - self.last_plan > 0.5:
            self.last_plan = now
            # Plan 15% wider than the tightest turn so the follower has steering left to correct.
            path = nav.plan(self.grid, self.pose, self.goal, 0.85 * self.k_max, self.car["allow_reverse"], shut=self.shut)
            self.tight = {p[:3] for p in path or () if not self.grid.fits(p)}
            self.need = min(self.grid.body_radius, self.grid.body_clearance(self.pose) - 0.01)
            self.follower = nav.Follower(path, self.k_max, self.car["cruise_throttle"], rear=self.grid.rear) if path else None
            self.status, blocked = "driving" if path else "no path, waiting", False
        if self.follower is None or blocked:
            self.steer = self.throttle = 0
            if blocked:
                self.status = "path blocked, replanning"
        else:
            self.steer, self.throttle = self.follower.command(self.pose)
            if self.throttle and ((1 if self.throttle > 0 else -1) in self.shut or not self.clear_ahead()):
                self.follower, self.steer, self.throttle = None, 0, 0  # replan on the next step
                self.status = "obstacle close, replanning"
        if self.throttle:
            least = self.car.get("min_throttle", 0)  # below this the motors do not turn: use only the range above it
            self.throttle = round(math.copysign(least + abs(self.throttle) * (1 - least / 1000), self.throttle))
            waiting = "something moves near, waiting"
            if now - self.moving_at < 0.6:
                self.steer, self.throttle, self.status = 0, 0, waiting
            elif self.status == waiting:
                self.status = "driving"
        if self.throttle * self.rolling < 0:
            self.throttle = 0  # stand still before changing direction: the wheel ticks do not tell which way it rolls
        self.give_up(now)
        return self.steer, self.throttle

    def give_up(self, now):
        """Stop for good, until the operator sends a new command, when blocked or stuck too long."""
        if self.progress is None or math.hypot(self.pose[0] - self.progress[0], self.pose[1] - self.progress[1]) > 0.2:
            self.progress = (*self.pose[:2], now)  # last place it got away from
        if not self.throttle or self.moved_at is None:
            self.moved_at = now
        if now - self.progress[2] > 15.0:
            self.stop("stopped: path blocked")
        elif now - self.moved_at > 3.0:
            self.stop("stopped: wheels not turning")

    def clear_ahead(self, distance=0.25):
        """The next `distance` metres on the commanded arc keep the body clear of everything.

        Already closer than the body radius (after a person stepped near): allowed only if
        the move never gets closer than now, so the car can back or steer away.
        """
        k = -self.steer / 1000 * self.k_max
        d = distance if self.throttle > 0 else -distance
        need = min(self.grid.body_radius, self.grid.body_clearance(self.pose) - 0.01)
        return all(self.grid.body_clearance(p) >= need for p in nav.arc(self.pose, k, d, 5, self.grid.rear))

    def state(self):
        oldest = self.trail[-1][0] - 30.0 if self.trail else -np.inf  # the planner drops hits at the same age
        return {
            "status": self.status, "goal": self.goal_name, "pose": self.pose,
            "steer": self.steer, "throttle": self.throttle, "marker_fixes": self.fixes,
            "position_error": round(2 * math.sqrt(max(self.filter.P[0, 0], self.filter.P[1, 1])), 2),
            "people": [{"id": t["id"], "x": t["x"], "y": t["y"]} for t in self.people()],
            "path": [p[:2] for p in self.follower.remaining()] if self.follower else [],
            "hits": [h[:2] for h in self.hits] + [((x + 0.5) * self.grid.res, (y + 0.5) * self.grid.res)
                                                  for y, x in np.argwhere(self.seen > oldest).tolist()],
        }
