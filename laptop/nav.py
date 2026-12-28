"""Room map, car-shaped path planning, path following and dead reckoning.

World frame: metres, x right, y up, yaw counter-clockwise from +x.
Car frame: x forward, y left, origin at the car's centre. Steering command: +1000 is full right.
The wheels roll without sideways slip at the rear axle, half a wheelbase behind that origin, so
every motion is computed there and shifted back (treating the centre as the rolling point puts
the car about 0.2 m off after a 90 degree turn).
"""
import heapq
import json
import math
from pathlib import Path

import cv2
import numpy as np

ROOM = Path(__file__).with_name("room.json")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def load_room(path=ROOM):
    room = json.loads(Path(path).read_text())
    for place in room["places"].values():
        place[2] = math.radians(place[2])
    for m in room["markers"]:
        m["yaw"] = math.radians(m["yaw"])
    for sensor in [*room["car"]["range_sensors"].values(), *(room[k] for k in ("lidar", "iphone") if k in room)]:
        sensor["yaw"] = math.radians(sensor["yaw"])
    return room


class Grid:
    """Static walls and furniture, plus obstacles seen at runtime, inflated by the car radius."""

    def __init__(self, room):
        self.res = room["resolution"]
        self.w, self.h = (round(s / self.res) for s in room["size"])
        self.static = np.zeros((self.h, self.w), np.uint8)
        self.static[[0, -1], :] = self.static[:, [0, -1]] = 1
        for f in room["furniture"]:
            (x0, y0), (x1, y1) = self.cell(*f["min"]), self.cell(*f["max"])
            self.static[y0:y1 + 1, x0:x1 + 1] = 1
        car = room["car"]
        self.rear = car["wheelbase"] / 2
        # The body is two circles, one ahead of and one behind the centre; together they cover its rectangle.
        self.body_offset, self.body_radius = car["body_offset"], car["body_radius"]
        r = math.ceil((self.body_radius + car["clearance"]) / self.res)
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        self.set_obstacles([])

    def cell(self, x, y):
        return (min(self.w - 1, max(0, int(x / self.res))), min(self.h - 1, max(0, int(y / self.res))))

    def set_obstacles(self, circles, cells=None):
        """circles: [(x, y, radius)] seen this cycle (people, range-sensor hits); cells: grid mask of LiDAR hits."""
        raw = self.static.copy() if cells is None else self.static | cells.astype(np.uint8)
        for x, y, rad in circles:
            cv2.circle(raw, self.cell(x, y), max(1, round(rad / self.res)), 1, -1)
        self.blocked = cv2.dilate(raw, self.kernel).astype(bool)  # planning: body plus clearance
        # Metres from each cell to the nearest obstacle cell.
        self.dist = cv2.distanceTransform((1 - raw).astype(np.uint8), cv2.DIST_L2, 5) * self.res

    def body(self, pose):
        """Centres of the two circles that cover the car."""
        c, s = self.body_offset * math.cos(pose[2]), self.body_offset * math.sin(pose[2])
        return (pose[0] + c, pose[1] + s), (pose[0] - c, pose[1] - s)

    def fits(self, pose):
        """The whole car at this pose keeps the planning clearance."""
        return all(self.free(x, y) for x, y in self.body(pose))

    def body_clearance(self, pose):
        """Metres from the nearer body circle's centre to the nearest obstacle."""
        return min(self.clearance(x, y) for x, y in self.body(pose))

    def clearance(self, x, y):
        if not (0 <= x < self.w * self.res and 0 <= y < self.h * self.res):
            return 0.0
        cx, cy = self.cell(x, y)
        return float(self.dist[cy, cx])

    def free(self, x, y):
        if not (0 <= x < self.w * self.res and 0 <= y < self.h * self.res):
            return False
        cx, cy = self.cell(x, y)
        return not self.blocked[cy, cx]

    def distance_to(self, goal, tol=0.0):
        """8-connected cost-to-goal over free cells; the planner's heuristic. Within tol metres counts as there."""
        dist = np.full((self.h, self.w), np.inf)
        gx, gy = self.cell(*goal)
        y, x = np.mgrid[:self.h, :self.w]
        near = (np.hypot((x + 0.5) * self.res - goal[0], (y + 0.5) * self.res - goal[1]) < tol) & ~self.blocked
        near[gy, gx] = True
        dist[near] = 0
        queue = [(0.0, x, y) for y, x in np.argwhere(near).tolist()]
        steps = [(dx, dy, math.hypot(dx, dy) * self.res) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]
        while queue:
            d, x, y = heapq.heappop(queue)
            if d > dist[y, x]:
                continue
            for dx, dy, c in steps:
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.w and 0 <= ny < self.h and not self.blocked[ny, nx] and d + c < dist[ny, nx]:
                    dist[ny, nx] = d + c
                    heapq.heappush(queue, (d + c, nx, ny))
        return dist


def shift(pose, forward):
    """The point `forward` metres ahead of pose, with the same heading."""
    return (pose[0] + forward * math.cos(pose[2]), pose[1] + forward * math.sin(pose[2]), *pose[2:])


def arc(pose, curvature, length, steps, rear=0.0):
    """Centre poses along a constant-curvature move of the rear axle; negative length drives backwards."""
    x, y, yaw = shift(pose, -rear)
    out = []
    for i in range(1, steps + 1):
        s = length * i / steps
        if abs(curvature) < 1e-9:
            out.append((x + s * math.cos(yaw), y + s * math.sin(yaw), yaw))
        else:
            th = yaw + s * curvature
            out.append((x + (math.sin(th) - math.sin(yaw)) / curvature,
                        y - (math.cos(th) - math.cos(yaw)) / curvature, th))
    return [shift(p, rear) for p in out]


def plan(grid, start, goal, k_max, allow_reverse=True, step=0.2, headings=24, goal_tol=0.15,
         max_nodes=4000, escape=0.8, shut=()):
    """Hybrid A*: arcs at -k_max, 0, +k_max, forward and (costlier) reverse.

    Within `escape` metres of the start the car may be inside the planning margin, as long as the
    body itself stays clear, or gets no closer than it already is. That lets it leave a tight spot.
    `shut` holds directions (1, -1) the car may not start with, because a range sensor blocks them.
    Returns [(x, y, yaw, direction)] from start to goal, or None. Goal heading is ignored.
    max_nodes keeps a failed search under half a second: the server neither steers nor listens meanwhile.
    """
    h = grid.distance_to(goal[:2], goal_tol)
    y, x = np.mgrid[:grid.h, :grid.w]
    around = np.hypot((x + 0.5) * grid.res - start[0], (y + 0.5) * grid.res - start[1]) < escape
    if not np.isfinite(h[around]).any():
        return None  # not even a point could get there

    def heuristic(p):
        cx, cy = grid.cell(p[0], p[1])
        return h[cy, cx] if math.isfinite(h[cy, cx]) else math.hypot(p[0] - goal[0], p[1] - goal[1]) + 1.0

    need = min(grid.body_radius + 0.03, grid.body_clearance(start) - 0.01)
    blocked, res, w, hh = grid.blocked.tobytes(), grid.res, grid.w, grid.h

    # Every move is the same few points relative to the car, so work them out once.
    moves = []
    for d in (1, -1) if allow_reverse else (1,):
        for k in (-k_max, 0.0, k_max):
            samples = arc((0.0, 0.0, 0.0), k, d * step, 4, grid.rear)
            moves.append((d, k, samples, [xy for p in samples for xy in grid.body(p)]))

    def clear(x, y, c, s, body):
        for bx, by in body:
            px, py = x + c * bx - s * by, y + s * bx + c * by
            if px < 0 or py < 0:
                return False
            cx, cy = int(px / res), int(py / res)
            if cx >= w or cy >= hh or blocked[cy * w + cx]:
                return False
        return True

    def key(p):
        cx, cy = grid.cell(p[0], p[1])
        return cx, cy, round(wrap(p[2]) / (2 * math.pi / headings)) % headings

    start = (start[0], start[1], start[2])
    came = {key(start): (None, start, 1)}
    cost = {key(start): 0.0}
    queue = [(heuristic(start), 0.0, start, 1)]
    expanded = 0
    while queue and expanded < max_nodes:
        _, g, pose, direction = heapq.heappop(queue)
        k0 = key(pose)
        if g > cost[k0] + 1e-9:
            continue
        expanded += 1
        if math.hypot(pose[0] - goal[0], pose[1] - goal[1]) < goal_tol:
            path, k = [], k0
            while k is not None:
                parent, p, d = came[k]
                path.append((*p, d))
                k = parent
            return path[::-1]
        x, y, yaw = pose
        c0, s0 = math.cos(yaw), math.sin(yaw)
        near = math.hypot(x - start[0], y - start[1]) < escape
        for d, k, samples, body in moves:
            if d in shut and pose == start:
                continue
            if not clear(x, y, c0, s0, body):
                if not near or any(grid.body_clearance((x + c0 * p[0] - s0 * p[1], y + s0 * p[0] + c0 * p[1], yaw + p[2])) < need
                                   for p in samples):
                    continue
            p = samples[-1]
            nxt = (x + c0 * p[0] - s0 * p[1], y + s0 * p[0] + c0 * p[1], yaw + p[2])
            c = g + step * (1.0 if d > 0 else 2.5) + (0.05 if k else 0) + (0.5 if d != direction else 0)
            nk = key(nxt)
            if c < cost.get(nk, math.inf):
                cost[nk] = c
                came[nk] = (k0, nxt, d)
                heapq.heappush(queue, (c + heuristic(nxt), c, nxt, d))
    return None


def segments(path):
    """Split a planned path where the driving direction changes."""
    out, cur = [], [path[0]]
    for p in path[1:]:
        if p[3] != cur[-1][3] and len(cur) > 1:
            out.append(cur)
            cur = [cur[-1][:3] + (p[3],)]
        cur.append(p)
    out.append(cur)
    return out


class Follower:
    """Pure pursuit of the rear axle along each segment in turn."""

    def __init__(self, path, k_max, cruise, lookahead=0.35, end_tol=0.15, rear=0.0):
        self.path = segments(path)
        self.rear = rear
        self.segs = [[shift(p, -rear) for p in s] for s in self.path]
        self.k_max, self.cruise, self.lookahead, self.end_tol = k_max, cruise, lookahead, end_tol
        self.seg, self.idx = 0, 0

    @property
    def done(self):
        return self.seg >= len(self.segs)

    def remaining(self):
        """Centre poses still ahead of the car."""
        ahead = [p for s in self.path[self.seg:] for p in s]
        return ahead[self.idx:]

    def command(self, pose):
        """Returns (steer, throttle) in -1000..1000."""
        return self._command(shift(pose, -self.rear))

    def _command(self, pose):
        while not self.done:
            seg = self.segs[self.seg]
            end = seg[-1]
            if math.hypot(end[0] - pose[0], end[1] - pose[1]) < self.end_tol:
                self.seg, self.idx = self.seg + 1, 0
                continue
            break
        if self.done:
            return 0, 0
        seg = self.segs[self.seg]
        direction = seg[-1][3]
        # Advance along the segment to the closest point, then look ahead.
        best = min(range(self.idx, len(seg)), key=lambda i: math.hypot(seg[i][0] - pose[0], seg[i][1] - pose[1]))
        self.idx = best
        end = seg[-1]
        ahead = (end[0] - pose[0]) * math.cos(pose[2]) + (end[1] - pose[1]) * math.sin(pose[2])
        if best == len(seg) - 1 and ahead * direction <= 0:  # drove past the segment end
            self.seg, self.idx = self.seg + 1, 0
            return self._command(pose)
        target = seg[-1]
        for p in seg[best:]:
            if math.hypot(p[0] - pose[0], p[1] - pose[1]) >= self.lookahead:
                target = p
                break
        dx, dy = target[0] - pose[0], target[1] - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        fx, fy = c * dx + s * dy, -s * dx + c * dy
        k = 2 * fy / max(fx * fx + fy * fy, 1e-6)
        k = max(-self.k_max, min(self.k_max, k))
        left = math.hypot(seg[-1][0] - pose[0], seg[-1][1] - pose[1])
        # In a turn the nose sweeps over floor the camera has not looked at, so leave room to stop.
        speed = self.cruise * (0.6 if left < 0.5 or abs(k) > 0.4 * self.k_max else 1.0)
        return round(-k / self.k_max * 1000), round(direction * speed)


def advance(pose, distance, yaw_delta, rear=0.0):
    """Dead reckoning step of the rear axle using the midpoint heading; pose is the car's centre."""
    x, y, yaw = shift(pose, -rear)
    mid = yaw + yaw_delta / 2
    return shift((x + distance * math.cos(mid), y + distance * math.sin(mid), wrap(yaw + yaw_delta)), rear)


class Filter:
    """How sure the car is of its pose: a Kalman filter over (x, y, heading).

    Driving adds doubt, wall markers remove it. A marker's range and bearing are precise, so
    seeing it from two spots also pins down the heading, which a single sighting cannot.
    """

    def __init__(self, position_sigma=0.25, heading_sigma=0.17):
        self.P = np.diag([position_sigma ** 2, position_sigma ** 2, heading_sigma ** 2])
        self.rolled = True  # since a marker's facing angle was last used

    def moved(self, old, new, distance):
        F = np.array([[1, 0, old[1] - new[1]], [0, 1, new[0] - old[0]], [0, 0, 1.0]])
        d = abs(distance)
        self.rolled = self.rolled or d > 0
        turn = abs(wrap(new[2] - old[2]))
        self.P = F @ self.P @ F.T + np.diag([0.002 * d, 0.002 * d, 0.001 * d + 0.0004 * turn + 2e-6])

    def _update(self, pose, H, error, R):
        """Returns the corrected pose, or None when the reading does not fit (over 4 sigma)."""
        S = H @ self.P @ H.T + R
        if error @ np.linalg.solve(S, error) > 16:
            return None
        K = self.P @ H.T @ np.linalg.inv(S)
        dx = K @ error
        self.P = (np.eye(3) - K @ H) @ self.P
        # Repeated pictures share the same lens and marker-placement errors, so never claim better than this.
        self.P += np.diag(np.maximum(0, [0.03 ** 2, 0.03 ** 2, 0.02 ** 2] - np.diag(self.P)))
        return pose[0] + dx[0], pose[1] + dx[1], wrap(pose[2] + dx[2])

    def marker(self, pose, marker, seen, seen_yaw):
        """seen: the marker's position in the car frame; seen_yaw: car heading its facing angle implies."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = marker["x"] - pose[0], marker["y"] - pose[1]
        hx, hy = c * dx + s * dy, -s * dx + c * dy
        dist, bearing = math.hypot(*seen), math.atan2(seen[1], seen[0])
        u = np.array([[math.cos(bearing), -math.sin(bearing)], [math.sin(bearing), math.cos(bearing)]])
        R = u @ np.diag([(0.02 + 0.03 * dist) ** 2, (0.01 + 0.015 * dist) ** 2]) @ u.T
        better = self._update(pose, np.array([[-c, -s, hy], [s, -c, -hx]]), np.array([seen[0] - hx, seen[1] - hy]), R)
        if better is None:
            return None
        if not self.rolled:  # parked: the facing angle is wrong the same way in every picture
            return better
        self.rolled = False
        error = np.array([wrap(seen_yaw - better[2])])
        return self._update(better, np.array([[0, 0, 1.0]]), error, np.array([[0.25 ** 2]])) or better

    def lost(self):
        return max(self.P[0, 0], self.P[1, 1]) > 0.4 ** 2 or self.P[2, 2] > 0.3 ** 2


class Tracks:
    """Merges repeated sightings of the same person.

    A person stays on the map while out of view; one is dropped only after the camera
    looks at the spot `misses` times without seeing anyone there.
    """

    def __init__(self, gate=0.7, misses=5):
        self.gate, self.misses, self.items, self.next_id = gate, misses, [], 1

    def update(self, points, now, visible=lambda x, y: False):
        matched = set()
        for x, y in points:
            near = min(self.items, key=lambda t: math.hypot(t["x"] - x, t["y"] - y), default=None)
            if near and math.hypot(near["x"] - x, near["y"] - y) < self.gate:
                near["x"] += 0.5 * (x - near["x"])
                near["y"] += 0.5 * (y - near["y"])
                near["seen"], near["hits"], near["missed"] = now, near["hits"] + 1, 0
            else:
                near = {"id": self.next_id, "x": x, "y": y, "seen": now, "hits": 1, "missed": 0}
                self.items.append(near)
                self.next_id += 1
            matched.add(id(near))
        for t in self.items:
            if id(t) not in matched and visible(t["x"], t["y"]):
                t["missed"] += 1
        self.items = [t for t in self.items if t["missed"] < self.misses]
        return self.items
