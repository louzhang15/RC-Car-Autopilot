"""Laptop autopilot checks without hardware.

    .venv/Scripts/python -m pytest tests/test_laptop.py

The simulated drives use the compiled ESP32 decoder when build/receiver-test.exe exists
(see controller/README.md); otherwise they apply the pilot's commands directly.
"""
import asyncio
import copy
import json
import math
import random
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "laptop"))
import lidar  # noqa: E402
import link  # noqa: E402
import nav  # noqa: E402
import sim  # noqa: E402
import vision  # noqa: E402
from mission import Mission  # noqa: E402
from pilot import Pilot  # noqa: E402
from test_lidar import packet  # noqa: E402

ROOM = nav.load_room()
RECEIVER = next((p for p in (ROOT / "build" / "receiver-test.exe", ROOT / "build" / "receiver-test") if p.exists()), None)


def test_command_line_matches_decoder_format():
    assert link.command_line(65537, -1500, 400) == "V2,1,-1000,400,1"
    assert link.parse_telemetry("T,HINT,-20,300,1234,450,-1,700,-2,9000") == {
        "event": "HINT", "steer": -20, "throttle": 300, "ticks": 1234,
        "ranges": {"front": 450, "rear": -1, "left": 700, "right": -2}, "yaw": math.pi / 2}
    assert link.parse_telemetry("T,HINT,-20,300,1234,450,-1,-1,-1,-")["yaw"] is None
    assert link.parse_telemetry("T,HINT,x,0,0,0,0,0,0,0") is None
    assert link.parse_telemetry("T,HINT,0,0,0,0,0") is None


def test_floor_projection_round_trip():
    cam = vision.Camera(ROOM["camera"], 480, 640)
    for p in [(1.0, 0.0), (2.0, 0.5), (0.8, -0.3)]:
        u, v = cam.pixel((*p, 0.0))
        q = cam.floor_point(u, v)
        assert math.hypot(q[0] - p[0], q[1] - p[1]) < 1e-6


def test_marker_detected_in_a_real_image_and_gives_pose():
    cam = vision.Camera(ROOM["camera"], 480, 640)
    marker = ROOM["markers"][1]  # on the east wall, facing west
    pose = (4.6, 2.3, 0.1)
    corners = [cam.pixel((*vision.world_to_car(pose, c[:2]), c[2])) for c in
               vision.marker_corners_world(marker, ROOM["marker_size"])]
    # Draw the marker where the camera would see it, then find it again with OpenCV.
    tag = cv2.aruco.generateImageMarker(vision.ARUCO, marker["id"], 120)
    tag = cv2.copyMakeBorder(tag, 20, 20, 20, 20, cv2.BORDER_CONSTANT, value=255)
    src = np.float32([[20, 20], [140, 20], [140, 140], [20, 140]])
    H = cv2.getPerspectiveTransform(src, np.float32(corners))
    img = cv2.warpPerspective(tag, H, (480, 640), borderValue=200)
    found = vision.detect_markers(img)
    assert marker["id"] in found
    seen, marker_yaw = vision.locate_marker(cam, found[marker["id"]], marker, ROOM["marker_size"])
    assert math.dist(seen, vision.world_to_car(pose, (marker["x"], marker["y"]))) < 0.05
    assert abs(nav.wrap(marker_yaw - pose[2])) < math.radians(8)


def test_person_box_lands_where_the_person_stands():
    cam = vision.Camera(ROOM["camera"], 480, 640)
    pose = (1.0, 1.0, 0.3)
    person = (3.0, 1.8)
    foot = vision.world_to_car(pose, person)
    u, v = cam.pixel((*foot, 0.0))
    (p,) = vision.people_on_floor(cam, pose, [(u - 20, 50, u + 20, v)])
    assert math.hypot(p[0] - person[0], p[1] - person[1]) < 0.01


def test_planner_avoids_people_and_respects_turning_radius():
    grid = nav.Grid(ROOM)
    grid.set_obstacles([(3.0, 1.0, 0.25)])
    k = 0.85 / ROOM["car"]["min_turn_radius"]
    path = nav.plan(grid, (0.6, 0.6, 0.0), (5.2, 3.3), k)
    assert path and math.hypot(path[-1][0] - 5.2, path[-1][1] - 3.3) < 0.2
    for a, b in zip(path, path[1:]):
        assert grid.fits(b)
        assert abs(nav.wrap(b[2] - a[2])) <= k * 0.2 + 1e-6  # one 0.2 m step at most at full lock
    assert min(math.hypot(p[0] - 3.0, p[1] - 1.0) for p in path) > 0.5


def test_planner_reaches_a_goal_with_a_person_beside_it_and_gives_up_fast():
    """Both cases used to search 8000 positions, 0.8 s in which the server sends the car nothing."""
    grid, goal = nav.Grid(ROOM), ROOM["places"]["Inspection Point"]
    grid.set_obstacles([(4.45, 0.63, 0.25)])
    assert not grid.free(*goal[:2])  # the person's margin covers the goal itself, not the 15 cm around it
    path = nav.plan(grid, (3.1, 0.77, 0.23), goal, 0.85 / ROOM["car"]["min_turn_radius"], max_nodes=1000)
    assert path and math.hypot(path[-1][0] - goal[0], path[-1][1] - goal[1]) < 0.15
    grid.set_obstacles([(*goal[:2], 0.5)])  # someone stands on the goal
    assert nav.plan(grid, (3.1, 0.77, 0.23), goal, 0.85 / ROOM["car"]["min_turn_radius"], max_nodes=0) is None


def test_car_centre_swings_out_like_a_real_car():
    # The rear axle rolls a quarter circle of radius 1; the centre is half a wheelbase ahead of it.
    pose = (0.15, 0.0, 0.0)
    for _ in range(100):
        pose = nav.advance(pose, math.pi / 200, math.pi / 200, 0.15)
    assert math.dist(pose[:2], (1.0, 1.15)) < 0.01
    assert math.dist(nav.arc((0.15, 0.0, 0.0), 1.0, math.pi / 2, 1, 0.15)[-1][:2], (1.0, 1.15)) < 1e-9


def test_people_are_visible_at_the_configured_camera_tilt():
    world = sim.World(ROOM, [])
    assert world.visible_height((2.0, 0.0)) > 0.8  # feet to hips; a 15 degree tilt fails this: it only shows shins
    assert world.visible_height((ROOM["camera"]["nearest_person"], 0.0)) > 0.8


def test_late_camera_picture_is_read_against_the_pose_it_was_taken_from():
    p = Pilot(ROOM, (2.0, 0.5, 0.0))
    cam = vision.Camera(ROOM["camera"], 640, 480)
    person = (4.2, 0.6)
    u, v = cam.pixel((*vision.world_to_car(p.pose, person), 0.0))
    p.step(0.0)
    p.on_motion(0.5, 0.4)
    p.step(1.0)
    p.on_camera(cam, [(u - 20, 50, u + 20, v)], {}, 0.0)
    (t,) = p.tracks.items
    assert math.dist((t["x"], t["y"]), person) < 0.02


def test_filter_reports_a_lost_position():
    p = Pilot(ROOM)
    p.go("B")
    for i in range(2000):
        p.on_motion(0.05, 0.0)
        p.pose = (3.0, 1.0, 0.0)
        p.step(i * 0.05)
        if p.goal is None:
            break
    assert p.status == "stopped: position lost"


def test_person_stepping_in_front_is_never_hit():
    for seed in range(1, 7):
        def step_in(world, t):
            if not world.stepped and world.v > 0.3 and t > 3:
                x, y = vision.car_to_world(world.pose, (ROOM["car"]["length"] / 2 + 0.2 + 0.45, 0.0))
                if not world.solid(x, y):
                    world.people.append((x, y))
                    world.stepped = True
        sim.World.stepped = False
        world, _, log = sim.run(ROOM, [(4.4, 0.6)], ["B"], seed, limit=40, event=step_in)
        assert world.stepped and not world.collided, (seed, log)


def test_goal_walled_off_gives_up_instead_of_waiting_forever():
    world, pilot, log = sim.run(ROOM, [(4.2, 3.6), (4.2, 3.1), (4.3, 2.6), (4.6, 2.3), (5.1, 2.2), (5.6, 2.2)], ["B"], 1)
    assert not world.collided and log[0][1].startswith("stopped: ") and log[0][2] < 115, log


@pytest.mark.parametrize("seed", [2, 5])
def test_simulated_mission_a_to_b_and_home(seed):
    world, pilot, log = sim.run(ROOM, sim.DEFAULT_PEOPLE, ["B", "Home"], seed, str(RECEIVER) if RECEIVER else None)
    assert [status for _, status, _ in log] == ["arrived", "arrived"], log
    assert not world.collided
    # The camera never looks at some people on some routes; whoever it reports must really be there.
    found = pilot.people()
    assert len(found) >= 2
    assert all(min(math.hypot(t["x"] - x, t["y"] - y) for x, y in sim.DEFAULT_PEOPLE) < 0.4 for t in found), found
    assert math.hypot(world.pose[0] - pilot.pose[0], world.pose[1] - pilot.pose[1]) < 0.2


def test_simulated_runs_never_touch_anything():
    for seed in range(1, 13):
        world, _, log = sim.run(ROOM, sim.DEFAULT_PEOPLE, ["B", "Home"], seed)
        assert not world.collided and [s for _, s, _ in log] == ["arrived", "arrived"], (seed, log)


@pytest.mark.parametrize("seeds", [range(0, 9), range(9, 17), range(17, 25)])
def test_random_rooms_never_touch_anyone(seeds):
    """Three people at random spots the car does not know about, on the whole inspection route."""
    arrived = legs = 0
    for seed in seeds:
        rng, grid, people = random.Random(1000 + seed), nav.Grid(ROOM), []
        while len(people) < 3:
            x, y = rng.uniform(0.3, 5.7), rng.uniform(0.3, 3.7)
            if grid.clearance(x, y) > 0.2 and all(math.hypot(x - p[0], y - p[1]) > 0.8 for p in ROOM["places"].values()):
                people.append((x, y))
        world, _, log = sim.run(ROOM, people, ["Inspection Point", "B", "Home"], seed)
        assert not world.collided, (seed, people, log)
        assert all(s == "arrived" or s.startswith("stopped: ") for _, s, _ in log), (seed, log)
        arrived, legs = arrived + sum(s == "arrived" for _, s, _ in log), legs + len(log)
    assert arrived > 0.85 * legs  # some rooms are truly blocked; there the car must stop and say so


SPINNING = {"x": 0.0, "y": 0.0, "yaw": 0.0, "fov_deg": 360, "rays": 360, "max_range": 6.0}  # a 2D LiDAR on the deck
PHONE = ROOM["iphone"]  # an iPhone Pro looking forward: 44 degrees, 3 m


def with_boxes(lidar, boxes):
    """The real room: boxes the pilot has no map of, and the given LiDAR (None: no LiDAR)."""
    known, real = copy.deepcopy(ROOM), copy.deepcopy(ROOM)
    for room in (known, real):
        room.pop("lidar", None) if lidar is None else room.update(lidar=dict(lidar))
    real["furniture"] += [{"name": "box", "min": [x, y], "max": [x + 0.4, y + 0.4]} for x, y in boxes]
    return real, known


@pytest.mark.parametrize("lidar", [SPINNING, PHONE])
def test_lidar_drives_around_a_box_that_is_not_on_the_map(lidar):
    real, known = with_boxes(lidar, [(1.7, 1.0)])  # across the straight line from Home to B
    for seed in (1, 2, 3):
        world, pilot, log = sim.run(real, [], ["B", "Home"], seed, known=known)
        assert not world.collided and [s for _, s, _ in log] == ["arrived", "arrived"], (seed, log)
        box = [(x, y) for x, y in pilot.state()["hits"] if 1.6 < x < 2.2 and 0.9 < y < 1.5]
        assert box, "the box never reached the map"


def test_lidar_forgets_what_has_moved_away():
    known = copy.deepcopy(ROOM)
    known["lidar"] = dict(SPINNING)
    world, pilot = sim.World(known, [(2.0, 0.6)]), Pilot(known)
    pilot.on_scan(*world.scan(), 0.0)
    assert any(math.hypot(x - 2.0, y - 0.6) < 0.3 for x, y in pilot.state()["hits"])
    world.people.clear()
    pilot.on_scan(*world.scan(), 0.1)
    assert not pilot.state()["hits"]


def watch(world, pilot, pictures, start=0.0):
    for i in range(pictures):
        pilot.step(start + 0.1 * i)
        boxes, markers = world.camera()
        assert markers
        pilot.on_camera(world.cam, boxes, markers, start + 0.1 * i)


def test_a_car_that_was_pushed_stops_instead_of_driving_on_a_wrong_position():
    pose = (4.0, 2.5, 0.0)  # 2 m in front of marker 1
    world, pilot = sim.World(ROOM, [], start=pose), Pilot(ROOM, pose)
    watch(world, pilot, 20)
    world.pose = (4.0, 2.5, math.radians(15))  # someone's foot; neither the wheels nor the gyro noticed
    pilot.go("Home")
    watch(world, pilot, 12, 2.0)
    assert pilot.status == "stopped: position lost"


def test_a_parked_car_does_not_drift():
    """A marker's facing angle is read wrong the same way in every picture, so 300 pictures are no better than one."""
    pose = (3.0, 3.3, 0.0)  # 3 m from marker 1 and 0.8 m to its side
    for seed in range(5):
        world, pilot = sim.World(ROOM, [], start=pose, seed=seed), Pilot(ROOM, pose)
        watch(world, pilot, 300)
        assert math.hypot(pilot.pose[0] - pose[0], pilot.pose[1] - pose[1]) < 0.2, (seed, pilot.pose)
        assert abs(math.degrees(pilot.pose[2])) < 5, (seed, pilot.pose)


@pytest.mark.parametrize("order", [1, -1])  # POST /scan may send either way round
def test_a_hole_in_the_scan_does_not_erase_a_person(order):
    """One lost Wi-Fi packet is five LD19 packets, 48 degrees of the circle."""
    known = copy.deepcopy(ROOM)
    known["lidar"] = dict(SPINNING)
    world, pilot = sim.World(known, [(1.7, 0.9)], start=(0.8, 0.9, 0.0)), Pilot(known, (0.8, 0.9, 0.0))
    angles, ranges = world.scan()
    pilot.on_scan(angles, ranges, 0.0)
    before = pilot.state()["hits"]
    kept = np.abs(angles) > math.radians(24)
    pilot.on_scan(angles[kept][::order], ranges[kept][::order], 0.1)
    assert before and pilot.state()["hits"] == before


def beside(room, lidar, pose):
    room = copy.deepcopy(room)
    room["lidar"] = dict(lidar)
    return room, Pilot(room, pose)


def test_phone_does_not_erase_a_low_box_it_can_no_longer_see():
    room, pilot = beside(ROOM, PHONE, (0.8, 0.9, 0.0))
    angles = np.linspace(-0.38, 0.38, 64)
    pilot.on_scan(angles, 0.35 / np.cos(angles), 0.0)  # a low box 35 cm ahead of the lens
    before = pilot.state()["hits"]
    pilot.on_scan(angles, np.full(64, np.inf), 0.1)  # too near to be in the picture now
    assert before and pilot.state()["hits"] == before


def test_phone_sees_that_someone_has_left():
    """The app paints open floor beyond 3 m and "no reading" alike, so such a ray has no range, only a free distance."""
    room, pilot = beside(ROOM, PHONE, (0.8, 0.9, 0.0))
    angles = np.linspace(-0.38, 0.38, 64)
    person = np.abs(angles) < 0.2
    pilot.on_scan(angles, np.where(person, 1.2, 0.0), 0.0, np.where(person, 1.2, 2.5))
    assert pilot.state()["hits"]
    pilot.on_scan(angles, np.zeros(64), 0.1, np.full(64, 2.5))
    assert not pilot.state()["hits"]


def drive_past(people, seconds=2.0):
    """The pilot drives for some seconds while `people(t)` says who stands where. Returns the throttle of every step."""
    room, pilot = beside(ROOM, SPINNING, (0.8, 0.9, 0.0))
    world, out = sim.World(room, [], start=(0.8, 0.9, 0.0)), []
    pilot.go("Inspection Point")
    for i in range(round(seconds / 0.1)):
        world.people = people(i * 0.1)
        pilot.on_scan(*world.scan(), i * 0.1)
        out.append(pilot.step(i * 0.1)[1])
    return out, pilot


def test_car_waits_while_someone_walks_near_and_only_then():
    walking, pilot = drive_past(lambda t: [(0.4 + 0.8 * t, 2.0)])  # past the car, 1.1 m beside its path
    assert walking[0] and walking[-3:] == [0, 0, 0] and pilot.status == "something moves near, waiting"
    standing, _ = drive_past(lambda t: [(1.7, 1.6)])
    assert all(standing)


def test_lidar_removes_a_person_the_camera_only_imagined():
    room, pilot = beside(ROOM, SPINNING, (0.8, 0.9, 0.0))
    world = sim.World(room, [(1.8, 0.4)], start=(0.8, 0.9, 0.0))
    pilot.tracks.update([(1.8, 0.4), (1.8, 1.2)], 0.0)  # the second one is not there
    for i in range(10):
        pilot.on_scan(*world.scan(), i * 0.1)
    pilot.on_camera(world.cam, [], {}, 1.0)
    assert [(t["x"], t["y"]) for t in pilot.tracks.items] == [(1.8, 0.4)]


def test_car_stands_still_before_it_changes_direction():
    """The wheel ticks carry no sign, so a car that still rolls forward after a reverse command would count backwards."""
    pilot = Pilot(ROOM, (2.0, 0.8, 0.0))
    pilot.go("Home")
    pilot.step(0.0)
    pilot.follower.command = lambda pose: (0, -300)
    pilot.on_motion(0.02, 0.0, 0.05)
    assert pilot.step(0.05)[1] == 0
    pilot.on_motion(0.0, 0.0, 0.1)
    assert pilot.step(0.1)[1] == -300


def test_least_throttle_that_turns_the_motors_is_respected():
    room = copy.deepcopy(ROOM)
    room["car"]["min_throttle"] = 400
    pilot = Pilot(room)
    pilot.go("Inspection Point")
    assert pilot.step(0.0)[1] in (580, 700)  # 300 (in a turn) and 500 (cruise) of the range above 400


def test_lidar_keeps_the_pose_right_without_any_marker():
    room, pilot = beside(ROOM, SPINNING, (0.8, 0.9, 0.0))
    world = sim.World(room, [], start=(0.8, 0.9, 0.0))
    pilot.pose = (0.9, 0.8, 0.1)  # 14 cm and 6 degrees off
    for i in range(20):
        pilot.on_scan(*world.scan(), i * 0.1)
        pilot.step(i * 0.1)
    assert math.dist(pilot.pose[:2], world.pose[:2]) < 0.05 and abs(pilot.pose[2]) < 0.03
    pilot.pose = lost = (3.0, 2.0, 1.5)  # a scan that does not fit the map changes nothing
    pilot.trail.clear()
    pilot.on_scan(*world.scan(), 3.0)
    assert pilot.pose == lost


def test_a_marker_in_the_wrong_place_is_ignored_while_the_walls_fit():
    pose = (4.0, 2.5, 0.0)  # 2 m in front of marker 1
    room = copy.deepcopy(ROOM)
    next(m for m in room["markers"] if m["id"] == 1)["y"] += 0.5  # what room.json says; it really hangs 0.5 m further
    world, pilot = sim.World(ROOM, [], start=pose), Pilot(room, pose)
    pilot.filter.P = np.diag([0.05, 0.05, 0.03]) ** 2  # sure of its pose after some driving
    pilot.go("Home")
    for i in range(30):
        pilot.on_scan(*world.scan(), i * 0.1)
        boxes, markers = world.camera()
        assert 1 in markers
        pilot.on_camera(world.cam, boxes, {1: markers[1]}, i * 0.1)
    assert pilot.goal is not None and math.dist(pilot.pose[:2], pose[:2]) < 0.1


def test_dashboard_drops_a_hit_when_the_planner_does():
    room, pilot = beside(ROOM, SPINNING, (0.8, 0.9, 0.0))
    pilot.on_scan([-0.1, 0.0, 0.1], [1.0, 1.0, 1.0], 0.0)
    pilot.step(29.0)
    assert pilot.state()["hits"]
    pilot.step(31.0)
    assert not pilot.state()["hits"]


def test_lidar_ignores_the_car_itself():
    room, pilot = beside(ROOM, SPINNING, (0.8, 0.9, 0.0))
    angles, ranges = sim.World(room, [], start=(0.8, 0.9, 0.0)).scan()
    ranges[np.abs(angles) < 0.2] = 0.08  # the camera mast stands in the LiDAR's plane
    pilot.on_scan(angles, ranges, 0.0)
    pilot.step(0.0)
    assert not pilot.state()["hits"] and pilot.grid.body_clearance(pilot.pose) > 0.3


def test_lidar_keeps_a_box_that_stands_against_the_sofa():
    real = copy.deepcopy(ROOM)
    real["furniture"].append({"name": "box", "min": [1.0, 2.92], "max": [1.4, 3.1]})  # 18 cm deep
    pose = (1.2, 1.8, math.pi / 2)
    room, pilot = beside(ROOM, SPINNING, pose)
    real["lidar"] = dict(SPINNING)
    pilot.on_scan(*sim.World(real, [], start=pose).scan(), 0.0)
    assert any(1.0 <= x <= 1.4 and 2.85 < y < 3.0 for x, y in pilot.state()["hits"])


def test_a_blind_lidar_does_not_count_as_a_fresh_scan():
    import server
    app = server.App(ROOM, None, "tok")
    angles = np.linspace(-3, 3, 450)
    app.on_scan(angles, np.zeros(450))  # covered window: every reading is "not valid"
    assert app.scan_time == 0.0
    app.on_scan(angles, np.full(450, 2.0))
    assert app.scan_time > 0.0


@pytest.mark.parametrize("lidar", [SPINNING, PHONE])
def test_random_rooms_with_unmapped_boxes_never_touch_anything(lidar):
    """Two boxes and two people at random spots the pilot has no map of."""
    arrived = legs = 0
    for seed in range(10):
        rng, grid, spots = random.Random(2000 + seed), nav.Grid(ROOM), []
        while len(spots) < 4:
            x, y = rng.uniform(0.5, 5.3), rng.uniform(0.5, 3.3)
            if all(grid.clearance(x + dx, y + dy) > 0.2 and math.hypot(x + dx - p[0], y + dy - p[1]) > 0.9
                   for dx in (0, 0.4) for dy in (0, 0.4) for p in ROOM["places"].values()):
                spots.append((x, y))
        real, known = with_boxes(lidar, spots[:2])
        world, _, log = sim.run(real, spots[2:], ["Inspection Point", "B", "Home"], seed, known=known)
        assert not world.collided, (seed, spots, log)
        assert all(s == "arrived" or s.startswith("stopped: ") for _, s, _ in log), (seed, log)
        arrived, legs = arrived + sum(s == "arrived" for _, s, _ in log), legs + len(log)
    assert arrived > 0.8 * legs


def test_mission_saves_photo_and_report(tmp_path):
    pilot = Pilot(ROOM)
    m = Mission(pilot, "Inspection Point", folder=tmp_path)
    pilot.stop("arrived")
    m.tick(10.0, b"old", 9.0)
    m.tick(10.1, b"old", 9.0)
    assert m.report["photo"] is None  # a picture from before the car stopped does not count
    m.tick(11.5, b"jpeg", 11.2)
    assert (m.dir / "photo.jpg").read_bytes() == b"jpeg" and pilot.goal_name == "Home"
    pilot.stop("arrived")
    m.tick(20.0, b"", 0.0)
    report = json.loads((m.dir / "report.json").read_text())
    assert report["outcome"] == "completed" and len(report["steps"]) == 3


@pytest.mark.parametrize("status,outcome", [("stopped: path blocked", "path_blocked"),
                                            ("stopped: position lost", "localization_lost"),
                                            ("stopped by operator", "operator_canceled"),
                                            ("stopped: camera feed lost", "stopped: camera feed lost")])
def test_mission_never_resumes_after_a_stop(tmp_path, status, outcome):
    pilot = Pilot(ROOM)
    m = Mission(pilot, "B", folder=tmp_path)
    pilot.stop(status)
    m.tick(1.0, b"x", 1.0)
    pilot.stop("arrived")
    m.tick(9.0, b"x", 9.0)
    assert m.report["outcome"] == outcome and pilot.goal is None and m.report["photo"] is None


class FakeCar(asyncio.DatagramProtocol):
    """Stands in for the ESP32: checks the key, feeds the real decoder, replies with telemetry."""

    def __init__(self, key):
        self.key, self.lines, self.ticks, self.rear = key, [], 0, -1
        self.decoder = sim.Decoder(str(RECEIVER))

    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data, addr):
        key, _, line = data.decode().partition(" ")
        if key != self.key:
            return
        self.lines.append(line)
        event, steer, gas = self.decoder.send(line)
        self.ticks += 1 if gas else 0
        self.transport.sendto(f"T,{event},{steer},{gas},{self.ticks},-1,{self.rear},-1,-1,0".encode(), addr)


needs_decoder = pytest.mark.skipif(RECEIVER is None, reason="build the host decoder first (controller/README.md)")


@needs_decoder
def test_link_recovers_after_laptop_restart_and_late_car():
    async def scenario():
        loop = asyncio.get_running_loop()
        probe, _ = await loop.create_datagram_endpoint(asyncio.DatagramProtocol, local_addr=("127.0.0.1", 0))
        port = probe.get_extra_info("sockname")[1]
        probe.close()
        car = await link.CarLink("127.0.0.1", "k3y", port).open()
        for _ in range(3):  # the car is still switched off
            car.poll()
            await asyncio.sleep(0.05)
        transport, fake = await loop.create_datagram_endpoint(lambda: FakeCar("k3y"), local_addr=("127.0.0.1", port))
        try:
            for used in (1, 20000, 40000, 65535):  # numbers left over from an earlier run of this program
                fake.decoder.send("STOP")
                fake.decoder.send(f"V2,{(car.seq + used) % 65536},0,0,1")
                for _ in range(6):
                    car.drive(0, 300)
                    await asyncio.sleep(0.05)
                assert car.telemetry["event"] == "HINT" and car.telemetry["throttle"] == 300, used
        finally:
            transport.close()
            fake.decoder.close()
    asyncio.run(scenario())


def test_link_ignores_a_late_reply_from_before_its_arm():
    async def scenario():
        car = link.CarLink("x", "k3y")
        car.transport = type("Sink", (), {"sendto": lambda self, data: None})()
        car.drive(0, 300)
        for event in ("LOCKED", "ARMED", "HINT"):  # this LOCKED answers a frame sent before the ARM
            car.datagram_received(f"T,{event},0,0,0,-1,-1,-1,-1,-".encode(), None)
            assert car.armed, event
        car.datagram_received(b"T,LOCKED,0,0,0,-1,-1,-1,-1,-", None)
        assert not car.armed
    asyncio.run(scenario())


def test_carried_or_restarted_car_does_not_corrupt_the_pose():
    import server

    class Car:
        telemetry = armed = None

        def stop(self):
            pass
    app = server.App(ROOM, Car(), "tok")
    t = {"throttle": 0, "ticks": 500, "yaw": 1.0}
    app.odometry(t, 0.0)
    before = app.pilot.pose
    app.pilot.go("B")
    app.odometry({**t, "ticks": 0, "yaw": 0.0}, 0.1)
    assert app.pilot.pose == before and app.pilot.status == "stopped: car restarted"
    app.odometry(t, 0.2)
    app.pilot.go("B")
    app.odometry({**t, "yaw": None}, 0.3)  # loose gyro wire
    assert app.pilot.status == "stopped: gyro not answering"


def test_person_detector_prefers_the_owners_own_weights(monkeypatch, tmp_path):
    loaded = []
    monkeypatch.setitem(sys.modules, "ultralytics", SimpleNamespace(YOLO=loaded.append))
    monkeypatch.setattr(vision, "OWN_WEIGHTS", tmp_path / "person.pt")
    vision.PersonDetector()
    (tmp_path / "person.pt").write_bytes(b"")
    vision.PersonDetector()
    assert loaded == ["yolov8n.pt", str(tmp_path / "person.pt")]


def test_person_detector_runs_on_a_picture():
    assert vision.PersonDetector()(np.full((480, 640, 3), 128, np.uint8)) == []


@needs_decoder
def test_server_drives_the_car_over_udp(monkeypatch):
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    import server

    # On a busy PC the real detector can need over 1 s, and then the server rightly stops the car.
    monkeypatch.setattr(vision, "PersonDetector", lambda: lambda bgr: [])
    ok, jpeg = cv2.imencode(".jpg", np.full((480, 640, 3), 128, np.uint8))
    shots = []

    async def capture(request):  # stands in for the ESP32-CAM
        if request.query.get("k") != "camkey":
            raise web.HTTPForbidden()
        shots.append(1)
        return web.Response(body=jpeg.tobytes(), content_type="image/jpeg", headers={"X-Age-Ms": "200"})

    # What an LD19 at Home sends in one turn, as the car's ESP32 would pass it on.
    _, around = sim.World(ROOM, []).scan()
    turn = b"".join(packet(9.6 * i, [int(1000 * around[(round(-(9.6 * i + 0.8 * j)) + 180) % 360]) for j in range(12)])
                    for i in range(38))

    async def spin(transport):
        while True:
            transport.sendto(turn, ("127.0.0.1", lidar.PORT))
            await asyncio.sleep(0.1)

    async def scenario():
        loop = asyncio.get_running_loop()
        transport, fake = await loop.create_datagram_endpoint(lambda: FakeCar("k3y"), local_addr=("127.0.0.1", 0))
        car = await link.CarLink("127.0.0.1", "k3y", transport.get_extra_info("sockname")[1]).open()
        cam_app = web.Application()
        cam_app.router.add_get("/capture", capture)
        cam = TestServer(cam_app)
        await cam.start_server()
        client = TestClient(TestServer(server.make_app(ROOM, car, "tok", str(cam.make_url("/capture?k=camkey")))))
        await client.start_server()
        try:
            assert (await client.get("/state")).status == 403
            assert (await client.get("/state?k=tok")).status == 200
            while (await (await client.get("/state?k=tok")).json())["frame_age"] is None:
                await asyncio.sleep(0.05)
            assert (await client.post("/go?k=tok", json={"place": "B"})).status == 200
            await asyncio.sleep(0.3)
            state = await (await client.get("/state?k=tok")).json()
            assert state["frame_age"] >= 0.2  # the camera said how old its picture was
            assert state["status"] == "stopped: LiDAR feed lost", state["status"]
            assert (await client.post("/scan?k=tok", json={"angles": [0, 1], "ranges": [1]})).status == 400
            assert (await client.post("/scan?k=tok", json={"angles": [0.0], "ranges": [9.0]})).status == 200
            spinning = asyncio.create_task(spin(transport))
            await asyncio.sleep(0.3)
            assert (await client.post("/go?k=tok", json={"place": "B"})).status == 200
            await asyncio.sleep(1.0)
            state = await (await client.get("/state?k=tok")).json()
            assert state["status"] == "driving", state["status"]
            assert not state["hits"], "the walls and furniture on the map must not be added again"
            assert (await client.post("/go?k=tok", json={"place": "Home"})).status == 409  # already driving
            assert (await client.post("/stop?k=tok")).status == 200
            stopped = len(fake.lines)
            await asyncio.sleep(0.5)
            assert "ARM" not in fake.lines[stopped:]  # stays stopped
            fake.rear = -2  # unplugged rear sensor
            assert (await client.post("/go?k=tok", json={"place": "B"})).status == 200
            await asyncio.sleep(0.5)
            state = await (await client.get("/state?k=tok")).json()
            assert state["status"] == "stopped: range sensor not answering", state["status"]
        finally:
            spinning.cancel()
            await client.close()
            await cam.close()
            transport.close()
            fake.decoder.close()
        return fake.lines

    lines = asyncio.run(scenario())
    first = lines.index("ARM")
    # Parked, and refused to start without LiDAR: telemetry requests and that STOP only.
    assert all(line == "STOP" or line.split(",")[2:] == ["0", "0", "1"] for line in lines[:first])
    drives = [line for line in lines[first:] if line.startswith("V2,")]
    assert len(drives) >= 5 and any(int(line.split(",")[3]) > 0 for line in drives)
    assert "STOP" in lines


def test_server_without_hardware_drives_the_simulated_car():
    from aiohttp.test_utils import TestClient, TestServer
    import server

    async def scenario():
        car = sim.Car(ROOM)
        client = TestClient(TestServer(server.make_app(ROOM, car, "tok")))
        await client.start_server()
        try:
            await asyncio.sleep(1.0)
            assert (await client.post("/go?k=tok", json={"place": "Inspection Point"})).status == 200
            for _ in range(240):
                await asyncio.sleep(0.25)
                state = await (await client.get("/state?k=tok")).json()
                if state["status"] == "arrived" or state["status"].startswith("stopped"):
                    break
            return car, state
        finally:
            await client.close()

    car, state = asyncio.run(scenario())
    assert state["status"] == "arrived" and state["simulated"], state["status"]
    assert not car.world.collided
    x0, y0, x1, y1 = sim.UNMAPPED_BOX
    assert any(x0 - 0.1 < x < x1 + 0.1 and y0 - 0.1 < y < y1 + 0.1 for x, y in state["hits"]), "LiDAR missed the box"


@pytest.mark.parametrize("args, why", [
    (["--car", "1.2.3.4", "--key", "k", "--camera", "1.2.3.5", "--camera-key", "c"], "cannot drive on simulated LiDAR"),
    (["--lidar", "ld19"], "are required with real hardware"),
    (["--car", "1.2.3.4", "--key", "k", "--camera", "1.2.3.5", "--camera-key", "c", "--lidar", "ld19", "--room", "bare"],
     "has no lidar block"),
    (["--lidar", "iphone", "--camera", "1.2.3.5", "--camera-key", "c"], "go together"),
])
def test_server_refuses_a_real_car_with_a_simulated_lidar(args, why, monkeypatch, capsys, tmp_path):
    import server
    bare = tmp_path / "bare.json"
    bare.write_text(json.dumps({k: v for k, v in json.loads(nav.ROOM.read_text()).items() if k != "lidar"}))
    monkeypatch.setattr(sys, "argv", ["server.py", *(str(bare) if a == "bare" else a for a in args)])
    monkeypatch.setattr(server.vision, "PersonDetector", lambda: SimpleNamespace(yolo=True))
    monkeypatch.setattr(server, "ensure_cert", lambda ip: pytest.fail("the server went on to start"))
    with pytest.raises(SystemExit):
        server.main()
    assert why in capsys.readouterr().err


@pytest.mark.skipif(not shutil.which("node"), reason="needs Node.js")
def test_dashboard_script_has_no_syntax_error():
    """One typing error kills the whole page, STOP button included."""
    page = (ROOT / "laptop" / "static" / "dashboard.html").read_text(encoding="utf8")
    script = page.split("<script>")[1].split("</script>")[0]
    done = subprocess.run(["node", "--check", "-"], input=script.encode("utf8"), capture_output=True)
    assert done.returncode == 0, done.stderr.decode("utf8", "replace")
