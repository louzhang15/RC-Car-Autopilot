"""Laptop autopilot checks without hardware.

    .venv/Scripts/python -m pytest tests/test_laptop.py

The simulated drives use the compiled ESP32 decoder when build/receiver-test.exe exists
(see controller/README.md); otherwise they apply the pilot's commands directly.
"""
import asyncio
import json
import math
import random
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "laptop"))
import link  # noqa: E402
import nav  # noqa: E402
import sim  # noqa: E402
import vision  # noqa: E402
from mission import Mission  # noqa: E402
from pilot import Pilot  # noqa: E402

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


def test_car_centre_swings_out_like_a_real_car():
    # The rear axle rolls a quarter circle of radius 1; the centre is half a wheelbase ahead of it.
    pose = (0.15, 0.0, 0.0)
    for _ in range(100):
        pose = nav.advance(pose, math.pi / 200, math.pi / 200, 0.15)
    assert math.dist(pose[:2], (1.0, 1.15)) < 0.01
    assert math.dist(nav.arc((0.15, 0.0, 0.0), 1.0, math.pi / 2, 1, 0.15)[-1][:2], (1.0, 1.15)) < 1e-9


def test_people_are_visible_at_the_configured_camera_tilt():
    world = sim.World(ROOM, [])
    assert world.visible_height((2.0, 0.0)) > 0.9  # a 15 degree tilt fails this: it only shows shins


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
                x, y = vision.car_to_world(world.pose, (0.2365 + 0.2 + 0.45, 0.0))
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


def test_random_rooms_never_touch_anyone():
    """Three people at random spots the car does not know about, on the whole inspection route."""
    arrived = legs = 0
    for seed in range(25):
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


@needs_decoder
def test_server_drives_the_car_over_udp():
    from aiohttp import web
    from aiohttp.test_utils import TestClient, TestServer
    import server

    ok, jpeg = cv2.imencode(".jpg", np.full((480, 640, 3), 128, np.uint8))
    shots = []

    async def capture(request):  # stands in for the ESP32-CAM
        if request.query.get("k") != "camkey":
            raise web.HTTPForbidden()
        shots.append(1)
        return web.Response(body=jpeg.tobytes(), content_type="image/jpeg")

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
            await asyncio.sleep(1.0)
            state = await (await client.get("/state?k=tok")).json()
            assert state["status"] == "driving", state["status"]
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
            await client.close()
            await cam.close()
            transport.close()
            fake.decoder.close()
        return fake.lines

    lines = asyncio.run(scenario())
    first = lines.index("ARM")
    assert all(line.split(",")[2:] == ["0", "0", "1"] for line in lines[:first])  # parked: telemetry requests only
    drives = [line for line in lines[first:] if line.startswith("V2,")]
    assert len(drives) >= 5 and any(int(line.split(",")[3]) > 0 for line in drives)
    assert "STOP" in lines
