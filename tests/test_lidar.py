"""LiDAR input checks without hardware: python -m pytest tests/test_lidar.py"""
import asyncio
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "laptop"))
import iphone  # noqa: E402
import lidar  # noqa: E402


def packet(start_deg, mm, speed=3600, intensity=200, ms=0):
    """One LD19 packet: 12 points from start_deg, 0.8 degrees apart."""
    body = bytes([0x54, 0x2C]) + speed.to_bytes(2, "little") + round(start_deg * 100).to_bytes(2, "little")
    for d in mm:
        body += d.to_bytes(2, "little") + bytes([intensity])
    body += (round((start_deg + 8.8) * 100) % 36000).to_bytes(2, "little") + ms.to_bytes(2, "little")
    return body + bytes([lidar.crc8(body)])


def test_crc_matches_the_manuals_table():
    # First entries of the CRC table printed in the LD19 Development Manual V2.3.
    assert [lidar.crc8(bytes([i])) for i in range(8)] == [0x00, 0x4D, 0x9A, 0xD7, 0x79, 0x34, 0xE3, 0xAE]


def test_ld19_bytes_become_one_scan_per_turn():
    turn = b"".join(packet(9.6 * i, [1000 + i] * 11 + [0]) for i in range(37))  # 0 to 355.2 degrees
    ld19 = lidar.LD19()
    stream = b"\x00\x54" + turn + turn[:47]  # noise first, then one turn and the start of the next
    scans = [s for i in range(0, len(stream), 100) for s in ld19.feed(stream[i:i + 100])]  # arrives in odd-sized pieces
    assert len(scans) == 1 and ld19.bad == 0
    angles, ranges = scans[0]
    assert len(angles) == 37 * 12 and np.all(np.diff(angles) > 0)
    # 90 degrees clockwise on the sensor is the car's right: -90 degrees for the pilot.
    right = ranges[np.argmin(np.abs(angles + math.pi / 2))]
    assert abs(right - 1.009) < 1e-6
    assert (ranges == 0).sum() == 37  # the zero-distance point of each packet is "not valid"


def test_ld19_drops_a_damaged_packet():
    ld19 = lidar.LD19()
    bad = bytearray(packet(0, [500] * 12))
    bad[10] ^= 0xFF
    ld19.feed(bytes(bad) + packet(9.6, [500] * 12) + packet(0, [500] * 12))
    assert ld19.bad == 1


def test_ld19_does_not_join_points_from_before_and_after_a_gap():
    ld19 = lidar.LD19()
    old = b"".join(packet(9.6 * i, [1000] * 12, ms=3 * i) for i in range(18))  # half a turn, then 0.9 s of silence
    new = b"".join(packet(9.6 * i, [600] * 12, ms=950 + 3 * i) for i in range(18, 37)) + packet(0, [600] * 12, ms=1070)
    for _, ranges in ld19.feed(old + new):
        assert not np.any(ranges == 1.0)


def test_ld19_does_not_report_a_few_points_as_a_turn():
    assert lidar.LD19().feed(packet(300, [1000] * 12) + packet(0, [1000] * 12)) == []


def test_a_jammed_ld19_does_not_report_turns():
    """The motor stands still and the angle trembles around 100 degrees; then the sensor turns again."""
    jam = b"".join(packet(100 + 0.1 * (i % 14), [1000] * 12, ms=3 * i) for i in range(60))
    free = b"".join(packet(9.6 * (i % 37), [600] * 12, ms=180 + 3 * i) for i in range(11, 80))
    ld19 = lidar.LD19()
    assert ld19.feed(jam) == []
    scans = ld19.feed(free)
    assert len(scans) == 2 and np.all(scans[1][1] == 0.6)  # the first turn may start with the last trembling points


def test_depth_picture_becomes_a_scan():
    # Lens 0.11 m up, level. A wall 2 m ahead fills the picture; a 0.2 m tall box stands 1 m ahead on the left.
    fx = fy = 200.0
    h, w = 192, 256
    v, u = np.mgrid[:h, :w]
    floor = np.where(v > 96, 0.11 * fy / np.maximum(v - 96, 1e-9), np.inf)  # depth at which each ray meets the floor
    depth = np.minimum(2.0, floor)
    box = (u < 100) & (0.11 - (v - 96) / fy * 1.0 < 0.2) & (floor > 1.0)
    depth = np.where(box, 1.0, depth)
    depth[:, 250:] = 0  # no reading in the last columns
    angles, ranges, _ = lidar.depth_to_scan(depth, fx, fy, 128, 96, height=0.11)
    assert np.all(np.diff(angles) > 0)
    left, ahead = ranges[angles > 0.2], ranges[np.abs(angles) < 0.02]
    assert np.allclose(left * np.cos(angles[angles > 0.2]), 1.0, atol=0.02)  # the box, not the floor in front of it
    assert np.allclose(ahead, 2.0, atol=0.02)
    assert np.all(ranges[:6] == 0)  # the unknown columns are on the right: the lowest angles


def view(pitch_deg=0, box=None, black=None, wall=2.5):
    """What the middle column makes of floor, a wall, and things given as (distance, height). Lens 0.2 m up."""
    pitch, dn = math.radians(pitch_deg), (np.mgrid[:640, :480][0] - 320) / 594
    ahead, up = math.cos(pitch) - dn * math.sin(pitch), -(math.sin(pitch) + dn * math.cos(pitch))  # per metre of depth
    with np.errstate(divide="ignore"):
        depth = np.minimum(np.where(up < 0, 0.2 / -up, np.inf), wall / ahead)
    for thing in (box, black):
        if thing:
            d = thing[0] / ahead
            depth = np.where((0.2 + d * up > 0) & (0.2 + d * up < thing[1]) & (d < depth), 0 if thing is black else d, depth)
    angles, ranges, free = lidar.depth_to_scan(depth, 594, 594, 240, 320, 0.2, pitch)
    return ranges[len(angles) // 2], free[len(angles) // 2]


@pytest.mark.parametrize("pitch", [-8, -5, 0, 5, 8])
def test_a_tilted_phone_measures_the_same(pitch):
    assert abs(view(pitch, box=(1.0, 0.2))[0] - 1.0) < 0.02
    assert abs(view(pitch)[0] - 2.5) < 0.02  # the floor in front of the wall is not an obstacle


@pytest.mark.parametrize("wall", [2.05, 50.0])
def test_a_hole_in_the_depth_picture_is_not_free_space(wall):
    _, free = view(black=(1.05, 0.15), wall=wall)  # a black box gives no depth
    assert 0.9 < free < 1.06, free  # empty up to the box, whatever stands behind it


def test_a_phone_that_looks_down_claims_nothing_beyond_its_picture():
    ranges, free = view(35, wall=50.0)  # the top of the picture meets the floor at 1.7 m
    assert np.isinf(ranges) and 1.5 < free < 1.75, free


def record3d_picture(depth):
    """Depth in metres as the Record3D app paints it: hue on the left half, the camera picture on the right."""
    hsv = np.ones((*depth.shape, 3), np.float32)
    hsv[..., 0] = np.where((depth > 0) & (depth < 3), depth / 3, 0.999) * 360
    left = (cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR) * 255).astype(np.uint8)
    return np.hstack([left, np.full_like(left, 128)])


def phone_view():
    """What a phone 0.2 m up sees: floor, a 0.2 m tall box 1 m ahead on the left, and nothing within 3 m behind it."""
    v, u = np.mgrid[:640, :480]
    floor = np.where(v > 320, 0.2 * 594 / np.maximum(v - 320, 1e-9), np.inf)
    box = (u < 200) & (0.2 - (v - 320) / 594 < 0.2) & (floor > 1.0)
    return np.where(box, 1.0, floor)


METADATA = {"K": [594.0, 0, 0, 0, 594.0, 0, 240.0, 320.0, 1], "originalSize": [480, 640]}  # like a real recording's
MOUNT = {"x": 0.0, "y": 0.0, "yaw": 0.0, "height": 0.2, "pitch_deg": 0, "max_range": 3.0}


def check_phone_scan(angles, ranges, free):
    left, right = ranges[(angles > 0.15) & (angles < 0.35)], (angles < -0.1) & (angles > -0.35)
    assert np.allclose(left, 1 / np.cos(angles[(angles > 0.15) & (angles < 0.35)]), atol=0.06), left
    assert np.all(ranges[right] == 0)  # floor only: no obstacle, and nothing claimed beyond 3 m
    assert np.all((free[right] > 1.0) & (free[right] < 3.3)), free[right]


def test_record3d_picture_becomes_a_scan():
    check_phone_scan(*iphone.Record3D("", MOUNT, None).scan(record3d_picture(phone_view()), METADATA))
    half = cv2.resize(record3d_picture(phone_view()), (480, 320))  # the app shrinks the video on slow Wi-Fi
    check_phone_scan(*iphone.Record3D("", MOUNT, None).scan(half, METADATA))


def test_a_slow_laptop_skips_phone_pictures_instead_of_falling_behind():
    async def scenario():
        queue, sent, late = asyncio.Queue(), 0, []
        source = iphone.Record3D("", MOUNT, lambda number, age: late.append(sent - number))
        source.scan = lambda number, metadata: (time.sleep(0.15), (number,))[1]  # a scan normally takes 0.03 s
        track = SimpleNamespace(recv=queue.get)
        task = asyncio.create_task(source.read(track, METADATA))
        for sent in range(60):  # 2 s of video
            queue.put_nowait(SimpleNamespace(to_ndarray=lambda format, n=sent: n))
            await asyncio.sleep(1 / 30)
        task.cancel()
        return late

    late = asyncio.run(scenario())
    assert len(late) > 4 and max(late) < 12, late  # pictures behind the newest one


def test_iphone_stream_over_webrtc(monkeypatch):
    """A stand-in for the Record3D app: same addresses, same kind of video, real compression."""
    aiortc = pytest.importorskip("aiortc")
    from aiortc.rtcrtpreceiver import RemoteStreamTrack
    from aiohttp import web
    from aiohttp.test_utils import TestServer
    from av import VideoFrame
    picture = record3d_picture(phone_view())

    class Video(aiortc.VideoStreamTrack):
        async def recv(self):
            frame = VideoFrame.from_ndarray(picture, format="bgr24")
            frame.pts, frame.time_base = await self.next_timestamp()
            return frame

    async def scenario():
        phone, scans = aiortc.RTCPeerConnection(aiortc.RTCConfiguration(iceServers=[])), []

        async def get_offer(request):
            phone.addTrack(Video())
            await phone.setLocalDescription(await phone.createOffer())
            return web.json_response({"type": "offer", "sdp": phone.localDescription.sdp})

        async def answer(request):
            body = await request.json()
            await phone.setRemoteDescription(aiortc.RTCSessionDescription(body["data"], body["type"]))
            return web.Response()

        async def metadata(request):
            return web.json_response(METADATA)
        app = web.Application()
        app.add_routes([web.get("/getOffer", get_offer), web.post("/answer", answer), web.get("/metadata", metadata)])
        server = TestServer(app)
        await server.start_server()
        source = iphone.Record3D(f"127.0.0.1:{server.port}", MOUNT, lambda *scan: scans.append(scan))
        task = asyncio.create_task(source.run())
        receive = RemoteStreamTrack.recv

        async def receive_and_cancel(track):  # a cancel that lands together with a frame used to get lost
            frame = await receive(track)
            if len(scans) > 10:
                asyncio.get_running_loop().call_soon(task.cancel)
            return frame
        monkeypatch.setattr(RemoteStreamTrack, "recv", receive_and_cancel)
        try:
            for _ in range(200):
                await asyncio.sleep(0.05)
                if len(scans) > 10:
                    break
            stopped, _ = await asyncio.wait({task}, timeout=3)
        finally:
            task.cancel()
            await phone.close()
            await server.close()
        return scans, stopped

    scans, stopped = asyncio.run(scenario())
    assert len(scans) > 10
    assert stopped
    *scan, age = scans[-1]
    check_phone_scan(*scan)
    assert 0.2 <= age < 0.5
