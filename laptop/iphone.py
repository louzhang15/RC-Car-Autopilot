"""iPhone Pro LiDAR over Wi-Fi, through the Record3D app. Needs: pip install aiortc

The app sends a WebRTC video. Its left half is the depth picture, coloured by distance (hue 0 to 1 is 0 to 3 m);
its right half is the camera picture. The addresses, the matrix layout and the colour code follow the app author's
MIT-licensed demos, record3d-simple-wifi-streaming-demo and record3d-wifi-streaming-and-rgbd-mp4-3d-video-demo
(github.com/marek-simonik).
"""
import asyncio
import math
import time

import aiohttp
import cv2
import numpy as np

from lidar import depth_to_scan


def decode_depth(bgr):
    """Metres from one video picture, 0 where unknown. The app paints "over 3 m" and "no reading" the same red."""
    hsv = cv2.cvtColor(bgr[:, :bgr.shape[1] // 2].astype(np.float32) / 255, cv2.COLOR_BGR2HSV)
    hue = hsv[..., 0] / 360
    depth = np.where((hue < 0.02) | (hue > 0.97) | (hsv[..., 1] < 0.5), 0, 3 * hue).astype(np.float32)
    # Video compression blends colours where two distances meet, and the blend reads as a third distance
    # (yellow next to red gives orange, an object 30 cm away). Leave those edges out.
    near = np.ones((5, 5), np.uint8)
    return np.where(cv2.dilate(depth, near) - cv2.erode(depth, near) > 0.3, 0, depth)


def lens(metadata, height):
    """(fx, fy, cx, cy) for a picture `height` pixels tall. The app's matrix is stored column by column."""
    k = metadata["K"]
    s = height / (metadata["originalSize"][1] if "originalSize" in metadata else 256 if k[7] < 256 else 640)
    return k[0] * s, k[4] * s, k[6] * s, k[7] * s


async def within(seconds, work):
    """asyncio.wait_for before Python 3.12 loses a cancel that lands together with the result. This does not."""
    work = asyncio.ensure_future(work)
    try:
        if not (await asyncio.wait({work}, timeout=seconds))[0]:
            raise asyncio.TimeoutError
        return work.result()
    finally:
        work.cancel()


class Record3D:
    """Hands about 10 scans a second to on_scan(angles, ranges, free, age). mount: the "iphone" block of room.json."""

    def __init__(self, address, mount, on_scan):
        self.url, self.mount, self.on_scan = f"http://{address}", mount, on_scan

    async def run(self):
        """Reconnects for ever. The drive loop halts the car while no scans arrive."""
        while True:
            try:
                await self.stream()
            except Exception as e:
                print(f"iPhone LiDAR: {type(e).__name__} {e}. Trying again.")
            await asyncio.sleep(1.0)

    async def stream(self):
        from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription

        pc = RTCPeerConnection(RTCConfiguration(iceServers=[]))  # same Wi-Fi only: no outside server is asked
        tracks = asyncio.Queue()
        pc.on("track", lambda t: tracks.put_nowait(t) if t.kind == "video" else None)
        try:
            async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=5), raise_for_status=True) as http:
                async with http.get(self.url + "/metadata") as r:
                    metadata = await r.json(content_type=None)
                async with http.get(self.url + "/getOffer") as r:
                    offer = await r.json(content_type=None)
                await pc.setRemoteDescription(RTCSessionDescription(offer["sdp"], offer["type"]))
                await pc.setLocalDescription(await pc.createAnswer())
                async with http.post(self.url + "/answer", json={"type": "answer", "data": pc.localDescription.sdp}):
                    pass
            await self.read(await within(5, tracks.get()), metadata)
        finally:
            await pc.close()

    async def read(self, track, metadata):
        last = 0.0
        while True:
            frame = await within(5, track.recv())
            # Skipping pictures for 60 ms after each scan empties the queue, so a slow laptop never falls behind.
            if time.monotonic() - last < 0.06:
                continue
            taken = time.monotonic()
            scan = await asyncio.to_thread(self.scan, frame.to_ndarray(format="bgr24"), metadata)
            last = time.monotonic()
            # shortcut: 0.2 s from lens to laptop is a guess; measure it on the real phone before driving fast.
            self.on_scan(*scan, 0.2 + last - taken)

    def scan(self, bgr, metadata):
        return depth_to_scan(decode_depth(bgr), *lens(metadata, bgr.shape[0]), self.mount["height"],
                             math.radians(self.mount["pitch_deg"]))
