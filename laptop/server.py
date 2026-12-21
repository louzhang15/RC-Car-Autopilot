"""Laptop autopilot: pulls frames from the ESP32-CAM, serves the dashboard, runs the 20 Hz drive loop.

    python laptop/server.py --camera 192.168.1.51 --camera-key <CAMERA_KEY from camera/secrets.h> \
        --car 192.168.1.50 --key <PILOT_KEY from controller/secrets.h>

Open the printed dashboard URL on the laptop. Leave out --car to watch the camera and map without driving.
"""
import argparse
import asyncio
import datetime
import ipaddress
import json
import math
import secrets
import socket
import ssl
import sys
import time
import traceback
from pathlib import Path

import cv2
import numpy as np
import aiohttp
from aiohttp import web

sys.path.insert(0, str(Path(__file__).parent))
import nav  # noqa: E402
import vision  # noqa: E402
from link import CarLink  # noqa: E402
from mission import Mission  # noqa: E402
from pilot import Pilot  # noqa: E402

HERE = Path(__file__).parent
CERTS = HERE / "certs"


def lan_ip():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect(("10.255.255.255", 1))  # no packet is sent; picks the outbound interface
        return s.getsockname()[0]


def ensure_cert(ip):
    """Self-signed certificate so the dashboard's login cookie never crosses the LAN in plain text."""
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.x509.oid import NameOID

    cert, key = CERTS / f"{ip}.pem", CERTS / f"{ip}.key"
    if cert.exists() and key.exists():
        return cert, key
    CERTS.mkdir(exist_ok=True)
    k = ec.generate_private_key(ec.SECP256R1())
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "rc-autopilot")])
    now = datetime.datetime.now(datetime.timezone.utc)
    c = (x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(k.public_key())
         .serial_number(x509.random_serial_number()).not_valid_before(now)
         .not_valid_after(now + datetime.timedelta(days=365))
         .add_extension(x509.SubjectAlternativeName([x509.IPAddress(ipaddress.ip_address(ip)), x509.DNSName("localhost")]), False)
         .sign(k, hashes.SHA256()))
    key.write_bytes(k.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
    cert.write_bytes(c.public_bytes(serialization.Encoding.PEM))
    return cert, key


class App:
    def __init__(self, room, car, token, camera=None):
        self.room, self.car, self.token, self.camera = room, car, token, camera
        self.pilot = Pilot(room)
        self.detect = vision.PersonDetector()
        self.frame, self.frame_time = None, 0.0
        self.mission = None
        self.last_yaw = None
        self.last_ticks = None
        self.direction = 1
        self.boxes = []

    # Camera ------------------------------------------------------------------
    async def camera_loop(self):
        """Fetch one JPEG at a time from the ESP32-CAM; the drive loop halts if frames stop."""
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=1.0)) as http:
            while True:
                shot = time.monotonic()  # the camera hands out its newest picture, so this is close to when it was taken
                try:
                    async with http.get(self.camera) as r:
                        jpeg = await r.read() if r.status == 200 else None
                except (aiohttp.ClientError, asyncio.TimeoutError):
                    jpeg = None
                if not jpeg:
                    await asyncio.sleep(0.2)
                    continue
                try:
                    await self.process_frame(jpeg, shot)
                except Exception:  # an unread picture must not count as a fresh one: the drive loop halts instead
                    traceback.print_exc()
                    await asyncio.sleep(0.2)

    async def process_frame(self, jpeg, shot):
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        cam = vision.Camera(self.room["camera"], img.shape[1], img.shape[0])
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        boxes, markers = await asyncio.to_thread(lambda: (self.detect(img), vision.detect_markers(gray)))
        self.boxes = boxes
        self.pilot.on_camera(cam, boxes, markers, shot)
        self.frame, self.frame_time = jpeg, shot

    # Drive loop --------------------------------------------------------------
    def odometry(self, telemetry, now):
        ticks, yaw = telemetry["ticks"], telemetry["yaw"]
        last_ticks, last_yaw = self.last_ticks, self.last_yaw
        self.last_ticks, self.last_yaw = ticks, yaw
        if telemetry["throttle"]:  # keep the last direction while the car rolls to a stop
            self.direction = 1 if telemetry["throttle"] > 0 else -1
        if last_ticks is None:
            return
        if ticks < last_ticks:  # both counters restart with the ESP32, so what was driven meanwhile is unknown
            if self.pilot.goal is not None:
                self.halt("stopped: car restarted")
            return
        d = self.direction * (ticks - last_ticks) / self.room["car"]["ticks_per_metre"]
        yaw_delta = None
        if yaw is not None and last_yaw is not None:
            yaw_delta = nav.wrap(yaw - last_yaw) * self.room["car"]["gyro_sign"]
        self.pilot.on_motion(d, yaw_delta, now)

    async def drive_loop(self):
        self.seen, self.started, self.polled = 0.0, None, 0.0
        while True:
            await asyncio.sleep(0.05)
            try:
                self.drive_step(time.monotonic())
                if self.mission:
                    self.mission.tick(time.monotonic(), self.frame, self.frame_time)
            except Exception:
                traceback.print_exc()
                self.halt("stopped: internal error, see the terminal")

    def drive_step(self, now):
        t = self.car.telemetry if self.car else None
        if t and self.car.telemetry_time > self.seen:
            self.seen = self.car.telemetry_time
            self.odometry(t, now)
            self.pilot.on_range(t["ranges"], now)
        steer, gas = self.pilot.step(now)
        if self.pilot.goal is None or not self.car:
            if self.car and self.car.armed:
                self.car.stop()  # arrived or stopped: neutral now instead of waiting 250 ms
            elif self.car and now - self.polled > 0.2:
                self.polled = now
                self.car.poll()  # keeps the map right if the parked car is turned by hand
            self.started = None
            return
        self.started = self.started or now
        if now - self.frame_time > 1.0:
            self.halt("stopped: camera feed lost")
        elif now - max(self.seen, self.started) > 0.5:
            self.halt("stopped: no reply from car")
        elif t and self.seen > self.started and min(t["ranges"].values()) < -1:
            self.halt("stopped: range sensor not answering")
        else:
            self.car.drive(steer, gas)

    def halt(self, why):
        self.pilot.stop(why)
        if self.car:
            self.car.stop()

    # Dashboard ---------------------------------------------------------------
    async def state(self, request):
        s = self.pilot.state()
        s.update(car=self.car.telemetry if self.car else None, driving_enabled=bool(self.car),
                 mission=self.mission.report if self.mission else None,
                 frame_age=round(time.monotonic() - self.frame_time, 1) if self.frame else None,
                 boxes=self.boxes, places=list(self.room["places"]), room=self.room)
        return web.json_response(s)

    async def place(self, request):
        name = (await request.json()).get("place")
        if name not in self.room["places"]:
            raise web.HTTPBadRequest(text="unknown place")
        if self.pilot.goal is not None or (self.mission and self.mission.active):
            raise web.HTTPConflict(text="press STOP first")
        return name

    async def go(self, request):
        self.pilot.go(await self.place(request))
        return web.json_response({"ok": True})

    async def inspect(self, request):
        """Drive to the place, save a photo there, drive Home, and write a report."""
        name = await self.place(request)
        if not self.car:
            raise web.HTTPConflict(text="driving is off: start the server with --car")
        self.mission = Mission(self.pilot, name)
        return web.json_response({"ok": True})

    async def stop(self, request):
        self.halt("stopped by operator")
        if self.mission:
            self.mission.finish("operator_canceled")
        return web.json_response({"ok": True})

    async def set_pose(self, request):
        """Tell the pilot where the car is: a place name, used before the first marker is seen."""
        name = await self.place(request)
        self.pilot.set_pose(self.room["places"][name])
        self.last_ticks = self.last_yaw = None  # ignore how the car was carried here
        return web.json_response({"ok": True})

    async def frame_jpg(self, request):
        if not self.frame:
            raise web.HTTPNotFound()
        return web.Response(body=self.frame, content_type="image/jpeg")

    @web.middleware
    async def auth(self, request, handler):
        # Anyone on the Wi-Fi can reach this port; the token in the printed URL gates every route.
        if not secrets.compare_digest(request.cookies.get("k", request.query.get("k", "")), self.token):
            raise web.HTTPForbidden(text="open the URL printed by server.py")
        resp = await handler(request)
        if request.query.get("k"):
            resp.set_cookie("k", self.token, secure=True, httponly=True, samesite="Strict")
        return resp


def make_app(room, car, token, camera=None):
    """camera: the ESP32-CAM capture URL including its key, or None to run without frames."""
    app = App(room, car, token, camera)
    web_app = web.Application(middlewares=[app.auth])
    web_app.add_routes([
        web.get("/", lambda r: web.FileResponse(HERE / "static" / "dashboard.html")),
        web.get("/state", app.state), web.get("/frame.jpg", app.frame_jpg),
        web.post("/go", app.go), web.post("/inspect", app.inspect), web.post("/stop", app.stop), web.post("/pose", app.set_pose),
    ])

    async def begin(_):
        web_app["tasks"] = [asyncio.create_task(app.drive_loop())]
        if camera:
            web_app["tasks"].append(asyncio.create_task(app.camera_loop()))

    async def end(_):
        for task in web_app["tasks"]:
            task.cancel()
        if app.mission:
            app.mission.finish("interrupted")
        if car:
            car.stop()

    web_app.on_startup.append(begin)
    web_app.on_cleanup.append(end)
    web_app["pilot_app"] = app
    return web_app


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", help="ESP32-CAM IP address")
    ap.add_argument("--camera-key", help="CAMERA_KEY from camera/secrets.h")
    ap.add_argument("--car", help="ESP32 IP address; omit to run without driving")
    ap.add_argument("--key", help="PILOT_KEY from controller/secrets.h")
    ap.add_argument("--port", type=int, default=8443)
    ap.add_argument("--room", default=str(nav.ROOM))
    a = ap.parse_args()
    if a.car and not a.key:
        ap.error("--car needs --key")
    if not (a.camera and a.camera_key):
        ap.error("--camera and --camera-key are required")
    camera = f"http://{a.camera}/capture?k={a.camera_key}"

    if a.car and vision.PersonDetector().yolo is None:
        ap.error("driving needs person detection: pip install ultralytics "
                 "(the built-in fallback needs whole people in view, and this low camera sees legs)")

    room = nav.load_room(a.room)
    token = secrets.token_urlsafe(12)
    ip = lan_ip()

    async def start():
        car = await CarLink(a.car, a.key).open() if a.car else None
        return make_app(room, car, token, camera)

    cert, key = ensure_cert(ip)
    ctx = ssl.create_default_context(ssl.Purpose.CLIENT_AUTH)
    ctx.load_cert_chain(cert, key)
    print(f"Dashboard (accept the certificate warning): https://{ip}:{a.port}/?k={token}")
    print(f"Camera: http://{a.camera}/capture")
    print("Driving:", f"car at {a.car}" if a.car else "off (no --car)")
    web.run_app(start(), port=a.port, ssl_context=ctx, print=None)


if __name__ == "__main__":
    main()
