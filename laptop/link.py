"""UDP link to the ESP32: one command line per packet, telemetry back on the same socket."""
import asyncio
import math


def command_line(seq, steer, throttle):
    """The V2 frame Receiver.h accepts; seq wraps at 65536 like the decoder expects."""
    steer = max(-1000, min(1000, int(steer)))
    throttle = max(-1000, min(1000, int(throttle)))
    return f"V2,{seq % 65536},{steer},{throttle},1"


def parse_telemetry(text):
    """'T,EVENT,steer,throttle,ticks,front,rear,left,right,yaw_centideg' -> dict, or None. yaw is '-' without a gyro.

    Ranges are millimetres. A range is -1 when nothing is near and -2 when that sensor is not answering.
    """
    parts = text.strip().split(",")
    if len(parts) != 10 or parts[0] != "T":
        return None
    try:
        steer, throttle, ticks, *ranges = map(int, parts[2:9])
        yaw = None if parts[9] == "-" else math.radians(int(parts[9]) / 100)
    except ValueError:
        return None
    return {"event": parts[1], "steer": steer, "throttle": throttle, "ticks": ticks,
            "ranges": dict(zip(("front", "rear", "left", "right"), ranges)), "yaw": yaw}


class CarLink(asyncio.DatagramProtocol):
    def __init__(self, host, key, port=4210):
        self.addr, self.key = (host, port), key
        self.seq, self.armed, self.transport = 0, False, None
        self.telemetry = None
        self.telemetry_time = 0.0
        self.arming = 0.0  # an ARM sent before this time may still be on its way

    async def open(self):
        loop = asyncio.get_running_loop()
        await loop.create_datagram_endpoint(lambda: self, remote_addr=self.addr)
        return self

    def connection_made(self, transport):
        self.transport = transport

    def error_received(self, exc):
        # Windows reports an unreachable car here and then never delivers another packet on this
        # socket, so a car that is switched on after the laptop needs a fresh one.
        self.transport.close()
        self.transport = None
        self.reopening = asyncio.ensure_future(self.open())

    def datagram_received(self, data, addr):
        t = parse_telemetry(data.decode("ascii", "replace"))
        if t:
            self.telemetry, self.telemetry_time = t, asyncio.get_running_loop().time()
            if t["event"] == "ARMED":
                self.arming = 0.0
            if t["event"] == "LOCKED" and self.telemetry_time < self.arming:
                return  # answers a frame sent before that ARM. A second ARM would stop the car that the first one armed.
            if t["event"] in ("STOP", "TIMEOUT", "INVALID", "LOST", "REPLAY", "LOCKED"):
                self.armed = False
            if t["event"] == "REPLAY":
                # The car remembers a higher number, e.g. from before this program restarted. Jumping a
                # quarter turn at a time reaches the range it accepts within three tries.
                self.seq += 16384

    def _send(self, line):
        if self.transport:
            self.transport.sendto(f"{self.key} {line}".encode("ascii"))

    def arm(self):
        self._send("ARM")
        self.armed = True
        self.arming = asyncio.get_running_loop().time() + 0.25

    def drive(self, steer, throttle):
        if not self.armed:
            self.arm()
        self._send(command_line(self.seq, steer, throttle))
        self.seq += 1

    def poll(self):
        """Ask for telemetry while parked: an unarmed car answers a drive frame with LOCKED and stays still."""
        if not self.armed:
            self._send(command_line(self.seq, 0, 0))
            self.seq += 1

    def stop(self):
        self._send("STOP")
        self.armed = False
