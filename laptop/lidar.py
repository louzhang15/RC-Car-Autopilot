"""LiDAR inputs. Every source ends in the same thing, a scan the pilot takes with Pilot.on_scan:

    angles  radians, counter-clockwise from the sensor's forward, in order around the scan
    ranges  metres; inf where nothing came back, 0 where the reading is not valid
    free    optional: metres that are surely empty along each ray, when that is less than the range

Sources here: an LDROBOT LD19 / STL-19P spinning LiDAR whose bytes the car's ESP32 relays over UDP,
and any depth picture (a depth camera, or an iPhone Pro's LiDAR from iphone.py) through depth_to_scan.
The simulator makes the same scans in sim.World.scan.
"""
import asyncio
import math

import numpy as np

PORT = 4211  # the ESP32 sends the LiDAR's raw bytes here


def crc8(data):
    """CRC of the LD19 packet: polynomial 0x4D, start 0 (LD19 Development Manual V2.3)."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x4D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class LD19:
    """Turns the LD19's byte stream into one scan per turn of the sensor (10 a second)."""

    def __init__(self, min_intensity=15):
        self.buffer, self.turn, self.last, self.min_intensity = bytearray(), [], None, min_intensity
        self.ms = None  # the sensor's clock in the last packet; it wraps at 30000
        self.bad = 0  # packets dropped for a wrong checksum: a rising count means electrical noise or lost Wi-Fi packets

    def feed(self, data):
        """Returns the scans completed by these bytes: [(angles, ranges)]."""
        self.buffer += data
        scans = []
        while len(self.buffer) >= 47:
            if self.buffer[0] != 0x54 or self.buffer[1] != 0x2C:
                del self.buffer[0]
                continue
            packet = bytes(self.buffer[:47])
            if crc8(packet[:46]) != packet[46]:
                self.bad += 1
                del self.buffer[0]
                continue
            del self.buffer[:47]
            start = int.from_bytes(packet[4:6], "little") / 100
            end = int.from_bytes(packet[42:44], "little") / 100
            ms = int.from_bytes(packet[44:46], "little")
            if self.ms is not None and (ms - self.ms) % 30000 > 50:  # the car drove on during the gap: start afresh
                self.turn = []
            self.ms = ms
            if self.last is not None and start <= self.last:
                # Far back means it passed 0 degrees: a turn is complete. A little back means the motor is stuck.
                # 150 points are a third of a turn; less says too little about the room.
                if self.last - start > 180 and len(self.turn) >= 150:
                    scans.append(self.scan())
                self.turn = []
            self.last = start
            step = ((end - start) % 360) / 11
            for i in range(12):
                mm = int.from_bytes(packet[6 + 3 * i:8 + 3 * i], "little")
                ok = mm and packet[8 + 3 * i] >= self.min_intensity
                # The sensor counts clockwise seen from above; the pilot counts counter-clockwise.
                self.turn.append((-math.radians((start + step * i) % 360), mm / 1000 if ok else 0.0))
        return scans

    def scan(self):
        turn, self.turn = np.array(sorted(self.turn)), []
        return turn[:, 0], turn[:, 1]


class Ld19Udp(asyncio.DatagramProtocol):
    """Listens for the car's LiDAR bytes and hands each finished scan to on_scan(angles, ranges)."""

    def __init__(self, car_ip, on_scan):
        self.car_ip, self.on_scan, self.ld19 = car_ip, on_scan, LD19()

    def datagram_received(self, data, addr):
        # shortcut: trusts the sender's address, which another device on the same Wi-Fi can fake; sign packets if the network is shared.
        if addr[0] == self.car_ip:
            for angles, ranges in self.ld19.feed(data):
                self.on_scan(angles, ranges)


def depth_to_scan(depth, fx, fy, cx, cy, height, pitch=0.0, low=0.03, high=0.25):
    """A depth picture (metres along the lens axis, 0 or nan where unknown) as (angles, ranges, free), one ray per column.

    height: lens above the floor in metres; pitch: radians the lens looks down.
    Only things between `low` and `high` above the floor count, so the floor itself and
    anything the car fits under are left out. high should be a little over the car's own height.
    """
    depth = np.where(np.isfinite(depth) & (depth > 0), depth, np.nan)
    v, u = np.mgrid[:depth.shape[0], :depth.shape[1]]
    right, down = (u - cx) / fx * depth, (v - cy) / fy * depth
    forward = depth * math.cos(pitch) - down * math.sin(pitch)
    above = height - (down * math.cos(pitch) + depth * math.sin(pitch))
    flat = np.where((above > low) & (above < high) & (forward > 0), np.hypot(forward, right), np.nan)
    ranges = np.partition(np.where(np.isfinite(flat), flat, np.inf), 2, 0)[2]  # third nearest: one or two stray pixels are noise
    # A black or shiny thing gives no depth. So a column with a hole in it is only free as far as the floor is
    # seen without a break, counted from the bottom of the picture, whatever stands further back.
    floor = np.logical_and.accumulate((above <= low)[::-1], 0).sum(0)
    seen = np.where(floor > 0, np.hypot(forward, right)[-floor, np.arange(depth.shape[1])], 0.0)
    # A column that shows nothing but floor says nothing about what lies beyond the picture either.
    hole = np.isnan(depth).any(0)
    free = np.where(hole | np.isinf(ranges), np.minimum(seen, ranges), ranges)
    ranges = np.where(np.isinf(ranges) & hole, 0.0, ranges)
    angles = -np.arctan2(np.arange(depth.shape[1]) - cx, fx)  # left of the picture is counter-clockwise
    return angles[::-1], ranges[::-1], free[::-1]
