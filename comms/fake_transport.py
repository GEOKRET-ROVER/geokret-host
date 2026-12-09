"""Rover simulator: a Transport that generates SCAN packets from a virtual room.

Packets use the same binary format as the ESP32, so they go through
protocol.decode_packet and Esp32Client exactly like real data. This allows
working on the visualization without the rover powered on.

Simulated behaviour (values taken from the firmware):
  * the turret rotates continuously (~90°/s, i.e. 512 steps/s),
  * one measurement every 10 ms (IntervalsMs::SENSOR), integer angle 0..359,
  * 20 points per packet (HostComm::MAX_POINTS),
  * no return (open door, range > 8 m): dist = 800, signal < 100,
  * distance noise, signal strength decreasing with distance,
    occasional failed I2C reads (no point sent),
  * at most MAX_BACKLOG_S of missed samples is caught up after a pause.
"""

from __future__ import annotations

import math
import random
import struct
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass

from .protocol import HEADER_FMT, POINT_FMT, PROTOCOL_VERSION, PacketType

SAMPLE_INTERVAL_S = 0.010
POINTS_PER_PACKET = 20
NO_RETURN_DIST_CM = 800
SENSOR_MAX_RANGE_CM = 800
MAX_BACKLOG_S = 1.0

Point2 = tuple[float, float]


@dataclass(slots=True, frozen=True)
class Segment:
    a: Point2
    b: Point2


@dataclass(slots=True, frozen=True)
class Circle:
    center: Point2
    radius: float


def _box(cx: float, cy: float, w: float, h: float) -> list[Segment]:
    x0, x1 = cx - w / 2, cx + w / 2
    y0, y1 = cy - h / 2, cy + h / 2
    return [
        Segment((x0, y0), (x1, y0)),
        Segment((x1, y0), (x1, y1)),
        Segment((x1, y1), (x0, y1)),
        Segment((x0, y1), (x0, y0)),
    ]


def default_room() -> tuple[list[Segment], list[Circle]]:
    """Room of about 4 x 4.2 m; rover at (0, 0), y = front, x = right, units: cm.

    The front wall has an open door (no return behind it); inside there is
    a box and a table leg.
    """
    left, right, back, front = -150.0, 250.0, -120.0, 300.0
    door_l, door_r = -60.0, 25.0
    segments = [
        Segment((left, back), (right, back)),
        Segment((right, back), (right, front)),
        Segment((right, front), (door_r, front)),
        Segment((door_l, front), (left, front)),
        Segment((left, front), (left, back)),
        *_box(90.0, 130.0, 50.0, 40.0),
    ]
    circles = [Circle((-80.0, 150.0), 8.0)]
    return segments, circles


def _ray_segment(dx: float, dy: float, s: Segment) -> float | None:
    """Distance along the ray from (0, 0) in direction (dx, dy) to the segment."""
    (ax, ay), (bx, by) = s.a, s.b
    ex, ey = bx - ax, by - ay
    denom = dx * ey - dy * ex
    if abs(denom) < 1e-12:
        return None
    t = (ax * ey - ay * ex) / denom
    u = (ax * dy - ay * dx) / denom
    if t > 0 and 0.0 <= u <= 1.0:
        return t
    return None


def _ray_circle(dx: float, dy: float, c: Circle) -> float | None:
    cx, cy = c.center
    b = dx * cx + dy * cy
    disc = b * b - (cx * cx + cy * cy - c.radius * c.radius)
    if disc < 0:
        return None
    t = b - math.sqrt(disc)
    return t if t > 0 else None


class FakeTransport:
    def __init__(
        self,
        speed_dps: float = 90.0,
        noise_cm: float = 1.0,
        dropout: float = 0.01,
        seed: int | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._speed_dps = speed_dps
        self._noise_cm = noise_cm
        self._dropout = dropout
        self._rng = random.Random(seed)
        self._clock = clock
        self._segments, self._circles = default_room()

        self._open = False
        self._t0 = 0.0
        self._next_sample_s = 0.0
        self._pending: list[bytes] = []
        self._queue: deque[bytes] = deque()
        self._seq = 0


    def open(self) -> None:
        if self._open:
            return
        self._open = True
        self._t0 = self._clock()
        self._next_sample_s = 0.0

    def close(self) -> None:
        self._open = False
        self._pending.clear()
        self._queue.clear()

    def recv(self, timeout: float) -> bytes | None:
        if not self._open:
            raise RuntimeError("FakeTransport is not open yet.")
        self._simulate()
        if not self._queue and timeout > 0:
            time.sleep(timeout)
            self._simulate()
        return self._queue.popleft() if self._queue else None

    def send(self, data: bytes) -> None:
        pass


    def _simulate(self) -> None:
        now_s = self._clock() - self._t0
        if now_s - self._next_sample_s > MAX_BACKLOG_S:
            self._next_sample_s = now_s - MAX_BACKLOG_S
        while self._next_sample_s <= now_s:
            self._sample(self._next_sample_s)
            self._next_sample_s += SAMPLE_INTERVAL_S

    def _sample(self, t_s: float) -> None:
        if self._rng.random() < self._dropout:
            return

        angle = int(round(t_s * self._speed_dps)) % 360
        dist_cm, signal = self._measure(angle)
        t_ms = int(t_s * 1000) & 0xFFFFFFFF
        self._pending.append(struct.pack(POINT_FMT, angle, dist_cm, signal, t_ms))

        if len(self._pending) >= POINTS_PER_PACKET:
            header = struct.pack(HEADER_FMT, PROTOCOL_VERSION, PacketType.SCAN, self._seq)
            self._queue.append(header + b"".join(self._pending))
            self._pending.clear()
            self._seq = (self._seq + 1) & 0xFFFF

    def _measure(self, angle: int) -> tuple[int, int]:
        rad = math.radians(angle)
        dx, dy = math.sin(rad), math.cos(rad)

        hits = [_ray_segment(dx, dy, s) for s in self._segments]
        hits += [_ray_circle(dx, dy, c) for c in self._circles]
        nearest = min((h for h in hits if h is not None), default=None)

        if nearest is None or nearest > SENSOR_MAX_RANGE_CM:
            return NO_RETURN_DIST_CM, self._rng.randint(0, 60)

        dist = nearest + self._rng.gauss(0.0, self._noise_cm + 0.01 * nearest)
        dist_cm = max(1, min(SENSOR_MAX_RANGE_CM, int(round(dist))))
        signal = 5e7 / (nearest * nearest + 1000.0)
        signal *= self._rng.uniform(0.8, 1.2)
        return dist_cm, int(min(32767, signal))
