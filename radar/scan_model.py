"""Radar scan model: the state of every angle (0..359) built from ScanBatch packets.

Pure logic with no GUI, so it can back the pygame visualization, the terminal
version and later a ROS2 node publishing LaserScan (where the FREE state maps
to range = +inf, as in REP 117).

Angle convention (same as the firmware): 0° = rover front, increasing
clockwise (90° = right).

A measurement with a signal below MIN_SIGNAL (ProximitySensor::MIN_SIGNAL in
the firmware) means "no return", i.e. no obstacle within sensor range.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from enum import Enum

from comms.protocol import ScanBatch, ScanPoint

ANGLE_BINS = 360

MIN_SIGNAL = 100

DEVICE_RESET_THRESHOLD_MS = 2000


class CellState(Enum):
    UNKNOWN = 0
    HIT = 1
    FREE = 2


class EdgeKind(Enum):
    JUMP = 1
    FREE = 2


@dataclass(slots=True)
class Cell:
    state: CellState = CellState.UNKNOWN
    dist_cm: int = 0
    signal: int = 0
    t_ms: int = 0


@dataclass(slots=True, frozen=True)
class Contour:
    """Continuous piece of an obstacle: consecutive angles measured as HIT.

    `closed` is True when the contour runs around the full circle without a break.
    """

    angles: tuple[int, ...]
    closed: bool


@dataclass(slots=True, frozen=True)
class Edge:
    """Obstacle edge: the end of a contour with a clear reason for the break."""

    angle: int
    dist_cm: int
    kind: EdgeKind


@dataclass(slots=True, frozen=True)
class Segmentation:
    contours: tuple[Contour, ...]
    edges: tuple[Edge, ...]


def polar_to_xy(angle_deg: float, dist: float) -> tuple[float, float]:
    """Radar angle + distance -> (x, y): x to the right, y towards the rover front."""
    rad = math.radians(angle_deg)
    return dist * math.sin(rad), dist * math.cos(rad)


class ScanModel:
    """Latest measurement for every angle bin.

    Measurement age is based on the ESP32 clock (t_ms), so points that arrive
    in one batch keep their real spacing. When the ESP32 time goes back by
    more than DEVICE_RESET_THRESHOLD_MS, it is treated as a reboot and the old
    scan is cleared.
    """

    def __init__(
        self,
        min_signal: int = MIN_SIGNAL,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.min_signal = min_signal
        self._clock = clock
        self.cells: list[Cell] = [Cell() for _ in range(ANGLE_BINS)]
        self.last_angle: int | None = None
        self.newest_t_ms: int | None = None
        self.last_rx_time: float | None = None
        self.points_received = 0


    def clear(self) -> None:
        for cell in self.cells:
            cell.state = CellState.UNKNOWN
            cell.dist_cm = 0
            cell.signal = 0
            cell.t_ms = 0
        self.last_angle = None
        self.newest_t_ms = None

    def ingest(self, batch: ScanBatch) -> None:
        self.ingest_points(batch.points)

    def ingest_points(self, points: Iterable[ScanPoint]) -> None:
        got_any = False
        for p in points:
            self._ingest_point(p)
            got_any = True
        if got_any:
            self.last_rx_time = self._clock()

    def _ingest_point(self, p: ScanPoint) -> None:
        if (
            self.newest_t_ms is not None
            and p.t_ms + DEVICE_RESET_THRESHOLD_MS < self.newest_t_ms
        ):
            self.clear()

        angle = p.angle % ANGLE_BINS
        cell = self.cells[angle]
        if p.signal < self.min_signal:
            cell.state = CellState.FREE
        else:
            cell.state = CellState.HIT
        cell.dist_cm = p.dist_cm
        cell.signal = p.signal
        cell.t_ms = p.t_ms

        self.last_angle = angle
        if self.newest_t_ms is None or p.t_ms > self.newest_t_ms:
            self.newest_t_ms = p.t_ms
        self.points_received += 1


    def cell(self, angle: int) -> Cell:
        return self.cells[angle % ANGLE_BINS]

    def age_ms(self, angle: int) -> int | None:
        """Measurement age in device time, relative to the newest measurement."""
        cell = self.cell(angle)
        if cell.state is CellState.UNKNOWN or self.newest_t_ms is None:
            return None
        return max(0, self.newest_t_ms - cell.t_ms)

    def seconds_since_rx(self) -> float | None:
        if self.last_rx_time is None:
            return None
        return self._clock() - self.last_rx_time

    def effective_state(self, angle: int, max_age_ms: int | None = None) -> CellState:
        """State of an angle; measurements older than max_age_ms are treated as UNKNOWN."""
        cell = self.cell(angle)
        if cell.state is CellState.UNKNOWN or max_age_ms is None:
            return cell.state
        age = self.age_ms(angle)
        if age is not None and age > max_age_ms:
            return CellState.UNKNOWN
        return cell.state


    def segments(
        self,
        jump_cm: float = 15.0,
        jump_ratio: float = 0.15,
        max_gap: int = 2,
        max_age_ms: int | None = None,
    ) -> Segmentation:
        """Split the scan into continuous obstacle contours and find their edges.

        Two neighbouring HIT measurements belong to the same contour when:
          * at most `max_gap` UNKNOWN angles separate them (single missed
            samples do not break a wall) and there is no FREE angle between,
          * the distance difference does not exceed
            max(jump_cm, jump_ratio * nearer_distance).

        An Edge is a contour end followed (within `max_gap` UNKNOWN angles)
        by FREE space or by an obstacle after a distance jump. A contour end
        followed only by a longer stretch of missing data is not an edge,
        because nothing is known about what lies there.
        """
        states = [self.effective_state(a, max_age_ms) for a in range(ANGLE_BINS)]
        hits = [a for a in range(ANGLE_BINS) if states[a] is CellState.HIT]
        n = len(hits)
        if n == 0:
            return Segmentation((), ())

        dist = [c.dist_cm for c in self.cells]

        def is_jump(a: int, b: int) -> bool:
            d1, d2 = dist[a], dist[b]
            return abs(d1 - d2) > max(jump_cm, jump_ratio * min(d1, d2))

        def linked(a: int, b: int) -> bool:
            gap = (b - a) % ANGLE_BINS - 1
            if gap > max_gap:
                return False
            for k in range(1, gap + 1):
                if states[(a + k) % ANGLE_BINS] is not CellState.UNKNOWN:
                    return False
            return not is_jump(a, b)

        if n == 1:
            links = [False]
        else:
            links = [linked(hits[i], hits[(i + 1) % n]) for i in range(n)]

        if all(links):
            return Segmentation((Contour(tuple(hits), closed=True),), ())

        start = (links.index(False) + 1) % n
        contours: list[Contour] = []
        current: list[int] = []
        for k in range(n):
            i = (start + k) % n
            current.append(hits[i])
            if not links[i]:
                contours.append(Contour(tuple(current), closed=False))
                current = []

        edges: list[Edge] = []
        for contour in contours:
            first, last = contour.angles[0], contour.angles[-1]
            for angle, step in ((first, -1), (last, +1)):
                kind = self._edge_kind(angle, step, states, max_gap, is_jump)
                if kind is not None:
                    edges.append(Edge(angle, dist[angle], kind))
        return Segmentation(tuple(contours), tuple(edges))

    @staticmethod
    def _edge_kind(
        angle: int,
        step: int,
        states: list[CellState],
        max_gap: int,
        is_jump: Callable[[int, int], bool],
    ) -> EdgeKind | None:
        """Classify what lies past the contour end at `angle` in direction `step`."""
        for k in range(1, max_gap + 2):
            other = (angle + step * k) % ANGLE_BINS
            state = states[other]
            if state is CellState.UNKNOWN:
                continue
            if state is CellState.FREE:
                return EdgeKind.FREE
            return EdgeKind.JUMP if is_jump(angle, other) else None
        return None
