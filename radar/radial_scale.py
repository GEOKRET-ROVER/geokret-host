"""Radial scales mapping a normalized distance to a normalized screen radius.

Every scale maps t = r / R_max in [0, 1] to u = r_screen / R_screen in [0, 1],
is monotonic and keeps forward(0) = 0 and forward(1) = 1. A scale may have one
tunable parameter changed step by step with adjust().
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod


class RadialScale(ABC):
    key: str = ""

    @abstractmethod
    def forward(self, t: float) -> float:
        """Map a normalized distance t to a normalized screen radius u."""

    @abstractmethod
    def inverse(self, u: float) -> float:
        """Map a normalized screen radius u back to a normalized distance t."""

    def adjust(self, direction: int) -> None:
        """Change the scale parameter one step up (> 0) or down (< 0)."""

    @abstractmethod
    def describe(self) -> str:
        """Short label for the status overlay."""


class LinearScale(RadialScale):
    """u = t"""

    key = "linear"

    def forward(self, t: float) -> float:
        return max(0.0, t)

    def inverse(self, u: float) -> float:
        return max(0.0, u)

    def describe(self) -> str:
        return "liniowa"


class PowerScale(RadialScale):
    """u = t ** gamma; gamma < 1 enlarges the area close to the rover."""

    key = "power"
    STEP = 0.05
    MIN = 0.2
    MAX = 1.0

    def __init__(self, gamma: float = 0.55) -> None:
        self.gamma = min(self.MAX, max(self.MIN, gamma))

    def forward(self, t: float) -> float:
        return max(0.0, t) ** self.gamma

    def inverse(self, u: float) -> float:
        return max(0.0, u) ** (1.0 / self.gamma)

    def adjust(self, direction: int) -> None:
        value = self.gamma + self.STEP * direction
        self.gamma = round(min(self.MAX, max(self.MIN, value)), 2)

    def describe(self) -> str:
        return f"potęgowa, γ = {self.gamma:.2f}"


class LogScale(RadialScale):
    """u = ln(1 + k t) / ln(1 + k); a larger k enlarges the area close to the rover."""

    key = "log"
    FACTOR = 1.5
    MIN = 1.0
    MAX = 1000.0

    def __init__(self, k: float = 10.0) -> None:
        self.k = min(self.MAX, max(self.MIN, k))

    def forward(self, t: float) -> float:
        return math.log1p(self.k * max(0.0, t)) / math.log1p(self.k)

    def inverse(self, u: float) -> float:
        return math.expm1(max(0.0, u) * math.log1p(self.k)) / self.k

    def adjust(self, direction: int) -> None:
        value = self.k * (self.FACTOR if direction > 0 else 1.0 / self.FACTOR)
        self.k = min(self.MAX, max(self.MIN, value))

    def describe(self) -> str:
        return f"logarytmiczna, k = {self.k:.1f}"


SCALE_KEYS = (LinearScale.key, PowerScale.key, LogScale.key)

RING_CANDIDATES_CM = (5, 10, 20, 50, 100, 200, 500)
RING_MIN_SPACING = 0.2
RING_MIN_RIM_GAP = 0.12


def make_scales(gamma: float = 0.55, k: float = 10.0) -> list[RadialScale]:
    return [LinearScale(), PowerScale(gamma), LogScale(k)]


def ring_distances(scale: RadialScale, view_cm: float) -> list[int]:
    """Round distances for the reference rings, spread evenly on the screen.

    Rings are picked greedily from RING_CANDIDATES_CM, so that consecutive
    rings are at least RING_MIN_SPACING apart in screen space and the last
    one keeps RING_MIN_RIM_GAP from the outer rim (drawn separately).
    """
    rings: list[int] = []
    last_u = 0.0
    for d in RING_CANDIDATES_CM:
        if d >= view_cm:
            break
        u = scale.forward(d / view_cm)
        if u - last_u >= RING_MIN_SPACING and 1.0 - u >= RING_MIN_RIM_GAP:
            rings.append(d)
            last_u = u
    return rings