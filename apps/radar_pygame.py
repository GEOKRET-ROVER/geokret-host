"""LiDAR radar visualization of the Geokret rover in pygame.

Run from the geokret-host root directory:
    uv run python -m apps.radar_pygame            data from the rover (UDP :8080)
    uv run python -m apps.radar_pygame --fake     simulated room

Controls:
    + / - / mouse wheel   view range
    C                     clear the scan
    Esc / Q               quit

Top-down view with the rover in the centre and its front pointing up.
  * dark green area     - free space (up to the obstacle, or up to the view
                          border when there is no return),
  * grey background     - angles not measured yet (gaps of up to
                          FILL_MAX_GAP angles are patched from neighbours),
  * bright dots         - measured obstacles,
  * orange ticks on the rim - obstacle further away than the view range.
"""

from __future__ import annotations

import argparse
import math

import pygame

from comms import Esp32Client, Transport, UdpTransport
from comms.fake_transport import FakeTransport
from radar import ANGLE_BINS, CellState, ScanModel


BG = (8, 12, 10)
UNKNOWN_FILL = (24, 28, 27)
FREE_FILL = (14, 58, 34)
RING = (40, 90, 60)
RING_LABEL = (90, 150, 110)
AXIS = (30, 60, 45)
HIT = (120, 255, 160)
BEYOND = (255, 160, 40)
BEAM = (170, 255, 190)
ROVER = (230, 240, 235)
TEXT = (180, 220, 195)
WARN = (255, 90, 70)

VIEW_RANGES_CM = (50, 100, 150, 200, 300, 400, 600, 800)
DEFAULT_RANGE_CM = 300
MARGIN_PX = 40
STALE_LINK_S = 1.0
HALF_BIN_DEG = 0.5
FILL_MAX_GAP = 2


def nice_ring_step(view_cm: float) -> int:
    """Distance ring step chosen so that roughly 3-5 rings are drawn."""
    for step in (10, 20, 25, 50, 100, 200):
        if view_cm / step <= 5:
            return step
    return 250


class RadarView:
    def __init__(self, model: ScanModel, view_cm: int) -> None:
        self.model = model
        self.view_cm = view_cm
        self.font = pygame.font.Font(None, 22)
        self.font_small = pygame.font.Font(None, 18)


    def zoom(self, direction: int) -> None:
        """direction > 0: zoom in (smaller range), < 0: zoom out."""
        ranges = VIEW_RANGES_CM
        idx = min(range(len(ranges)), key=lambda i: abs(ranges[i] - self.view_cm))
        idx = max(0, min(len(ranges) - 1, idx - direction))
        self.view_cm = ranges[idx]


    def _layout(self, surface: pygame.Surface) -> tuple[float, float, float]:
        w, h = surface.get_size()
        radius_px = max(10.0, min(w, h) / 2 - MARGIN_PX)
        return w / 2, h / 2, radius_px

    def _to_screen(self, angle_deg: float, dist_cm: float, layout) -> tuple[float, float]:
        cx, cy, radius_px = layout
        r = dist_cm * radius_px / self.view_cm
        rad = math.radians(angle_deg)
        return cx + r * math.sin(rad), cy - r * math.cos(rad)


    def draw(self, surface: pygame.Surface, source_label: str, rx_packets: int) -> None:
        layout = self._layout(surface)
        surface.fill(BG)
        self._draw_known_space(surface, layout)
        self._draw_grid(surface, layout)
        self._draw_hits(surface, layout)
        self._draw_beam(surface, layout)
        self._draw_rover(surface, layout)
        self._draw_hud(surface, source_label, rx_packets)

    def _draw_known_space(self, surface: pygame.Surface, layout) -> None:
        """Grey disc for unknown angles and green polygons for known free space.

        Each continuous run of known angles is drawn as a single polygon, so
        there are no seams between wedges and the polygon outline follows
        the obstacle contour.
        """
        cx, cy, radius_px = layout
        pygame.draw.circle(surface, UNKNOWN_FILL, (cx, cy), radius_px)

        cells = self.model.cells
        measured = [c.state is not CellState.UNKNOWN for c in cells]
        if not any(measured):
            return

        def measured_extent(angle: int) -> float:
            cell = cells[angle]
            if cell.state is CellState.HIT:
                return min(cell.dist_cm, self.view_cm)
            return self.view_cm

        extents: list[float | None] = [
            measured_extent(a) if measured[a] else None for a in range(ANGLE_BINS)
        ]
        for a in range(ANGLE_BINS):
            if measured[a]:
                continue
            before = next((measured_extent((a - k) % ANGLE_BINS)
                           for k in range(1, FILL_MAX_GAP + 1)
                           if measured[(a - k) % ANGLE_BINS]), None)
            after = next((measured_extent((a + k) % ANGLE_BINS)
                          for k in range(1, FILL_MAX_GAP + 1)
                          if measured[(a + k) % ANGLE_BINS]), None)
            if before is not None and after is not None:
                extents[a] = min(before, after)

        known = [e is not None for e in extents]

        def extent(angle: int) -> float:
            return extents[angle]

        if all(known):
            poly: list[tuple[float, float]] = []
            for a in range(ANGLE_BINS):
                r = extent(a)
                poly.append(self._to_screen(a - HALF_BIN_DEG, r, layout))
                poly.append(self._to_screen(a + HALF_BIN_DEG, r, layout))
            pygame.draw.polygon(surface, FREE_FILL, poly)
            return

        start = known.index(False)
        run: list[int] = []
        for k in range(1, ANGLE_BINS + 1):
            a = (start + k) % ANGLE_BINS
            if known[a]:
                run.append(a)
                continue
            if run:
                self._fill_run(surface, run, extent, layout)
                run = []

    def _fill_run(self, surface, run: list[int], extent, layout) -> None:
        cx, cy, _ = layout
        poly = [(cx, cy)]
        for a in run:
            r = extent(a)
            poly.append(self._to_screen(a - HALF_BIN_DEG, r, layout))
            poly.append(self._to_screen(a + HALF_BIN_DEG, r, layout))
        pygame.draw.polygon(surface, FREE_FILL, poly)

    def _draw_grid(self, surface: pygame.Surface, layout) -> None:
        """Distance rings with labels and the axes."""
        cx, cy, radius_px = layout
        pygame.draw.line(surface, AXIS, (cx - radius_px, cy), (cx + radius_px, cy))
        pygame.draw.line(surface, AXIS, (cx, cy - radius_px), (cx, cy + radius_px))

        step = nice_ring_step(self.view_cm)
        d = step
        while d < self.view_cm + 0.5:
            r = d * radius_px / self.view_cm
            pygame.draw.circle(surface, RING, (cx, cy), r, width=1)
            label = self.font_small.render(f"{d} cm", True, RING_LABEL)
            off = r / math.sqrt(2)
            surface.blit(label, (cx + off + 3, cy - off - label.get_height()))
            d += step
        pygame.draw.circle(surface, RING_LABEL, (cx, cy), radius_px, width=1)

    def _draw_hits(self, surface: pygame.Surface, layout) -> None:
        cx, cy, radius_px = layout
        for angle, cell in enumerate(self.model.cells):
            if cell.state is not CellState.HIT:
                continue
            if cell.dist_cm <= self.view_cm:
                x, y = self._to_screen(angle, cell.dist_cm, layout)
                pygame.draw.circle(surface, HIT, (x, y), 2)
            else:
                inner = self._to_screen(angle, self.view_cm, layout)
                outer_r = self.view_cm * (radius_px + 8) / radius_px
                outer = self._to_screen(angle, outer_r, layout)
                pygame.draw.line(surface, BEYOND, inner, outer, width=2)

    def _draw_beam(self, surface: pygame.Surface, layout) -> None:
        """Beam pointing at the turret angle of the latest measurement."""
        angle = self.model.last_angle
        if angle is None:
            return
        cx, cy, _ = layout
        end = self._to_screen(angle, self.view_cm, layout)
        pygame.draw.line(surface, BEAM, (cx, cy), end, width=2)

    def _draw_rover(self, surface: pygame.Surface, layout) -> None:
        cx, cy, _ = layout
        pts = [(cx, cy - 9), (cx - 6, cy + 6), (cx + 6, cy + 6)]
        pygame.draw.polygon(surface, ROVER, pts)

    def _draw_hud(self, surface: pygame.Surface, source_label: str, rx_packets: int) -> None:
        """Status overlay."""
        angle = self.model.last_angle
        since = self.model.seconds_since_rx()
        if since is None:
            link, link_color = "czekam na dane...", WARN
        elif since > STALE_LINK_S:
            link, link_color = f"BRAK DANYCH od {since:.1f} s", WARN
        else:
            link, link_color = "dane na żywo", TEXT

        lines = [
            ("GEOKRET RADAR", TEXT),
            (f"źródło: {source_label}", TEXT),
            (link, link_color),
            (f"pakiety: {rx_packets}   punkty: {self.model.points_received}", TEXT),
            (f"kąt wieżyczki: {angle if angle is not None else '---'}°", TEXT),
            (f"zasięg widoku: {self.view_cm} cm", TEXT),
        ]
        y = 10
        for text, color in lines:
            surface.blit(self.font.render(text, True, color), (10, y))
            y += 20

        help_text = self.font_small.render(
            "+/- lub kółko: zasięg   C: wyczyść   Esc: wyjście", True, RING_LABEL
        )
        surface.blit(help_text, (10, surface.get_height() - help_text.get_height() - 8))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Wizualizacja radaru LiDAR łazika Geokret")
    parser.add_argument("--fake", action="store_true", help="użyj symulatora zamiast UDP")
    parser.add_argument("--range", type=int, default=DEFAULT_RANGE_CM,
                        help=f"początkowy zasięg widoku w cm (domyślnie {DEFAULT_RANGE_CM})")
    parser.add_argument("--fps", type=int, default=30, help="klatki na sekundę (domyślnie 30)")
    parser.add_argument("--size", type=int, default=900, help="rozmiar okna w px (domyślnie 900)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    transport: Transport
    if args.fake:
        transport, source_label = FakeTransport(), "symulator"
    else:
        transport, source_label = UdpTransport(), "UDP :8080"
    client = Esp32Client(transport)
    model = ScanModel()

    pygame.init()
    pygame.display.set_caption("Geokret radar")
    screen = pygame.display.set_mode((args.size, args.size), pygame.RESIZABLE)
    clock = pygame.time.Clock()
    view = RadarView(model, args.range)

    client.start()
    try:
        running = True
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key in (pygame.K_ESCAPE, pygame.K_q):
                        running = False
                    elif event.key in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                        view.zoom(+1)
                    elif event.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                        view.zoom(-1)
                    elif event.key == pygame.K_c:
                        model.clear()
                elif event.type == pygame.MOUSEWHEEL:
                    view.zoom(+1 if event.y > 0 else -1)

            for batch in client.get_pending_packets():
                model.ingest(batch)

            view.draw(screen, source_label, client.stats.received_packets)
            pygame.display.flip()
            clock.tick(args.fps)
    except KeyboardInterrupt:
        pass
    finally:
        client.stop()
        pygame.quit()


if __name__ == "__main__":
    main()
