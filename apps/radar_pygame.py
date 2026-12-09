"""LiDAR radar visualization of the Geokret rover in pygame.

Run from the geokret-host root directory:
    uv run python -m apps.radar_pygame            settings from config/radar.toml
    uv run python -m apps.radar_pygame --fake     same, but with the simulated room

Settings are resolved in this order, later ones win: defaults in Settings,
the TOML config file (config/radar.toml or --config PATH), command line.

Controls:
    + / - / mouse wheel   view range
    S                     next radial scale (linear, power, logarithmic)
    [ / ] or Down / Up    decrease / increase the scale parameter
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
import sys
import tomllib
from dataclasses import dataclass, fields
from pathlib import Path

import pygame

from comms import Esp32Client, Transport, UdpTransport
from comms.fake_transport import FakeTransport
from radar import ANGLE_BINS, CellState, ScanModel
from radar.radial_scale import SCALE_KEYS, RadialScale, make_scales, ring_distances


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
MARGIN_PX = 40
STALE_LINK_S = 1.0
HALF_BIN_DEG = 0.5
FILL_MAX_GAP = 2


class RadarView:
    def __init__(
        self,
        model: ScanModel,
        view_cm: int,
        scales: list[RadialScale],
        scale_index: int = 0,
    ) -> None:
        self.model = model
        self.view_cm = view_cm
        self.scales = scales
        self.scale_index = scale_index
        self.font = pygame.font.Font(None, 22)
        self.font_small = pygame.font.Font(None, 18)

    @property
    def scale(self) -> RadialScale:
        return self.scales[self.scale_index]

    def next_scale(self) -> None:
        self.scale_index = (self.scale_index + 1) % len(self.scales)

    def adjust_scale(self, direction: int) -> None:
        self.scale.adjust(direction)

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

    def _radius_px(self, dist_cm: float, radius_px: float) -> float:
        return self.scale.forward(dist_cm / self.view_cm) * radius_px

    def _polar_px(self, angle_deg: float, r_px: float, layout) -> tuple[float, float]:
        cx, cy, _ = layout
        rad = math.radians(angle_deg)
        return cx + r_px * math.sin(rad), cy - r_px * math.cos(rad)

    def _to_screen(self, angle_deg: float, dist_cm: float, layout) -> tuple[float, float]:
        return self._polar_px(angle_deg, self._radius_px(dist_cm, layout[2]), layout)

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

        for d in ring_distances(self.scale, self.view_cm):
            self._draw_ring(surface, layout, self._radius_px(d, radius_px), d, RING)
        self._draw_ring(surface, layout, radius_px, self.view_cm, RING_LABEL)

    def _draw_ring(self, surface, layout, r_px: float, dist_cm: int, color) -> None:
        cx, cy, _ = layout
        pygame.draw.circle(surface, color, (cx, cy), r_px, width=1)
        label = self.font_small.render(f"{dist_cm} cm", True, RING_LABEL)
        off = r_px / math.sqrt(2)
        surface.blit(label, (cx + off + 3, cy - off - label.get_height()))

    def _draw_hits(self, surface: pygame.Surface, layout) -> None:
        cx, cy, radius_px = layout
        for angle, cell in enumerate(self.model.cells):
            if cell.state is not CellState.HIT:
                continue
            if cell.dist_cm <= self.view_cm:
                x, y = self._to_screen(angle, cell.dist_cm, layout)
                pygame.draw.circle(surface, HIT, (x, y), 2)
            else:
                inner = self._polar_px(angle, radius_px, layout)
                outer = self._polar_px(angle, radius_px + 8, layout)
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
            (f"skala: {self.scale.describe()}", TEXT),
        ]
        y = 10
        for text, color in lines:
            surface.blit(self.font.render(text, True, color), (10, y))
            y += 20

        help_text = self.font_small.render(
            "+/- lub kółko: zasięg   S: skala   [ ] lub strzałki: parametr skali   "
            "C: wyczyść   Esc: wyjście",
            True,
            RING_LABEL,
        )
        surface.blit(help_text, (10, surface.get_height() - help_text.get_height() - 8))


DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "radar.toml"


@dataclass(slots=True)
class Settings:
    fake: bool = False
    range_cm: int = 300
    fps: int = 30
    size_px: int = 900
    scale: str = "linear"
    gamma: float = 0.55
    log_k: float = 10.0


CONFIG_LAYOUT: dict[str, dict[str, str]] = {
    "source": {"fake": "fake"},
    "view": {"range_cm": "range_cm", "fps": "fps", "size_px": "size_px"},
    "scale": {"type": "scale", "gamma": "gamma", "log_k": "log_k"},
}


def apply_config_file(settings: Settings, path: Path) -> None:
    """Overwrite settings with the values present in a TOML config file.

    Unknown sections or keys only print a warning, so a typo is noticed
    but does not stop the program. Missing keys keep their current value.
    """
    with path.open("rb") as f:
        data = tomllib.load(f)

    types = {f.name: f.type for f in fields(Settings)}
    for section, values in data.items():
        layout = CONFIG_LAYOUT.get(section)
        if layout is None or not isinstance(values, dict):
            print(f"{path}: nieznana sekcja [{section}] - pomijam", file=sys.stderr)
            continue
        for key, value in values.items():
            name = layout.get(key)
            if name is None:
                print(f"{path}: nieznany klucz {section}.{key} - pomijam", file=sys.stderr)
                continue
            setattr(settings, name, _convert(value, types[name], f"{section}.{key}", path))


def _convert(value, type_name: str, where: str, path: Path):
    if type_name == "bool":
        if isinstance(value, bool):
            return value
    elif type_name == "int":
        if isinstance(value, int) and not isinstance(value, bool):
            return value
    elif type_name == "float":
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            return float(value)
    elif type_name == "str":
        if isinstance(value, str):
            return value
    raise SystemExit(f"{path}: {where} ma złą wartość {value!r} (oczekiwano {type_name})")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Wizualizacja radaru LiDAR łazika Geokret",
        epilog=f"Wartości domyślne pochodzą z {DEFAULT_CONFIG_PATH}; "
               "argumenty podane tutaj mają pierwszeństwo.",
    )
    parser.add_argument("--config", type=Path, default=None,
                        help="ścieżka do pliku konfiguracyjnego TOML")
    parser.add_argument("--fake", action=argparse.BooleanOptionalAction, default=None,
                        help="symulator (--fake) albo łazik przez UDP (--no-fake)")
    parser.add_argument("--range", dest="range_cm", type=int, default=None,
                        help="początkowy zasięg widoku w cm")
    parser.add_argument("--scale", choices=SCALE_KEYS, default=None,
                        help="początkowa skala promieniowa")
    parser.add_argument("--gamma", type=float, default=None,
                        help="wykładnik skali potęgowej")
    parser.add_argument("--log-k", dest="log_k", type=float, default=None,
                        help="parametr k skali logarytmicznej")
    parser.add_argument("--fps", type=int, default=None, help="klatki na sekundę")
    parser.add_argument("--size", dest="size_px", type=int, default=None,
                        help="rozmiar okna w px")
    return parser.parse_args()


def resolve_settings(args: argparse.Namespace) -> Settings:
    settings = Settings()

    if args.config is not None:
        if not args.config.is_file():
            raise SystemExit(f"Nie ma pliku konfiguracyjnego: {args.config}")
        apply_config_file(settings, args.config)
    elif DEFAULT_CONFIG_PATH.is_file():
        apply_config_file(settings, DEFAULT_CONFIG_PATH)

    for f in fields(Settings):
        value = getattr(args, f.name, None)
        if value is not None:
            setattr(settings, f.name, value)

    if settings.scale not in SCALE_KEYS:
        raise SystemExit(f"Nieznana skala {settings.scale!r}, dostępne: {', '.join(SCALE_KEYS)}")
    return settings


def main() -> None:
    settings = resolve_settings(parse_args())

    transport: Transport
    if settings.fake:
        transport, source_label = FakeTransport(), "symulator"
    else:
        transport, source_label = UdpTransport(), "UDP :8080"
    client = Esp32Client(transport)
    model = ScanModel()

    pygame.init()
    pygame.display.set_caption("Geokret radar")
    screen = pygame.display.set_mode((settings.size_px, settings.size_px), pygame.RESIZABLE)
    clock = pygame.time.Clock()
    scales = make_scales(gamma=settings.gamma, k=settings.log_k)
    view = RadarView(model, settings.range_cm, scales, SCALE_KEYS.index(settings.scale))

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
                    elif event.key == pygame.K_s:
                        view.next_scale()
                    elif event.key in (pygame.K_RIGHTBRACKET, pygame.K_UP):
                        view.adjust_scale(+1)
                    elif event.key in (pygame.K_LEFTBRACKET, pygame.K_DOWN):
                        view.adjust_scale(-1)
                elif event.type == pygame.MOUSEWHEEL:
                    view.zoom(+1 if event.y > 0 else -1)

            for batch in client.get_pending_packets():
                model.ingest(batch)

            view.draw(screen, source_label, client.stats.received_packets)
            pygame.display.flip()
            clock.tick(settings.fps)
    except KeyboardInterrupt:
        pass
    finally:
        client.stop()
        pygame.quit()


if __name__ == "__main__":
    main()