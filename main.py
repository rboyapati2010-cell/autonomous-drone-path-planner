"""AEGIS — airspace operations console for autonomous drone simulation.

Run with:  python main.py
Controls:  LMB no-fly toggle · RMB move target · Space pause · R reset · L log · M algorithm
"""

from __future__ import annotations

import math
import os
import time
from pathlib import Path

import pygame

from sim_engine import (
    DroneSimulation,
    MissionStatus,
    MovingThreat,
    SearchAlgorithm,
)

# ---------------------------------------------------------------------------
# Layout and palette — restrained aerospace mission-control theme
# ---------------------------------------------------------------------------
WIN_W, WIN_H = 1240, 820
MAP_X, MAP_Y = 28, 92
CELL = 20
MAP_W, MAP_H = 40 * CELL, 30 * CELL
MAP_RECT = pygame.Rect(MAP_X, MAP_Y, MAP_W, MAP_H)
SIDEBAR_RECT = pygame.Rect(848, 92, 364, 696)
FOOTER_RECT = pygame.Rect(MAP_X, 706, MAP_W, 82)
FPS = 60

BG = (8, 12, 18)                  # #080C12 obsidian
BG_LIFT = (10, 16, 24)
PANEL = (14, 21, 32)              # #0E1520 card surface
PANEL_ALT = (14, 21, 32)
PANEL_HI = (23, 35, 51)
BORDER = (35, 50, 72)             # #233248 thin aerospace border
BORDER_HI = (51, 72, 100)
GRID = (22, 32, 48)               # #162030 slate-blue grid
TEXT = (241, 245, 249)            # #F1F5F9 ice white
TEXT_MUTED = (148, 163, 184)      # #94A3B8 cool silver
TEXT_DIM = (91, 108, 129)
CYAN = (0, 229, 255)              # #00E5FF electric cyan
CYAN_DIM = (0, 91, 110)
GREEN = (0, 230, 118)             # #00E676 emerald
GREEN_DIM = (0, 88, 52)
RED = (255, 59, 92)               # #FF3B5C crimson coral
RED_DIM = (116, 27, 46)
COBALT = (59, 130, 246)           # #3B82F6 cobalt
WHITE = TEXT

STATUS_COLORS = {
    MissionStatus.READY: CYAN,
    MissionStatus.EN_ROUTE: CYAN,
    MissionStatus.PAUSED: CYAN,
    MissionStatus.HOLDING: COBALT,
    MissionStatus.COMPLETE: GREEN,
    MissionStatus.UNREACHABLE: RED,
    MissionStatus.DEPLETED: RED,
}
KIND_COLORS = {
    "success": GREEN,
    "warning": COBALT,
    "danger": RED,
    "info": TEXT_MUTED,
}


# ---------------------------------------------------------------------------
# Drawing helpers
# ---------------------------------------------------------------------------
def make_font(size: int, bold: bool = False, display: bool = False) -> pygame.font.Font:
    names = (
        "avenirnext,helveticaneue,dejavusans,arial"
        if display
        else "menlo,sfmono,consolas,dejavusansmono,couriernew"
    )
    path = pygame.font.match_font(names, bold=bold)
    return pygame.font.Font(path, size) if path else pygame.font.Font(None, size)


def draw_text(
    surface: pygame.Surface,
    font: pygame.font.Font,
    text: str,
    color: tuple[int, ...],
    pos: tuple[int, int],
    anchor: str = "topleft",
    alpha: int | None = None,
) -> pygame.Rect:
    image = font.render(str(text), True, color)
    if alpha is not None:
        image.set_alpha(alpha)
    rect = image.get_rect(**{anchor: pos})
    surface.blit(image, rect)
    return rect


def dashed_line(
    surface: pygame.Surface,
    color: tuple[int, ...],
    start: tuple[float, float],
    end: tuple[float, float],
    width: int = 1,
    dash: float = 7.0,
    gap: float = 5.0,
) -> None:
    x1, y1 = start
    x2, y2 = end
    length = math.hypot(x2 - x1, y2 - y1)
    if length <= 0.01:
        return
    ux, uy = (x2 - x1) / length, (y2 - y1) / length
    distance = 0.0
    while distance < length:
        segment = min(dash, length - distance)
        sx, sy = x1 + ux * distance, y1 + uy * distance
        ex, ey = x1 + ux * (distance + segment), y1 + uy * (distance + segment)
        pygame.draw.line(surface, color, (sx, sy), (ex, ey), width)
        distance += dash + gap


def lerp_color(
    a: tuple[int, int, int], b: tuple[int, int, int], amount: float
) -> tuple[int, int, int]:
    amount = max(0.0, min(1.0, amount))
    return (
        round(a[0] + (b[0] - a[0]) * amount),
        round(a[1] + (b[1] - a[1]) * amount),
        round(a[2] + (b[2] - a[2]) * amount),
    )


def truncate(font: pygame.font.Font, text: str, width: int) -> str:
    if font.size(text)[0] <= width:
        return text
    ellipsis = "..."
    while text and font.size(text + ellipsis)[0] > width:
        text = text[:-1]
    return text + ellipsis


def draw_panel(
    surface: pygame.Surface,
    rect: pygame.Rect,
    fill: tuple[int, ...] = PANEL,
    border: tuple[int, ...] = BORDER,
    radius: int = 4,
) -> None:
    pygame.draw.rect(surface, fill, rect, border_radius=radius)
    pygame.draw.rect(surface, border, rect, width=1, border_radius=radius)


def draw_bar(
    surface: pygame.Surface,
    rect: pygame.Rect,
    fraction: float,
    color: tuple[int, ...],
    track: tuple[int, ...] = PANEL_HI,
) -> None:
    pygame.draw.rect(surface, track, rect, border_radius=2)
    fill_width = max(0, min(rect.width, int(rect.width * fraction)))
    if fill_width:
        pygame.draw.rect(surface, color, (rect.x, rect.y, fill_width, rect.height), border_radius=2)


def compass_label(heading: float) -> str:
    labels = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")
    return labels[int((heading % 360.0 + 22.5) // 45.0) % 8]


# ---------------------------------------------------------------------------
# Application
# ---------------------------------------------------------------------------
class AegisApp:
    def __init__(self) -> None:
        pygame.init()
        pygame.display.set_caption("AEGIS // Airspace Operations Console")
        self.screen = pygame.display.set_mode((WIN_W, WIN_H))
        self.clock = pygame.time.Clock()
        self._set_window_icon()

        self.f_display = make_font(22, bold=True, display=True)
        self.f_title = make_font(18, bold=True, display=True)
        self.f_section = make_font(11, bold=True)
        self.f_label = make_font(10, bold=True)
        self.f_tiny = make_font(9)
        self.f_body = make_font(12)
        self.f_body_bold = make_font(12, bold=True)
        self.f_small = make_font(10)
        self.f_stat = make_font(25, bold=True)
        self.f_stat_sm = make_font(18, bold=True)
        self.f_status = make_font(18, bold=True, display=True)
        self.f_key = make_font(9, bold=True)

        self.sim = DroneSimulation()
        self.running = True
        self.hover_cell: tuple[int, int] | None = None
        self.toast_message = ""
        self.toast_kind = "info"
        self.toast_until = 0.0
        self.last_export: Path | None = None
        self.started_at = time.monotonic()
        self._frame = 0
        self._smoke_frames = int(os.environ.get("AEGIS_SMOKE_FRAMES", "0"))
        self._capture_path = os.environ.get("AEGIS_CAPTURE", "")
        self.map_mask = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        pygame.draw.rect(self.map_mask, (255, 255, 255, 255), (0, 0, MAP_W, MAP_H), border_radius=4)

        self.toast("SYSTEM READY // LMB: NO-FLY ZONE  ·  RMB: OBJECTIVE", "info", 4.5)

    def _set_window_icon(self) -> None:
        icon = pygame.Surface((32, 32), pygame.SRCALPHA)
        pygame.draw.rect(icon, PANEL_HI, (1, 1, 30, 30), border_radius=3)
        pygame.draw.rect(icon, BORDER_HI, (1, 1, 30, 30), 1, border_radius=3)
        pygame.draw.line(icon, CYAN, (16, 6), (16, 26), 1)
        pygame.draw.line(icon, CYAN, (6, 16), (26, 16), 1)
        pygame.draw.rect(icon, CYAN, (14, 14, 5, 5))
        pygame.display.set_icon(icon)

    # ------------------------------------------------------------------
    # Loop and input
    # ------------------------------------------------------------------
    def run(self) -> None:
        while self.running:
            dt = min(self.clock.tick(FPS) / 1000.0, 0.05)
            self._handle_events()
            if not self.running:
                break
            self.sim.update(dt)
            self._draw()
            pygame.display.flip()
            self._frame += 1

            if self._capture_path and self._frame == 90:
                pygame.image.save(self.screen, self._capture_path)
            if self._smoke_frames and self._frame >= self._smoke_frames:
                self.running = False
        pygame.quit()

    def _handle_events(self) -> None:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.KEYDOWN:
                self._handle_key(event.key)
            elif event.type == pygame.MOUSEMOTION:
                self.hover_cell = self._cell_from_screen(event.pos)
            elif event.type == pygame.MOUSEBUTTONDOWN:
                self._handle_click(event.pos, event.button)
            elif event.type == pygame.WINDOWLEAVE:
                self.hover_cell = None

    def _handle_key(self, key: int) -> None:
        if key in (pygame.K_ESCAPE, pygame.K_q):
            self.running = False
        elif key == pygame.K_SPACE:
            paused = self.sim.toggle_pause()
            self.toast("SIMULATION PAUSED" if paused else "SIMULATION RESUMED", "info")
        elif key == pygame.K_r:
            self.sim.reset()
            self.toast("MISSION RESET // AIRSPACE RESTORED", "success", 3.0)
        elif key == pygame.K_l:
            self._export_log()
        elif key == pygame.K_m:
            algorithm = self.sim.toggle_algorithm()
            search = self.sim.last_search
            if search is not None:
                self.toast(
                    f"{algorithm.value.upper()} // {search.nodes_explored} NODES"
                    f" // {search.solve_time_ms:.2f} MS",
                    "success",
                    4.0,
                )
            else:
                self.toast(f"PLANNER ACTIVE // {algorithm.value.upper()}", "success")

    def _handle_click(self, position: tuple[int, int], button: int) -> None:
        cell = self._cell_from_screen(position)
        if cell is None:
            return
        if button == 1:
            ok, message = self.sim.toggle_no_fly(cell)
            self.toast(message, "success" if ok else "warning")
        elif button == 3:
            ok, message = self.sim.set_target(cell)
            kind = "success" if ok else ("info" if "UNCHANGED" in message else "danger")
            self.toast(message, kind)

    def _export_log(self) -> None:
        try:
            output = self.sim.export_flight_log(Path.cwd() / "flight_log.csv")
            self.last_export = output
            self.toast(
                f"FLIGHT LOG SAVED // {output.name} // {len(self.sim.history)} SAMPLES",
                "success",
                4.0,
            )
        except OSError as exc:
            self.toast(f"EXPORT FAILED // {exc}", "danger", 5.0)

    # ------------------------------------------------------------------
    # Coordinates and notifications
    # ------------------------------------------------------------------
    def _cell_from_screen(self, position: tuple[int, int]) -> tuple[int, int] | None:
        if not MAP_RECT.collidepoint(position):
            return None
        x = (position[0] - MAP_RECT.x) // CELL
        y = (position[1] - MAP_RECT.y) // CELL
        if 0 <= x < self.sim.width and 0 <= y < self.sim.height:
            return int(x), int(y)
        return None

    def _w2m(self, point: tuple[float, float]) -> tuple[float, float]:
        return point[0] * CELL, point[1] * CELL

    def toast(self, message: str, kind: str = "info", seconds: float = 3.2) -> None:
        self.toast_message = message
        self.toast_kind = kind
        self.toast_until = time.monotonic() + seconds

    # ------------------------------------------------------------------
    # Ambient frame and header
    # ------------------------------------------------------------------
    def _build_ambient(self) -> pygame.Surface:
        ambient = pygame.Surface((WIN_W, WIN_H))
        top = (9, 13, 20)
        bottom = (7, 10, 15)
        for y in range(WIN_H):
            amount = y / max(1, WIN_H - 1)
            pygame.draw.line(ambient, lerp_color(top, bottom, amount), (0, y), (WIN_W, y))
        return ambient

    def _draw_ambient(self) -> None:
        if not hasattr(self, "_ambient"):
            self._ambient = self._build_ambient()
        self.screen.blit(self._ambient, (0, 0))

    def _draw_header(self) -> None:
        # Brand mark — restrained crosshair, no decorative orbit rings.
        cx, cy = 44, 36
        pygame.draw.rect(self.screen, PANEL, (cx - 14, cy - 14, 28, 28), border_radius=2)
        pygame.draw.rect(self.screen, BORDER_HI, (cx - 14, cy - 14, 28, 28), 1, border_radius=2)
        pygame.draw.line(self.screen, CYAN, (cx - 8, cy), (cx + 8, cy), 1)
        pygame.draw.line(self.screen, CYAN, (cx, cy - 8), (cx, cy + 8), 1)
        pygame.draw.rect(self.screen, CYAN, (cx - 1, cy - 1, 3, 3))

        draw_text(self.screen, self.f_display, "AEGIS", WHITE, (68, 16))
        draw_text(
            self.screen,
            self.f_tiny,
            "UNMANNED AIRCRAFT MISSION CONTROL",
            TEXT_MUTED,
            (69, 49),
        )

        status = self.sim.drone.status
        status_color = STATUS_COLORS.get(status, TEXT_MUTED)

        # Guidance mode
        pygame.draw.line(self.screen, BORDER, (944, 19), (944, 63), 1)
        active_color = CYAN if self.sim.is_active else TEXT_DIM
        pygame.draw.rect(self.screen, active_color, (956, 38, 6, 6))
        draw_text(self.screen, self.f_tiny, "GUIDANCE MODE", TEXT_MUTED, (970, 20))
        guidance = (
            "A* / EUCLIDEAN H"
            if self.sim.algorithm is SearchAlgorithm.ASTAR
            else "DIJKSTRA / ZERO H"
        )
        draw_text(
            self.screen,
            self.f_body_bold,
            guidance if self.sim.is_active else "STANDBY",
            TEXT,
            (970, 34),
        )

        # Mission elapsed time
        pygame.draw.line(self.screen, BORDER, (1102, 19), (1102, 63), 1)
        draw_text(self.screen, self.f_tiny, "MISSION ELAPSED", TEXT_MUTED, (1212, 19), "topright")
        minutes = int(self.sim.elapsed) // 60
        seconds = int(self.sim.elapsed) % 60
        tenths = int((self.sim.elapsed % 1) * 10)
        draw_text(
            self.screen,
            self.f_stat_sm,
            f"T+{minutes:02d}:{seconds:02d}.{tenths}",
            TEXT,
            (1212, 33),
            "topright",
        )
        draw_text(
            self.screen,
            self.f_tiny,
            f"{self.sim.drone.status.value}  ·  {self.sim.drone.replan_count:02d} REVISIONS",
            status_color,
            (1212, 55),
            "topright",
        )

        # Header rule
        pygame.draw.line(self.screen, BORDER, (28, 80), (1212, 80), 1)
        pygame.draw.line(self.screen, CYAN, (28, 80), (92, 80), 1)

    # ------------------------------------------------------------------
    # Airspace map
    # ------------------------------------------------------------------
    def _draw_weather(self, surface: pygame.Surface) -> None:
        fx = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        for (x, y), multiplier in self.sim.weather.items():
            rect = pygame.Rect(x * CELL, y * CELL, CELL, CELL)
            intensity = min(1.0, max(0.0, (multiplier - 1.0) / 3.2))
            pygame.draw.rect(fx, (*COBALT, 14 + int(12 * intensity)), rect)
            hatch = (*COBALT, 38 + int(26 * intensity))
            if (x * 3 + y * 5) % 4 != 0:
                pygame.draw.line(
                    fx, hatch, (rect.left + 3, rect.bottom - 3), (rect.right - 3, rect.top + 3), 1
                )
        surface.blit(fx, (0, 0))

    def _draw_no_fly(self, surface: pygame.Surface) -> None:
        fx = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        for x, y in self.sim.static_no_fly:
            rect = pygame.Rect(x * CELL, y * CELL, CELL, CELL)
            pygame.draw.rect(fx, (*RED, 24), rect)
            pygame.draw.line(
                fx, (*RED, 58), (rect.left + 4, rect.bottom - 4), (rect.right - 4, rect.top + 4), 1
            )
        surface.blit(fx, (0, 0))

    def _draw_grid(self, surface: pygame.Surface) -> None:
        for x in range(self.sim.width + 1):
            color = BORDER if x % 5 == 0 else GRID
            pygame.draw.line(surface, color, (x * CELL, 0), (x * CELL, MAP_H), 1)
        for y in range(self.sim.height + 1):
            color = BORDER if y % 5 == 0 else GRID
            pygame.draw.line(surface, color, (0, y * CELL), (MAP_W, y * CELL), 1)
        # Edge graduations every five cells.
        for x in range(0, self.sim.width, 5):
            pygame.draw.line(surface, BORDER_HI, (x * CELL, 0), (x * CELL, 4), 1)
        for y in range(0, self.sim.height, 5):
            pygame.draw.line(surface, BORDER_HI, (0, y * CELL), (4, y * CELL), 1)

    def _draw_range_rings(self, surface: pygame.Surface) -> None:
        """Static range rings around the home station; no rotating sweep."""

        fx = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        center = ((self.sim.start[0] + 0.5) * CELL, (self.sim.start[1] + 0.5) * CELL)
        for radius in (120, 240, 360, 480, 600):
            pygame.draw.circle(fx, (*CYAN, 12), center, radius, 1)
        # Small cardinal ticks on the outermost visible ring.
        for bearing in (0, 90, 180, 270):
            radians = math.radians(bearing)
            start = (center[0] + math.cos(radians) * 596, center[1] + math.sin(radians) * 596)
            end = (center[0] + math.cos(radians) * 606, center[1] + math.sin(radians) * 606)
            pygame.draw.line(fx, (*TEXT_MUTED, 40), start, end, 1)
        surface.blit(fx, (0, 0))

    def _draw_trail(self, surface: pygame.Surface) -> None:
        if len(self.sim.trail) < 2:
            return
        points = [self._w2m(point) for point in self.sim.trail]
        pygame.draw.lines(surface, CYAN, False, points, 2)
        for index in range(0, len(points), 32):
            pygame.draw.circle(surface, CYAN, points[index], 1)

    def _draw_route(self, surface: pygame.Surface) -> None:
        points = [self._w2m(point) for point in self.sim.remaining_route_points]
        if len(points) < 2:
            return
        pygame.draw.lines(surface, GREEN, False, points, 2)
        # Small waypoints communicate the weighted planner lattice path.
        for index, point in enumerate(points[1:]):
            if index % 2 == 0:
                x, y = int(point[0]), int(point[1])
                pygame.draw.rect(surface, GREEN, (x - 1, y - 1, 3, 3))
        # Direction chevron halfway along the route.
        mid_index = max(1, len(points) // 2)
        p0, p1 = points[mid_index - 1], points[mid_index]
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        length = math.hypot(dx, dy)
        if length > 1:
            ux, uy = dx / length, dy / length
            px, py = -uy, ux
            tip = (p1[0] + ux * 2, p1[1] + uy * 2)
            left = (tip[0] - ux * 7 + px * 4, tip[1] - uy * 7 + py * 4)
            right = (tip[0] - ux * 7 - px * 4, tip[1] - uy * 7 - py * 4)
            pygame.draw.polygon(surface, GREEN, (tip, left, right))

    def _draw_threat_zones(self, surface: pygame.Surface) -> None:
        fx = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        for threat in self.sim.threats:
            center = self._w2m(threat.position)
            radius = threat.radius * CELL
            safe_radius = (threat.radius + self.sim.config.threat_clearance) * CELL
            pygame.draw.circle(fx, (*RED, 22), center, radius)
            # Dashed outer safety envelope, drawn as small arc segments.
            for segment in range(0, 360, 12):
                rect = pygame.Rect(
                    center[0] - safe_radius,
                    center[1] - safe_radius,
                    safe_radius * 2,
                    safe_radius * 2,
                )
                pygame.draw.arc(
                    fx,
                    (*RED, 72),
                    rect,
                    math.radians(segment),
                    math.radians(segment + 7),
                    1,
                )
        surface.blit(fx, (0, 0))

        for threat in self.sim.threats:
            center = self._w2m(threat.position)
            radius = threat.radius * CELL
            pygame.draw.circle(surface, RED, center, radius, 1)
            pygame.draw.line(surface, RED, (center[0] - 4, center[1]), (center[0] + 4, center[1]), 1)
            pygame.draw.line(surface, RED, (center[0], center[1] - 4), (center[0], center[1] + 4), 1)

    def _draw_threat_labels(self, surface: pygame.Surface) -> None:
        for threat in self.sim.threats:
            center = self._w2m(threat.position)
            radius = threat.radius * CELL

            label = threat.label
            sub = f"R {threat.radius:.1f}"
            width = self.f_tiny.size(label)[0] + self.f_tiny.size(sub)[0] + 24
            x = int(max(5, min(MAP_W - width - 5, center[0] - width / 2)))
            above = center[1] - radius - 22
            y = int(above if above > 6 else center[1] + radius + 6)
            box = pygame.Rect(x, max(4, min(MAP_H - 20, y)), width, 17)
            pygame.draw.rect(surface, PANEL, box, border_radius=2)
            pygame.draw.rect(surface, RED_DIM, box, 1, border_radius=2)
            draw_text(surface, self.f_tiny, label, RED, (box.x + 5, box.y + 4))
            draw_text(
                surface,
                self.f_tiny,
                sub,
                TEXT_MUTED,
                (box.right - 5, box.y + 4),
                "topright",
            )

    def _draw_start(self, surface: pygame.Surface) -> None:
        center = self._w2m((self.sim.start[0] + 0.5, self.sim.start[1] + 0.5))
        pygame.draw.circle(surface, CYAN, center, 7, 1)
        pygame.draw.circle(surface, CYAN, center, 1)
        for start, end in (
            ((center[0] - 10, center[1]), (center[0] - 4, center[1])),
            ((center[0] + 4, center[1]), (center[0] + 10, center[1])),
            ((center[0], center[1] - 10), (center[0], center[1] - 4)),
            ((center[0], center[1] + 4), (center[0], center[1] + 10)),
        ):
            pygame.draw.line(surface, CYAN_DIM, start, end, 1)
        draw_text(surface, self.f_tiny, "HOME", TEXT_MUTED, (center[0], center[1] + 13), "midtop")

    def _draw_target(self, surface: pygame.Surface) -> None:
        center = self._w2m((self.sim.target[0] + 0.5, self.sim.target[1] + 0.5))
        status = self.sim.drone.status
        color = RED if status in (MissionStatus.UNREACHABLE, MissionStatus.DEPLETED) else GREEN
        half, arm = 7, 4
        x, y = int(center[0]), int(center[1])
        # Corner brackets, the standard objective designation symbol.
        for sx, sy in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
            corner_x, corner_y = x + sx * half, y + sy * half
            pygame.draw.line(surface, color, (corner_x, corner_y), (corner_x - sx * arm, corner_y), 1)
            pygame.draw.line(surface, color, (corner_x, corner_y), (corner_x, corner_y - sy * arm), 1)
        pygame.draw.line(surface, color, (x - 12, y), (x - 8, y), 1)
        pygame.draw.line(surface, color, (x + 8, y), (x + 12, y), 1)
        pygame.draw.line(surface, color, (x, y - 12), (x, y - 8), 1)
        pygame.draw.line(surface, color, (x, y + 8), (x, y + 12), 1)
        pygame.draw.circle(surface, color, center, 1)

        label = f"TGT-{self.sim.target[0]:02d}/{self.sim.target[1]:02d}"
        label_width = self.f_tiny.size(label)[0] + 10
        box_y = center[1] - 31 if center[1] > 34 else center[1] + 18
        box = pygame.Rect(
            int(max(5, min(MAP_W - label_width - 5, center[0] - label_width / 2))),
            int(box_y),
            label_width,
            16,
        )
        pygame.draw.rect(surface, PANEL, box, border_radius=2)
        pygame.draw.rect(surface, GREEN_DIM if color == GREEN else RED_DIM, box, 1, border_radius=2)
        draw_text(
            surface,
            self.f_tiny,
            label,
            GREEN if color == GREEN else RED,
            (box.centerx, box.y + 3),
            "midtop",
        )

    def _draw_drone(self, surface: pygame.Surface) -> None:
        center = self._w2m(self.sim.position)
        heading = math.radians(self.sim.drone.heading_deg)
        forward = (math.sin(heading), -math.cos(heading))
        right = (math.cos(heading), math.sin(heading))

        # Heading leader
        tail = (
            center[0] + forward[0] * 9,
            center[1] + forward[1] * 9,
        )
        head = (
            center[0] + forward[0] * 30,
            center[1] + forward[1] * 30,
        )
        dashed_line(surface, CYAN_DIM, tail, head, 1, 4, 4)

        # Aircraft symbol
        pygame.draw.circle(surface, CYAN, center, 7, 1)
        tip = (center[0] + forward[0] * 9, center[1] + forward[1] * 9)
        left = (
            center[0] - forward[0] * 5 + right[0] * 4,
            center[1] - forward[1] * 5 + right[1] * 4,
        )
        right_wing = (
            center[0] - forward[0] * 5 - right[0] * 4,
            center[1] - forward[1] * 5 - right[1] * 4,
        )
        pygame.draw.polygon(surface, CYAN_DIM, (tip, left, right_wing))
        pygame.draw.polygon(surface, CYAN, (tip, left, right_wing), 1)
        pygame.draw.circle(surface, TEXT, center, 1)

        label_x = int(max(4, min(MAP_W - 58, center[0] + 13)))
        label_y = int(max(4, center[1] - 23))
        box = pygame.Rect(label_x, label_y, 54, 16)
        pygame.draw.rect(surface, PANEL, box, border_radius=2)
        pygame.draw.rect(surface, CYAN_DIM, box, 1, border_radius=2)
        draw_text(surface, self.f_tiny, "DRN-01", CYAN, (box.x + 5, box.y + 3))

    def _draw_hover(self, surface: pygame.Surface) -> None:
        if self.hover_cell is None:
            return
        x, y = self.hover_cell
        cell = self.hover_cell
        if cell == self.sim.target:
            color = CYAN
            action = "OBJECTIVE POSITION"
        elif cell == self.sim.start:
            color = CYAN
            action = "HOME STATION"
        elif cell in self.sim.static_no_fly:
            color = COBALT
            action = "LMB: REMOVE NO-FLY ZONE"
        else:
            color = TEXT_MUTED
            action = "LMB: NO-FLY ZONE  ·  RMB: OBJECTIVE"
        rect = pygame.Rect(x * CELL, y * CELL, CELL, CELL)
        pygame.draw.rect(surface, (*color[:3],), rect, 1)
        pygame.draw.rect(surface, PANEL, (rect.x + 1, rect.y + 1, CELL - 2, CELL - 2), 1)
        pygame.draw.line(surface, color, (rect.x - 2, rect.centery), (rect.x + 4, rect.centery), 1)
        pygame.draw.line(surface, color, (rect.right - 4, rect.centery), (rect.right + 2, rect.centery), 1)
        pygame.draw.line(surface, color, (rect.centerx, rect.y - 2), (rect.centerx, rect.y + 4), 1)
        pygame.draw.line(surface, color, (rect.centerx, rect.bottom - 4), (rect.centerx, rect.bottom + 2), 1)

        text = f"GRID {x:02d}/{y:02d}  ·  {action}"
        width = self.f_tiny.size(text)[0] + 18
        box = pygame.Rect(12, MAP_H - 29, width, 19)
        pygame.draw.rect(surface, BG, box, border_radius=2)
        pygame.draw.rect(surface, BORDER, box, 1, border_radius=2)
        draw_text(surface, self.f_tiny, text, color, (box.x + 8, box.y + 4))

    def _draw_map_chrome(self, surface: pygame.Surface) -> None:
        # Sector tag
        tag = pygame.Rect(12, 12, 246, 24)
        pygame.draw.rect(surface, PANEL, tag, border_radius=2)
        pygame.draw.rect(surface, BORDER, tag, 1, border_radius=2)
        pygame.draw.rect(surface, CYAN, (21, 21, 6, 6))
        draw_text(surface, self.f_tiny, "AIRSPACE SECTOR 07", TEXT_MUTED, (33, 19))
        draw_text(
            surface,
            self.f_tiny,
            "40 × 30 CELLS",
            TEXT_DIM,
            (tag.right - 8, tag.y + 8),
            "topright",
        )

        # Map legend
        legend_items = (
            (RED, "NO-FLY"),
            (COBALT, "WEATHER"),
            (RED, "THREAT"),
            (GREEN, "ROUTE"),
        )
        start_x = MAP_W - 258
        legend = pygame.Rect(start_x, 12, 246, 24)
        pygame.draw.rect(surface, PANEL, legend, border_radius=2)
        pygame.draw.rect(surface, BORDER, legend, 1, border_radius=2)
        cursor = start_x + 9
        for color, label in legend_items:
            pygame.draw.rect(surface, color, (cursor, 20, 6, 6))
            cursor += 11
            draw_text(surface, self.f_tiny, label, TEXT_MUTED, (cursor, 18))
            cursor += self.f_tiny.size(label)[0] + 14

    def _draw_state_alerts(self, surface: pygame.Surface) -> None:
        status = self.sim.drone.status
        if status == MissionStatus.PAUSED:
            shade = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
            shade.fill((3, 6, 10, 160))
            surface.blit(shade, (0, 0))
            panel = pygame.Rect(MAP_W // 2 - 190, MAP_H // 2 - 42, 380, 84)
            pygame.draw.rect(surface, PANEL, panel, border_radius=3)
            pygame.draw.rect(surface, BORDER_HI, panel, 1, border_radius=3)
            pygame.draw.rect(surface, CYAN, (panel.x, panel.y, 2, panel.height))
            draw_text(
                surface,
                self.f_title,
                "SIMULATION PAUSED",
                WHITE,
                (panel.x + 22, panel.y + 20),
            )
            draw_text(
                surface,
                self.f_tiny,
                "MISSION ELAPSED HOLDING  ·  PRESS SPACE TO RESUME",
                TEXT_MUTED,
                (panel.x + 22, panel.y + 47),
            )
            return

        if status in (MissionStatus.HOLDING, MissionStatus.UNREACHABLE, MissionStatus.DEPLETED):
            if status == MissionStatus.HOLDING:
                color, message = COBALT, "THREAT CORRIDOR ACTIVE  //  AUTONOMY HOLD"
            elif status == MissionStatus.DEPLETED:
                color, message = RED, "BATTERY DEPLETED  //  MISSION UNAVAILABLE"
            else:
                color, message = RED, "NO ROUTE AVAILABLE  //  ADJUST AIRSPACE OR OBJECTIVE"
            width = self.f_small.size(message)[0] + 28
            box = pygame.Rect(MAP_W // 2 - width // 2, 46, width, 24)
            pygame.draw.rect(surface, PANEL, box, border_radius=2)
            pygame.draw.rect(surface, color, box, 1, border_radius=2)
            draw_text(surface, self.f_small, message, color, (box.centerx, box.y + 6), "midtop")
        elif status == MissionStatus.COMPLETE:
            message = "OBJECTIVE REACHED  //  MISSION COMPLETE"
            width = self.f_small.size(message)[0] + 28
            box = pygame.Rect(MAP_W // 2 - width // 2, 46, width, 24)
            pygame.draw.rect(surface, PANEL, box, border_radius=2)
            pygame.draw.rect(surface, GREEN_DIM, box, 1, border_radius=2)
            draw_text(surface, self.f_small, message, GREEN, (box.centerx, box.y + 6), "midtop")

    def _draw_map(self) -> None:
        surface = pygame.Surface((MAP_W, MAP_H)).convert_alpha()
        surface.fill(BG)
        self._draw_weather(surface)
        self._draw_no_fly(surface)
        self._draw_grid(surface)
        self._draw_range_rings(surface)
        self._draw_threat_zones(surface)
        self._draw_trail(surface)
        self._draw_route(surface)
        self._draw_threat_labels(surface)
        self._draw_start(surface)
        self._draw_target(surface)
        self._draw_drone(surface)
        self._draw_hover(surface)
        self._draw_map_chrome(surface)
        self._draw_state_alerts(surface)

        surface.blit(self.map_mask, (0, 0), special_flags=pygame.BLEND_RGBA_MULT)
        self.screen.blit(surface, MAP_RECT.topleft)
        pygame.draw.rect(self.screen, BORDER, MAP_RECT, 1, border_radius=4)

    def _draw_sidebar(self) -> None:
        x, y, w, h = SIDEBAR_RECT
        draw_panel(self.screen, SIDEBAR_RECT, PANEL, BORDER, 4)
        pygame.draw.line(self.screen, CYAN, (x + 1, y + 1), (x + 49, y + 1), 1)

        inner = x + 20
        right = x + w - 20
        status = self.sim.drone.status
        status_color = STATUS_COLORS.get(status, TEXT_MUTED)

        draw_text(self.screen, self.f_tiny, "MISSION STATUS", TEXT_MUTED, (inner, 110))
        draw_text(self.screen, self.f_tiny, "SECTOR 07", TEXT_DIM, (right, 110), "topright")
        pygame.draw.rect(self.screen, status_color, (inner, 130, 3, 22))
        draw_text(self.screen, self.f_status, status.value, status_color, (inner + 12, 128))
        live_color = status_color if self.sim.is_active else TEXT_DIM
        if self.sim.is_active:
            pygame.draw.rect(self.screen, live_color, (right - 40, 138, 6, 6))
            draw_text(self.screen, self.f_tiny, "ACTIVE", live_color, (right, 135), "topright")
        else:
            draw_text(self.screen, self.f_tiny, "INACTIVE", TEXT_DIM, (right, 135), "topright")
        pygame.draw.line(self.screen, BORDER, (inner, 160), (right, 160), 1)

        draw_text(self.screen, self.f_section, "FLIGHT TELEMETRY", TEXT_MUTED, (inner, 169))
        draw_text(self.screen, self.f_tiny, "UPDATE 60 HZ", TEXT_DIM, (right, 171), "topright")

        # Position card
        position_card = pygame.Rect(inner, 186, w - 40, 56)
        draw_panel(self.screen, position_card, PANEL_ALT, BORDER, 3)
        draw_text(self.screen, self.f_tiny, "WORLD POSITION", TEXT_MUTED, (position_card.x + 11, position_card.y + 9))
        draw_text(
            self.screen,
            self.f_tiny,
            f"CELL {self.sim.cell_at_drone()[0]:02d}/{self.sim.cell_at_drone()[1]:02d}"
            f"  ·  OBJ {self.sim.target[0]:02d}/{self.sim.target[1]:02d}",
            TEXT_DIM,
            (position_card.right - 10, position_card.y + 9),
            "topright",
        )
        draw_text(
            self.screen,
            self.f_stat_sm,
            f"X {self.sim.drone.x:05.1f}   Y {self.sim.drone.y:05.1f}",
            CYAN,
            (position_card.x + 11, position_card.y + 27),
        )

        # Heading and speed cards
        half_w = (w - 40 - 10) // 2
        heading_card = pygame.Rect(inner, 250, half_w, 62)
        speed_card = pygame.Rect(inner + half_w + 10, 250, half_w, 62)
        for card, label in ((heading_card, "HEADING"), (speed_card, "GROUND SPEED")):
            draw_panel(self.screen, card, PANEL_ALT, BORDER, 3)
            draw_text(self.screen, self.f_tiny, label, TEXT_MUTED, (card.x + 10, card.y + 8))
        draw_text(
            self.screen,
            self.f_stat,
            f"{self.sim.drone.heading_deg:03.0f}°",
            CYAN,
            (heading_card.x + 10, heading_card.y + 27),
        )
        draw_text(
            self.screen,
            self.f_body_bold,
            compass_label(self.sim.drone.heading_deg),
            CYAN,
            (heading_card.right - 10, heading_card.y + 21),
            "topright",
        )
        draw_text(
            self.screen,
            self.f_tiny,
            "TRUE NORTH",
            TEXT_DIM,
            (heading_card.right - 10, heading_card.y + 38),
            "topright",
        )
        draw_text(
            self.screen,
            self.f_stat,
            f"{self.sim.drone.speed:.1f}",
            CYAN,
            (speed_card.x + 10, speed_card.y + 27),
        )
        draw_text(
            self.screen,
            self.f_tiny,
            "CELLS/S",
            TEXT_DIM,
            (speed_card.right - 10, speed_card.y + 8),
            "topright",
        )

        # Battery card
        battery_card = pygame.Rect(inner, 320, w - 40, 54)
        draw_panel(self.screen, battery_card, PANEL_ALT, BORDER, 3)
        battery = max(0.0, min(100.0, self.sim.drone.battery))
        battery_color = CYAN if battery > 50 else COBALT if battery > 20 else RED
        draw_text(self.screen, self.f_tiny, "BATTERY STATE", TEXT_MUTED, (battery_card.x + 10, battery_card.y + 8))
        draw_text(
            self.screen,
            self.f_body_bold,
            f"{battery:05.1f}%",
            battery_color,
            (battery_card.right - 10, battery_card.y + 7),
            "topright",
        )
        draw_bar(
            self.screen,
            pygame.Rect(battery_card.x + 10, battery_card.y + 27, battery_card.width - 20, 7),
            battery / 100.0,
            battery_color,
        )
        draw_text(self.screen, self.f_tiny, "6S LI-ION", TEXT_DIM, (battery_card.x + 10, battery_card.y + 40))
        draw_text(
            self.screen,
            self.f_tiny,
            "NOMINAL" if battery > 40 else "LOW RESERVE",
            battery_color if battery <= 40 else TEXT_DIM,
            (battery_card.right - 10, battery_card.y + 40),
            "topright",
        )

        # Compact mission stats
        stats_card = pygame.Rect(inner, 382, w - 40, 46)
        draw_panel(self.screen, stats_card, PANEL, BORDER, 3)
        third = stats_card.width // 3
        stats = (
            ("REPLANS", f"{self.sim.drone.replan_count:02d}", COBALT if self.sim.drone.replan_count else TEXT),
            ("ROUTE WPT", f"{len(self.sim.path):02d}", TEXT),
            ("ELAPSED", f"{int(self.sim.elapsed) // 60:02d}:{int(self.sim.elapsed) % 60:02d}", TEXT),
        )
        for index, (label, value, color) in enumerate(stats):
            sx = stats_card.x + index * third
            if index:
                pygame.draw.line(self.screen, BORDER, (sx, stats_card.y + 9), (sx, stats_card.bottom - 9), 1)
            draw_text(self.screen, self.f_tiny, label, TEXT_DIM, (sx + 10, stats_card.y + 8))
            draw_text(self.screen, self.f_body_bold, value, color, (sx + 10, stats_card.y + 24))

        pygame.draw.line(self.screen, BORDER, (inner, 440), (right, 440), 1)

        # Threat tracks
        draw_text(self.screen, self.f_section, "TRACKED THREATS", TEXT_MUTED, (inner, 449))
        draw_text(
            self.screen,
            self.f_tiny,
            f"{len(self.sim.threats):02d} ACTIVE",
            RED,
            (right, 451),
            "topright",
        )
        for index, threat in enumerate(self.sim.threats[:3]):
            row_y = 468 + index * 23
            pygame.draw.rect(self.screen, RED, (inner + 1, row_y + 4, 6, 6))
            draw_text(self.screen, self.f_tiny, threat.label, (255, 122, 143), (inner + 14, row_y))
            draw_text(self.screen, self.f_tiny, f"R {threat.radius:.1f}", TEXT_DIM, (inner + 66, row_y))
            draw_text(
                self.screen,
                self.f_tiny,
                f"X{threat.x:04.1f}  Y{threat.y:04.1f}",
                TEXT_MUTED,
                (right, row_y),
                "topright",
            )

        pygame.draw.line(self.screen, BORDER, (inner, 538), (right, 538), 1)

        # Event feed
        draw_text(self.screen, self.f_section, "EVENT LOG", TEXT_MUTED, (inner, 547))
        draw_text(self.screen, self.f_tiny, "MISSION RECORD", TEXT_DIM, (right, 549), "topright")
        recent = self.sim.events[-4:]
        for index, event in enumerate(recent):
            row_y = 570 + index * 18
            color = KIND_COLORS.get(event.kind, TEXT_MUTED)
            pygame.draw.circle(self.screen, color, (inner + 2, row_y + 5), 1)
            draw_text(
                self.screen,
                self.f_tiny,
                f"+{event.elapsed_s:05.1f}",
                TEXT_DIM,
                (inner + 9, row_y),
            )
            draw_text(
                self.screen,
                self.f_tiny,
                truncate(self.f_tiny, event.message, w - 104),
                color,
                (inner + 53, row_y),
            )

        pygame.draw.line(self.screen, BORDER, (inner, 649), (right, 649), 1)
        draw_text(self.screen, self.f_tiny, "SEARCH BENCHMARK", TEXT_DIM, (inner, 656))
        draw_text(self.screen, self.f_tiny, "NODES / MS", TEXT_DIM, (right, 656), "topright")

        astar = self.sim.benchmark_by_algorithm.get(SearchAlgorithm.ASTAR)
        dijkstra = self.sim.benchmark_by_algorithm.get(SearchAlgorithm.DIJKSTRA)
        rows = (
            (SearchAlgorithm.ASTAR, "A* / EUCLIDEAN H", astar, 670),
            (SearchAlgorithm.DIJKSTRA, "DIJKSTRA / ZERO H", dijkstra, 684),
        )
        for algorithm, label, benchmark, row_y in rows:
            active = self.sim.algorithm is algorithm
            color = CYAN if active else TEXT_MUTED
            if active:
                pygame.draw.rect(self.screen, CYAN, (inner - 8, row_y + 1, 2, 10))
            draw_text(self.screen, self.f_tiny, label, color, (inner, row_y))
            metrics = (
                f"{benchmark.nodes_explored} NODES  ·  {benchmark.solve_time_ms:.2f} MS"
                if benchmark is not None
                else "—"
            )
            draw_text(
                self.screen,
                self.f_tiny,
                metrics,
                color if active else TEXT_DIM,
                (right, row_y),
                "topright",
            )

        # Export affordance
        key_rect = pygame.Rect(inner, 700, 21, 18)
        pygame.draw.rect(self.screen, PANEL_HI, key_rect, border_radius=2)
        pygame.draw.rect(self.screen, BORDER_HI, key_rect, 1, border_radius=2)
        draw_text(self.screen, self.f_key, "L", WHITE, key_rect.center, "center")
        draw_text(self.screen, self.f_label, "EXPORT FLIGHT LOG", TEXT, (inner + 29, 701))
        draw_text(self.screen, self.f_tiny, "CSV TELEMETRY", TEXT_DIM, (right, 704), "topright")
        filename = self.last_export.name if self.last_export else "flight_log.csv"
        draw_text(self.screen, self.f_tiny, filename, TEXT_DIM, (inner, 727))
        draw_text(
            self.screen,
            self.f_tiny,
            f"{len(self.sim.history):03d} SAMPLES BUFFERED",
            TEXT_DIM,
            (right, 727),
            "topright",
        )
        draw_text(
            self.screen,
            self.f_tiny,
            "SPACE: PAUSE  ·  R: RESET  ·  M: ALGORITHM  ·  ESC: QUIT",
            TEXT_DIM,
            (inner, 751),
        )

    def _draw_footer(self) -> None:
        draw_panel(self.screen, FOOTER_RECT, PANEL, BORDER, 4)
        x, y, w, h = FOOTER_RECT
        draw_text(self.screen, self.f_section, "OPERATOR CONTROLS", TEXT_MUTED, (x + 16, y + 12))
        draw_text(
            self.screen,
            self.f_tiny,
            "MOUSE AND KEYBOARD INPUT",
            TEXT_DIM,
            (x + w - 16, y + 14),
            "topright",
        )
        pygame.draw.line(self.screen, BORDER, (x + 16, y + 31), (x + w - 16, y + 31), 1)

        controls = (
            ("LMB", "NO-FLY"),
            ("RMB", "OBJECTIVE"),
            ("SPACE", "PAUSE"),
            ("R", "RESET"),
            ("L", "EXPORT"),
            ("M", "ALGORITHM"),
            ("ESC", "QUIT"),
        )
        cursor = x + 16
        for key, action in controls:
            key_width = self.f_key.size(key)[0] + 12
            key_rect = pygame.Rect(cursor, y + 44, key_width, 20)
            pygame.draw.rect(self.screen, PANEL_HI, key_rect, border_radius=2)
            pygame.draw.rect(self.screen, BORDER_HI, key_rect, 1, border_radius=2)
            draw_text(self.screen, self.f_key, key, TEXT, key_rect.center, "center")
            draw_text(self.screen, self.f_tiny, action, TEXT_MUTED, (key_rect.right + 7, y + 49))
            cursor = key_rect.right + 7 + self.f_tiny.size(action)[0] + 17

        draw_text(
            self.screen,
            self.f_tiny,
            "SIMULATION PAUSED" if self.sim.paused else "CONSOLE READY",
            COBALT if self.sim.paused else TEXT_MUTED,
            (x + w - 16, y + 49),
            "topright",
        )

    def _draw_toast(self) -> None:
        remaining = self.toast_until - time.monotonic()
        if not self.toast_message or remaining <= 0:
            return
        color = KIND_COLORS.get(self.toast_kind, TEXT_MUTED)
        message = truncate(self.f_small, self.toast_message, MAP_W - 120)
        width = self.f_small.size(message)[0] + 58
        box = pygame.Rect(0, 0, width, 30)
        box.centerx = MAP_RECT.centerx
        box.bottom = MAP_RECT.bottom - 16
        alpha = 245 if remaining > 0.5 else int(245 * remaining / 0.5)
        panel = pygame.Surface(box.size, pygame.SRCALPHA)
        pygame.draw.rect(panel, (*PANEL, alpha), (0, 0, box.width, box.height), border_radius=2)
        pygame.draw.rect(panel, (*BORDER, alpha), (0, 0, box.width, box.height), 1, border_radius=2)
        pygame.draw.rect(panel, (*color, alpha), (0, 0, 2, box.height))
        self.screen.blit(panel, box.topleft)
        pygame.draw.rect(self.screen, color, (box.x + 14, box.centery - 3, 6, 6))
        draw_text(
            self.screen,
            self.f_small,
            message,
            TEXT,
            (box.x + 28, box.centery),
            "midleft",
        )

    def _draw(self) -> None:
        self.screen.fill(BG)
        self._draw_ambient()
        self._draw_header()
        self._draw_map()
        self._draw_sidebar()
        self._draw_footer()
        self._draw_toast()


if __name__ == "__main__":
    AegisApp().run()
