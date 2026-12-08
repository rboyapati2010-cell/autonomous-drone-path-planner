"""AEGIS — dark-mode tactical radar UI for the autonomous drone simulation.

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
    SearchBenchmark,
)

# ---------------------------------------------------------------------------
# Layout and palette — Lockheed / modern aerospace tactical dark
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
COBALT_DIM = (28, 62, 120)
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
    radius: int = 10,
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
    pygame.draw.rect(surface, track, rect, border_radius=3)
    fill_width = max(0, min(rect.width, int(rect.width * fraction)))
    if fill_width:
        pygame.draw.rect(surface, color, (rect.x, rect.y, fill_width, rect.height), border_radius=3)


def compass_label(heading: float) -> str:
    labels = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")
    return labels[int((heading % 360.0 + 22.5) // 45.0) % 8]


# ---------------------------------------------------------------------------
# Application
# ---------------------------------------------------------------------------
class AegisApp:
    def __init__(self) -> None:
        pygame.init()
        pygame.display.set_caption("AEGIS // Autonomous Airspace Command")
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
        pygame.draw.rect(self.map_mask, (255, 255, 255, 255), (0, 0, MAP_W, MAP_H), border_radius=12)

        self.toast("AUTONOMY ONLINE // LMB: NO-FLY   RMB: TARGET", "info", 4.5)

    def _set_window_icon(self) -> None:
        icon = pygame.Surface((32, 32), pygame.SRCALPHA)
        pygame.draw.circle(icon, PANEL_HI, (16, 16), 15)
        pygame.draw.circle(icon, CYAN, (16, 16), 11, 1)
        pygame.draw.circle(icon, CYAN, (16, 16), 5, 1)
        pygame.draw.line(icon, CYAN, (16, 3), (16, 29), 1)
        pygame.draw.line(icon, CYAN, (3, 16), (29, 16), 1)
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
                self.toast(f"SEARCH CORE // {algorithm.value.upper()}", "success")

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
        top = (10, 16, 26)
        bottom = (5, 8, 13)
        for y in range(WIN_H):
            amount = y / max(1, WIN_H - 1)
            pygame.draw.line(ambient, lerp_color(top, bottom, amount), (0, y), (WIN_W, y))
        glow = pygame.Surface((WIN_W, WIN_H), pygame.SRCALPHA)
        pygame.draw.ellipse(glow, (*CYAN, 12), (-280, -320, 1100, 700))
        pygame.draw.ellipse(glow, (*COBALT, 16), (760, -400, 820, 720))
        ambient.blit(glow, (0, 0))
        scan = pygame.Surface((WIN_W, WIN_H), pygame.SRCALPHA)
        for y in range(0, WIN_H, 4):
            pygame.draw.line(scan, (0, 0, 0, 22), (0, y), (WIN_W, y))
        ambient.blit(scan, (0, 0))
        return ambient

    def _draw_ambient(self) -> None:
        if not hasattr(self, "_ambient"):
            self._ambient = self._build_ambient()
        self.screen.blit(self._ambient, (0, 0))

    def _draw_header(self) -> None:
        # Brand mark
        cx, cy = 48, 40
        pygame.draw.circle(self.screen, PANEL_HI, (cx, cy), 17)
        pygame.draw.circle(self.screen, CYAN_DIM, (cx, cy), 17, 1)
        pygame.draw.circle(self.screen, CYAN, (cx, cy), 9, 1)
        pygame.draw.circle(self.screen, CYAN, (cx, cy), 2)
        pygame.draw.line(self.screen, CYAN_DIM, (cx - 22, cy), (cx - 12, cy), 1)
        pygame.draw.line(self.screen, CYAN_DIM, (cx + 12, cy), (cx + 22, cy), 1)
        pygame.draw.line(self.screen, CYAN_DIM, (cx, cy - 22), (cx, cy - 12), 1)
        pygame.draw.line(self.screen, CYAN_DIM, (cx, cy + 12), (cx, cy + 22), 1)

        draw_text(self.screen, self.f_display, "AEGIS", WHITE, (78, 20))
        draw_text(self.screen, self.f_section, "// TACTICAL OS", CYAN, (162, 29))
        draw_text(
            self.screen,
            self.f_tiny,
            "AUTONOMOUS AIRSPACE COMMAND  ·  SECTOR 07",
            TEXT_MUTED,
            (79, 49),
        )

        status = self.sim.drone.status
        status_color = STATUS_COLORS.get(status, TEXT_MUTED)
        now = time.monotonic() - self.started_at
        pulse = 0.45 + 0.55 * (0.5 + 0.5 * math.sin(now * 3.4))

        # Link state
        pygame.draw.line(self.screen, BORDER, (944, 19), (944, 63), 1)
        dot_color = (*CYAN,)
        pygame.draw.circle(self.screen, CYAN_DIM, (966, 30), 6)
        pygame.draw.circle(
            self.screen,
            lerp_color(CYAN_DIM, dot_color, pulse),
            (966, 30),
            3,
        )
        draw_text(self.screen, self.f_tiny, "AUTONOMY LINK", TEXT_MUTED, (982, 20))
        draw_text(
            self.screen,
            self.f_body_bold,
            f"{self.sim.algorithm.value.upper()} ONLINE"
            if self.sim.is_active
            else "STANDBY",
            status_color,
            (982, 36),
        )

        # Mission clock
        pygame.draw.line(self.screen, BORDER, (1102, 19), (1102, 63), 1)
        draw_text(self.screen, self.f_tiny, "MISSION CLOCK", TEXT_MUTED, (1212, 19), "topright")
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

        # Header rule and accent segments
        pygame.draw.line(self.screen, BORDER, (28, 80), (1212, 80), 1)
        pygame.draw.line(self.screen, CYAN, (28, 80), (118, 80), 1)
        pygame.draw.line(self.screen, COBALT, (118, 80), (156, 80), 1)
        pygame.draw.line(self.screen, BORDER_HI, (1120, 80), (1212, 80), 1)

    # ------------------------------------------------------------------
    # Tactical map
    # ------------------------------------------------------------------
    def _draw_weather(self, surface: pygame.Surface) -> None:
        fx = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        for (x, y), multiplier in self.sim.weather.items():
            rect = pygame.Rect(x * CELL, y * CELL, CELL, CELL)
            intensity = min(1.0, max(0.0, (multiplier - 1.0) / 3.2))
            pygame.draw.rect(fx, (*COBALT, 18 + int(17 * intensity)), rect)
            hatch = (*COBALT, 62 + int(44 * intensity))
            if (x * 3 + y * 5) % 4 != 0:
                pygame.draw.line(
                    fx, hatch, (rect.left + 3, rect.bottom - 3), (rect.right - 3, rect.top + 3), 1
                )
            if (x + y * 2) % 7 == 0:
                pygame.draw.circle(
                    fx, (147, 190, 255, 158), (rect.centerx, rect.centery), 1
                )
        surface.blit(fx, (0, 0))

    def _draw_no_fly(self, surface: pygame.Surface) -> None:
        fx = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        for x, y in self.sim.static_no_fly:
            rect = pygame.Rect(x * CELL, y * CELL, CELL, CELL)
            pygame.draw.rect(fx, (*RED, 30), rect)
            pygame.draw.line(
                fx, (*RED, 82), (rect.left + 4, rect.bottom - 4), (rect.right - 4, rect.top + 4), 1
            )
            pygame.draw.line(
                fx, (*RED, 48), (rect.left + 4, rect.top + 4), (rect.right - 4, rect.bottom - 4), 1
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

    def _draw_radar_fx(self, surface: pygame.Surface) -> None:
        fx = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        center = ((self.sim.start[0] + 0.5) * CELL, (self.sim.start[1] + 0.5) * CELL)
        for radius in (110, 220, 330, 440, 550, 660, 800):
            alpha = 23 if radius <= 550 else 12
            pygame.draw.circle(fx, (*CYAN, alpha), center, radius, 1)
        # Bearing spokes around the home station.
        for bearing in range(0, 360, 45):
            radians = math.radians(bearing)
            end = (
                center[0] + math.cos(radians) * 840,
                center[1] + math.sin(radians) * 840,
            )
            pygame.draw.line(fx, (*COBALT, 16), center, end, 1)

        elapsed = time.monotonic() - self.started_at
        angle = (elapsed * 0.72) % (math.tau)
        sweep_width = 0.56
        for index in range(7):
            trail_angle = angle - sweep_width + (sweep_width / 7) * index
            next_angle = trail_angle + sweep_width / 7 + 0.008
            points = [
                center,
                (center[0] + math.cos(trail_angle) * 840, center[1] + math.sin(trail_angle) * 840),
                (center[0] + math.cos(next_angle) * 840, center[1] + math.sin(next_angle) * 840),
            ]
            pygame.draw.polygon(fx, (*CYAN, 5 + index * 3), points)
        leading = (
            center[0] + math.cos(angle) * 840,
            center[1] + math.sin(angle) * 840,
        )
        pygame.draw.line(fx, (*CYAN, 62), center, leading, 1)
        pygame.draw.circle(fx, (*CYAN, 125), center, 3, 1)
        surface.blit(fx, (0, 0))

    def _draw_trail(self, surface: pygame.Surface) -> None:
        if len(self.sim.trail) < 2:
            return
        points = [self._w2m(point) for point in self.sim.trail]
        glow = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        pygame.draw.lines(glow, (*CYAN, 30), False, points, 6)
        surface.blit(glow, (0, 0))
        for index in range(len(points) - 1):
            amount = index / max(1, len(points) - 2)
            color = lerp_color(CYAN_DIM, CYAN, amount)
            pygame.draw.line(surface, color, points[index], points[index + 1], 2)
        for index in range(0, len(points), 28):
            pygame.draw.circle(surface, CYAN, points[index], 1)

    def _draw_route(self, surface: pygame.Surface) -> None:
        points = [self._w2m(point) for point in self.sim.remaining_route_points]
        if len(points) < 2:
            return
        glow = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        pygame.draw.lines(glow, (*GREEN, 35), False, points, 9)
        pygame.draw.lines(glow, (*GREEN, 92), False, points, 3)
        surface.blit(glow, (0, 0))
        pygame.draw.lines(surface, GREEN, False, points, 2)
        # Small waypoints communicate the weighted A* lattice path.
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
        elapsed = time.monotonic() - self.started_at
        for index, threat in enumerate(self.sim.threats):
            center = self._w2m(threat.position)
            radius = threat.radius * CELL
            safe_radius = (threat.radius + self.sim.config.threat_clearance) * CELL
            pygame.draw.circle(fx, (*RED, 27), center, radius)
            pygame.draw.circle(fx, (*RED, 12), center, radius * 0.68)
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
                    (*RED, 92),
                    rect,
                    math.radians(segment),
                    math.radians(segment + 7),
                    1,
                )
            # Rotating internal search line.
            scan_angle = elapsed * (0.75 + index * 0.12) + index * 1.9
            end = (
                center[0] + math.cos(scan_angle) * radius * 0.92,
                center[1] + math.sin(scan_angle) * radius * 0.92,
            )
            pygame.draw.line(fx, (*RED, 82), center, end, 1)
            pygame.draw.circle(fx, (*RED, 175), center, 2)
        surface.blit(fx, (0, 0))

        for threat in self.sim.threats:
            center = self._w2m(threat.position)
            radius = threat.radius * CELL
            pygame.draw.circle(surface, RED_DIM, center, radius, 1)
            pygame.draw.circle(surface, RED, center, radius * 0.64, 1)
            for angle in (0, 90, 180, 270):
                radians = math.radians(angle)
                start = (
                    center[0] + math.cos(radians) * (radius - 4),
                    center[1] + math.sin(radians) * (radius - 4),
                )
                finish = (
                    center[0] + math.cos(radians) * (radius + 3),
                    center[1] + math.sin(radians) * (radius + 3),
                )
                pygame.draw.line(surface, RED, start, finish, 1)

    def _draw_threat_labels(self, surface: pygame.Surface) -> None:
        elapsed = time.monotonic() - self.started_at
        for index, threat in enumerate(self.sim.threats):
            center = self._w2m(threat.position)
            radius = threat.radius * CELL
            progress = (elapsed * 0.64 + index * 0.31) % 1.0
            pulse_radius = radius + progress * 25
            pulse = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
            pygame.draw.circle(
                pulse,
                (*RED, int(62 * (1.0 - progress))),
                center,
                pulse_radius,
                1,
            )
            surface.blit(pulse, (0, 0))

            label = threat.label
            sub = f"R {threat.radius:.1f}"
            width = (
                self.f_tiny.size(label)[0]
                + self.f_tiny.size(sub)[0]
                + 24
            )
            x = int(max(5, min(MAP_W - width - 5, center[0] - width / 2)))
            above = center[1] - radius - 22
            y = int(above if above > 6 else center[1] + radius + 6)
            box = pygame.Rect(x, max(4, min(MAP_H - 20, y)), width, 17)
            pygame.draw.rect(surface, PANEL, box, border_radius=3)
            pygame.draw.rect(surface, RED_DIM, box, 1, border_radius=3)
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
        pygame.draw.circle(surface, BG, center, 8)
        pygame.draw.circle(surface, CYAN_DIM, center, 8, 1)
        pygame.draw.circle(surface, CYAN, center, 4, 1)
        for start, end in (
            ((center[0] - 10, center[1]), (center[0] - 5, center[1])),
            ((center[0] + 5, center[1]), (center[0] + 10, center[1])),
            ((center[0], center[1] - 10), (center[0], center[1] - 5)),
            ((center[0], center[1] + 5), (center[0], center[1] + 10)),
        ):
            pygame.draw.line(surface, CYAN_DIM, start, end, 1)
        draw_text(surface, self.f_tiny, "HOME", TEXT_MUTED, (center[0], center[1] + 13), "midtop")

    def _draw_target(self, surface: pygame.Surface) -> None:
        center = self._w2m((self.sim.target[0] + 0.5, self.sim.target[1] + 0.5))
        status = self.sim.drone.status
        color = RED if status in (MissionStatus.UNREACHABLE, MissionStatus.DEPLETED) else GREEN
        pulse = 0.5 + 0.5 * math.sin((time.monotonic() - self.started_at) * 3.2)
        fx = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        pygame.draw.circle(fx, (*color, int(52 * (1.0 - pulse) + 12)), center, 13 + pulse * 8, 1)
        pygame.draw.circle(fx, (*color, 28), center, 14)
        surface.blit(fx, (0, 0))

        size = 8
        diamond = [
            (center[0], center[1] - size),
            (center[0] + size, center[1]),
            (center[0], center[1] + size),
            (center[0] - size, center[1]),
        ]
        pygame.draw.polygon(surface, BG, diamond)
        pygame.draw.polygon(surface, color, diamond, 1)
        pygame.draw.circle(surface, color, center, 2)
        pygame.draw.line(surface, color, (center[0] - 14, center[1]), (center[0] - 9, center[1]), 1)
        pygame.draw.line(surface, color, (center[0] + 9, center[1]), (center[0] + 14, center[1]), 1)
        pygame.draw.line(surface, color, (center[0], center[1] - 14), (center[0], center[1] - 9), 1)
        pygame.draw.line(surface, color, (center[0], center[1] + 9), (center[0], center[1] + 14), 1)

        label = f"TGT-{self.sim.target[0]:02d}/{self.sim.target[1]:02d}"
        label_width = self.f_tiny.size(label)[0] + 10
        box_y = center[1] - 31 if center[1] > 34 else center[1] + 18
        box = pygame.Rect(
            int(max(5, min(MAP_W - label_width - 5, center[0] - label_width / 2))),
            int(box_y),
            label_width,
            16,
        )
        pygame.draw.rect(surface, PANEL, box, border_radius=3)
        pygame.draw.rect(surface, GREEN_DIM if color == GREEN else RED_DIM, box, 1, border_radius=3)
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
        elapsed = time.monotonic() - self.started_at
        heading = math.radians(self.sim.drone.heading_deg)
        forward = (math.sin(heading), -math.cos(heading))
        right = (math.cos(heading), math.sin(heading))

        fx = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
        pulse = (elapsed * 1.2) % 1.0
        pygame.draw.circle(fx, (*CYAN, int(48 * (1.0 - pulse))), center, 10 + pulse * 15, 1)
        pygame.draw.circle(fx, (*CYAN, 24), center, 14)
        surface.blit(fx, (0, 0))

        # Velocity vector
        tail = center
        head = (
            center[0] + forward[0] * 30,
            center[1] + forward[1] * 30,
        )
        dashed_line(surface, CYAN_DIM, tail, head, 1, 4, 4)

        # Rotor arms
        for fore, side in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            end = (
                center[0] + right[0] * side * 7 + forward[0] * fore * 3.5,
                center[1] + right[1] * side * 7 + forward[1] * fore * 3.5,
            )
            pygame.draw.line(surface, CYAN_DIM, center, end, 1)
            pygame.draw.circle(surface, BG, end, 3)
            pygame.draw.circle(surface, CYAN, end, 3, 1)

        tip = (center[0] + forward[0] * 11, center[1] + forward[1] * 11)
        left = (
            center[0] - forward[0] * 6 + right[0] * 5,
            center[1] - forward[1] * 6 + right[1] * 5,
        )
        right_wing = (
            center[0] - forward[0] * 6 - right[0] * 5,
            center[1] - forward[1] * 6 - right[1] * 5,
        )
        pygame.draw.polygon(surface, CYAN_DIM, (tip, left, right_wing))
        pygame.draw.polygon(surface, CYAN, (tip, left, right_wing), 1)
        pygame.draw.circle(surface, TEXT, center, 1)

        label_x = int(max(4, min(MAP_W - 58, center[0] + 13)))
        label_y = int(max(4, center[1] - 23))
        box = pygame.Rect(label_x, label_y, 54, 16)
        pygame.draw.rect(surface, PANEL, box, border_radius=3)
        pygame.draw.rect(surface, CYAN_DIM, box, 1, border_radius=3)
        draw_text(surface, self.f_tiny, "DRN-01", CYAN, (box.x + 5, box.y + 3))

    def _draw_hover(self, surface: pygame.Surface) -> None:
        if self.hover_cell is None:
            return
        x, y = self.hover_cell
        cell = self.hover_cell
        if cell == self.sim.target:
            color = CYAN
            action = "ACTIVE TARGET"
        elif cell == self.sim.start:
            color = CYAN
            action = "HOME PAD"
        elif cell in self.sim.static_no_fly:
            color = COBALT
            action = "LMB REMOVE NFZ"
        else:
            color = TEXT_MUTED
            action = "LMB NFZ  /  RMB TARGET"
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
        pygame.draw.rect(surface, BG, box, border_radius=4)
        pygame.draw.rect(surface, BORDER, box, 1, border_radius=4)
        draw_text(surface, self.f_tiny, text, color, (box.x + 8, box.y + 4))

    def _draw_map_chrome(self, surface: pygame.Surface) -> None:
        # Sector tag
        tag = pygame.Rect(12, 12, 246, 25)
        pygame.draw.rect(surface, PANEL, tag, border_radius=4)
        pygame.draw.rect(surface, BORDER, tag, 1, border_radius=4)
        pygame.draw.circle(surface, CYAN, (22, 24), 2)
        draw_text(surface, self.f_tiny, "SECTOR 07  //  LIVE AIRSPACE", TEXT_MUTED, (31, 20))
        draw_text(
            surface,
            self.f_tiny,
            "40 × 30",
            TEXT_DIM,
            (tag.right - 8, tag.y + 8),
            "topright",
        )

        # Compact sensor legend
        legend_items = (
            ("■", RED, "NFZ"),
            ("▨", COBALT, "WX"),
            ("◉", RED, "THREAT"),
            ("—", GREEN, "ROUTE"),
        )
        start_x = MAP_W - 258
        legend = pygame.Rect(start_x, 12, 246, 25)
        pygame.draw.rect(surface, PANEL, legend, border_radius=4)
        pygame.draw.rect(surface, BORDER, legend, 1, border_radius=4)
        cursor = start_x + 9
        for glyph, color, label in legend_items:
            draw_text(surface, self.f_tiny, glyph, color, (cursor, 18))
            cursor += self.f_tiny.size(glyph)[0] + 3
            draw_text(surface, self.f_tiny, label, TEXT_MUTED, (cursor, 20))
            cursor += self.f_tiny.size(label)[0] + 13

    def _draw_state_alerts(self, surface: pygame.Surface) -> None:
        status = self.sim.drone.status
        if status == MissionStatus.PAUSED:
            shade = pygame.Surface((MAP_W, MAP_H), pygame.SRCALPHA)
            shade.fill((3, 6, 10, 160))
            surface.blit(shade, (0, 0))
            panel = pygame.Rect(MAP_W // 2 - 172, MAP_H // 2 - 48, 344, 96)
            pygame.draw.rect(surface, PANEL, panel, border_radius=8)
            pygame.draw.rect(surface, BORDER_HI, panel, 1, border_radius=8)
            pygame.draw.rect(surface, CYAN, (panel.x + 22, panel.y + 28, 5, 40), 2)
            pygame.draw.rect(surface, CYAN, (panel.x + 32, panel.y + 28, 5, 40), 2)
            draw_text(
                surface,
                self.f_title,
                "MISSION PAUSED",
                WHITE,
                (panel.x + 58, panel.y + 24),
            )
            draw_text(
                surface,
                self.f_tiny,
                "SIMULATION CLOCK FROZEN  ·  SPACE TO RESUME",
                TEXT_MUTED,
                (panel.x + 58, panel.y + 51),
            )
            return

        if status in (MissionStatus.HOLDING, MissionStatus.UNREACHABLE, MissionStatus.DEPLETED):
            if status == MissionStatus.HOLDING:
                color, message = COBALT, "THREAT MASK  //  HOLDING FOR SAFE CORRIDOR"
            elif status == MissionStatus.DEPLETED:
                color, message = RED, "BATTERY DEPLETED  //  MISSION OFFLINE"
            else:
                color, message = RED, "NO SAFE ROUTE  //  ADJUST AIRSPACE OR TARGET"
            width = self.f_small.size(message)[0] + 28
            box = pygame.Rect(MAP_W // 2 - width // 2, 46, width, 24)
            pygame.draw.rect(surface, PANEL, box, border_radius=4)
            pygame.draw.rect(surface, color, box, 1, border_radius=4)
            draw_text(surface, self.f_small, message, color, (box.centerx, box.y + 6), "midtop")
        elif status == MissionStatus.COMPLETE:
            message = "TARGET ACQUIRED  //  MISSION COMPLETE"
            width = self.f_small.size(message)[0] + 28
            box = pygame.Rect(MAP_W // 2 - width // 2, 46, width, 24)
            pygame.draw.rect(surface, PANEL, box, border_radius=4)
            pygame.draw.rect(surface, GREEN_DIM, box, 1, border_radius=4)
            draw_text(surface, self.f_small, message, GREEN, (box.centerx, box.y + 6), "midtop")

    def _draw_map(self) -> None:
        surface = pygame.Surface((MAP_W, MAP_H)).convert_alpha()
        surface.fill(BG)
        self._draw_weather(surface)
        self._draw_no_fly(surface)
        self._draw_grid(surface)
        self._draw_radar_fx(surface)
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
        pygame.draw.rect(self.screen, BORDER_HI, MAP_RECT.inflate(4, 4), 1, border_radius=14)
        pygame.draw.rect(self.screen, BORDER, MAP_RECT, 1, border_radius=12)

    def _draw_sidebar(self) -> None:
        x, y, w, h = SIDEBAR_RECT
        draw_panel(self.screen, SIDEBAR_RECT, PANEL, BORDER, 12)
        pygame.draw.line(self.screen, CYAN, (x + 1, y + 1), (x + 49, y + 1), 1)
        pygame.draw.line(self.screen, BORDER_HI, (x + 50, y + 1), (x + 118, y + 1), 1)

        inner = x + 20
        right = x + w - 20
        status = self.sim.drone.status
        status_color = STATUS_COLORS.get(status, TEXT_MUTED)

        draw_text(self.screen, self.f_tiny, "MISSION CONTROL  //  ALPHA-07", TEXT_MUTED, (inner, 110))
        draw_text(self.screen, self.f_tiny, "AEGIS / 01", TEXT_DIM, (right, 110), "topright")
        pygame.draw.rect(self.screen, status_color, (inner, 130, 3, 22))
        draw_text(self.screen, self.f_status, status.value, status_color, (inner + 12, 128))
        live_color = status_color if self.sim.is_active else TEXT_DIM
        if self.sim.is_active:
            pulse = 0.40 + 0.60 * (0.5 + 0.5 * math.sin((time.monotonic() - self.started_at) * 4.0))
            pygame.draw.circle(self.screen, lerp_color((0, 60, 72), live_color, pulse), (right - 50, 141), 3)
            draw_text(self.screen, self.f_tiny, "LIVE", live_color, (right, 135), "topright")
        else:
            draw_text(self.screen, self.f_tiny, "IDLE", TEXT_DIM, (right, 135), "topright")
        pygame.draw.line(self.screen, BORDER, (inner, 160), (right, 160), 1)

        draw_text(self.screen, self.f_section, "FLIGHT TELEMETRY", TEXT_MUTED, (inner, 169))
        draw_text(self.screen, self.f_tiny, "AUTO / 60 HZ", TEXT_DIM, (right, 171), "topright")

        # Position card
        position_card = pygame.Rect(inner, 186, w - 40, 56)
        draw_panel(self.screen, position_card, PANEL_ALT, BORDER, 6)
        draw_text(self.screen, self.f_tiny, "POSITION / WORLD", TEXT_MUTED, (position_card.x + 11, position_card.y + 9))
        draw_text(
            self.screen,
            self.f_tiny,
            f"CELL {self.sim.cell_at_drone()[0]:02d}/{self.sim.cell_at_drone()[1]:02d}"
            f"  ·  TGT {self.sim.target[0]:02d}/{self.sim.target[1]:02d}",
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
            draw_panel(self.screen, card, PANEL_ALT, BORDER, 6)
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
        draw_panel(self.screen, battery_card, PANEL_ALT, BORDER, 6)
        battery = max(0.0, min(100.0, self.sim.drone.battery))
        battery_color = CYAN if battery > 50 else COBALT if battery > 20 else RED
        draw_text(self.screen, self.f_tiny, "POWER CELL / BATTERY", TEXT_MUTED, (battery_card.x + 10, battery_card.y + 8))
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
        draw_text(self.screen, self.f_tiny, "LI-ION  ·  6S", TEXT_DIM, (battery_card.x + 10, battery_card.y + 40))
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
        draw_panel(self.screen, stats_card, PANEL, BORDER, 6)
        third = stats_card.width // 3
        stats = (
            ("REPLANS", f"{self.sim.drone.replan_count:02d}", COBALT if self.sim.drone.replan_count else TEXT),
            ("ROUTE WP", f"{len(self.sim.path):02d}", TEXT),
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
        draw_text(self.screen, self.f_section, "ACTIVE THREAT VECTORS", TEXT_MUTED, (inner, 449))
        draw_text(
            self.screen,
            self.f_tiny,
            f"{len(self.sim.threats):02d} TRACKS",
            RED,
            (right, 451),
            "topright",
        )
        for index, threat in enumerate(self.sim.threats[:3]):
            row_y = 468 + index * 23
            pulse = 0.35 + 0.65 * (0.5 + 0.5 * math.sin((time.monotonic() - self.started_at) * 2.8 + index))
            pygame.draw.circle(self.screen, (60, 15, 28), (inner + 4, row_y + 6), 5)
            pygame.draw.circle(self.screen, lerp_color(RED_DIM, RED, pulse), (inner + 4, row_y + 6), 2)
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
        draw_text(self.screen, self.f_section, "EVENT STREAM", TEXT_MUTED, (inner, 547))
        draw_text(self.screen, self.f_tiny, "MISSION LOG", TEXT_DIM, (right, 549), "topright")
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
        search = self.sim.last_search
        draw_text(self.screen, self.f_tiny, "SEARCH BENCHMARK", TEXT_DIM, (inner, 659))
        draw_text(self.screen, self.f_tiny, "M / SWITCH", TEXT_DIM, (right, 659), "topright")

        astar = self.sim.benchmark_by_algorithm.get(SearchAlgorithm.ASTAR)
        dijkstra = self.sim.benchmark_by_algorithm.get(SearchAlgorithm.DIJKSTRA)
        active_label = (
            "A*  ·  EUCLIDEAN H"
            if self.sim.algorithm is SearchAlgorithm.ASTAR
            else "DIJKSTRA  ·  ZERO H"
        )
        draw_text(self.screen, self.f_body_bold, active_label, CYAN, (inner, 671))
        if search is not None:
            draw_text(
                self.screen,
                self.f_tiny,
                f"{search.nodes_explored} NODES  ·  {search.solve_time_ms:.2f} MS",
                GREEN,
                (right, 675),
                "topright",
            )
        else:
            draw_text(self.screen, self.f_tiny, "NO SEARCH YET", TEXT_DIM, (right, 675), "topright")

        def bench_text(benchmark: SearchBenchmark | None) -> str:
            if benchmark is None:
                return "--"
            return f"{benchmark.nodes_explored}N / {benchmark.solve_time_ms:.2f}ms"

        draw_text(
            self.screen,
            self.f_tiny,
            f"A* {bench_text(astar)}   ·   DIJKSTRA {bench_text(dijkstra)}",
            TEXT_MUTED,
            (inner, 688),
        )

        # Export affordance
        key_rect = pygame.Rect(inner, 700, 21, 18)
        pygame.draw.rect(self.screen, PANEL_HI, key_rect, border_radius=3)
        pygame.draw.rect(self.screen, BORDER_HI, key_rect, 1, border_radius=3)
        draw_text(self.screen, self.f_key, "L", WHITE, key_rect.center, "center")
        draw_text(self.screen, self.f_label, "EXPORT FLIGHT LOG", TEXT, (inner + 29, 701))
        draw_text(self.screen, self.f_tiny, "CSV / TELEMETRY HISTORY", TEXT_DIM, (right, 704), "topright")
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
            "SPACE PAUSE  ·  R RESET  ·  M ALGO  ·  ESC QUIT",
            TEXT_DIM,
            (inner, 751),
        )

    def _draw_footer(self) -> None:
        draw_panel(self.screen, FOOTER_RECT, PANEL, BORDER, 10)
        x, y, w, h = FOOTER_RECT
        draw_text(self.screen, self.f_section, "MISSION CONTROLS", TEXT_MUTED, (x + 16, y + 12))
        draw_text(
            self.screen,
            self.f_tiny,
            "TACTICAL INPUT  //  MOUSE + KEYBOARD",
            TEXT_DIM,
            (x + w - 16, y + 14),
            "topright",
        )
        pygame.draw.line(self.screen, BORDER, (x + 16, y + 31), (x + w - 16, y + 31), 1)

        controls = (
            ("LMB", "TOGGLE NFZ"),
            ("RMB", "MOVE TARGET"),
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
            pygame.draw.rect(self.screen, PANEL_HI, key_rect, border_radius=3)
            pygame.draw.rect(self.screen, BORDER_HI, key_rect, 1, border_radius=3)
            draw_text(self.screen, self.f_key, key, CYAN, key_rect.center, "center")
            draw_text(self.screen, self.f_tiny, action, TEXT_MUTED, (key_rect.right + 7, y + 49))
            cursor = key_rect.right + 7 + self.f_tiny.size(action)[0] + 17

        draw_text(
            self.screen,
            self.f_tiny,
            "PAUSED" if self.sim.paused else "INPUT ARMED",
            COBALT if self.sim.paused else CYAN_DIM,
            (x + w - 16, y + 49),
            "topright",
        )

    def _draw_toast(self) -> None:
        remaining = self.toast_until - time.monotonic()
        if not self.toast_message or remaining <= 0:
            return
        color = KIND_COLORS.get(self.toast_kind, TEXT_MUTED)
        message = truncate(self.f_small, self.toast_message, MAP_W - 110)
        width = self.f_small.size(message)[0] + 62
        box = pygame.Rect(0, 0, width, 34)
        box.centerx = MAP_RECT.centerx
        box.bottom = MAP_RECT.bottom - 18
        alpha = 230 if remaining > 0.5 else int(230 * remaining / 0.5)
        panel = pygame.Surface(box.size, pygame.SRCALPHA)
        pygame.draw.rect(panel, (*PANEL, alpha), (0, 0, box.width, box.height), border_radius=6)
        pygame.draw.rect(panel, (*color, alpha), (0, 0, box.width, box.height), 1, border_radius=6)
        pygame.draw.rect(panel, (*color, alpha), (0, 0, 3, box.height), border_radius=2)
        self.screen.blit(panel, box.topleft)
        pygame.draw.circle(self.screen, color, (box.x + 20, box.centery), 3)
        draw_text(
            self.screen,
            self.f_small,
            message,
            TEXT,
            (box.x + 32, box.centery),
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
