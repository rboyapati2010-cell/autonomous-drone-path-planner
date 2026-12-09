"""Autonomous drone path-planning and obstacle simulation engine.

This module is UI-independent.  It contains a from-scratch A* planner,
moving radar threats, a mission simulator, live telemetry, and CSV export.
"""

from __future__ import annotations

import csv
import heapq
import math
import time
from dataclasses import asdict, dataclass, field, replace
from enum import Enum
from pathlib import Path
from typing import Iterable, Mapping, Sequence

Cell = tuple[int, int]
Point = tuple[float, float]
SQRT2 = math.sqrt(2.0)

DIRECTIONS: tuple[Cell, ...] = (
    (-1, -1), (0, -1), (1, -1),
    (-1, 0),           (1, 0),
    (-1, 1),  (0, 1),  (1, 1),
)


class MissionStatus(str, Enum):
    READY = "READY"
    EN_ROUTE = "EN ROUTE"
    PAUSED = "PAUSED"
    HOLDING = "THREAT HOLD"
    COMPLETE = "MISSION COMPLETE"
    UNREACHABLE = "NO ROUTE"
    DEPLETED = "BATTERY CRITICAL"


class SearchAlgorithm(str, Enum):
    """Pathfinding strategies available to the live autonomy core."""

    ASTAR = "A*"
    DIJKSTRA = "Dijkstra"

    @property
    def heuristic_name(self) -> str:
        return "EUCLIDEAN HEURISTIC" if self is SearchAlgorithm.ASTAR else "ZERO HEURISTIC"

    @classmethod
    def coerce(cls, value: "SearchAlgorithm | str") -> "SearchAlgorithm":
        if isinstance(value, cls):
            return value
        normalized = str(value).strip().lower().replace(" ", "").replace("*", "")
        if normalized in {"astar", "a", "a-star"}:
            return cls.ASTAR
        if normalized in {"dijkstra", "dijkstras", "dijkstra's"}:
            return cls.DIJKSTRA
        raise ValueError(f"Unknown pathfinding algorithm: {value!r}")


@dataclass(frozen=True)
class PathResult:
    """Result returned by :class:`AStarPlanner`."""

    path: tuple[Cell, ...] = ()
    success: bool = False
    reason: str = ""
    expanded_nodes: int = 0
    cost: float = 0.0
    algorithm: str = SearchAlgorithm.ASTAR.value
    solve_time_ms: float = 0.0

    @property
    def nodes_explored(self) -> int:
        return self.expanded_nodes


@dataclass(frozen=True)
class SearchBenchmark:
    """A compact snapshot of the most recent live search."""

    algorithm: str
    nodes_explored: int
    solve_time_ms: float
    path_cost: float
    route_nodes: int
    success: bool


class AStarPlanner:
    """Deterministic 8-connected A*/Dijkstra planner with terrain costs.

    Dijkstra's algorithm is the same best-first implementation with a zero
    heuristic.  Both modes share movement rules and the weighted terrain
    model, so their costs are directly comparable while their node expansion
    counts highlight the effect of the Euclidean heuristic.
    """

    def __init__(self, width: int, height: int) -> None:
        if width < 1 or height < 1:
            raise ValueError("Grid dimensions must be positive")
        self.width = width
        self.height = height

    def in_bounds(self, cell: Cell) -> bool:
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height

    @staticmethod
    def heuristic(node: Cell, goal: Cell) -> float:
        """Admissible Euclidean distance; every terrain multiplier is >= 1."""

        return math.hypot(goal[0] - node[0], goal[1] - node[1])

    def plan(
        self,
        start: Cell,
        goal: Cell,
        static_blocked: Iterable[Cell] = (),
        weather: Mapping[Cell, float] | None = None,
        dynamic_blocked: Iterable[Cell] = (),
        algorithm: SearchAlgorithm | str = SearchAlgorithm.ASTAR,
    ) -> PathResult:
        """Find a least-cost route or return a clean failure result.

        The drone's own starting cell is always traversable so it can escape
        if a moving threat happens to cover it.  The goal must be clear.
        """

        algorithm = SearchAlgorithm.coerce(algorithm)
        started = time.perf_counter()
        start = (int(start[0]), int(start[1]))
        goal = (int(goal[0]), int(goal[1]))
        static = set(static_blocked)
        dynamic = set(dynamic_blocked)
        blocked = static | dynamic
        weather = weather or {}

        def elapsed_ms() -> float:
            return (time.perf_counter() - started) * 1000.0

        def failure(reason: str, expansions: int = 0) -> PathResult:
            return PathResult(
                reason=reason,
                expanded_nodes=expansions,
                algorithm=algorithm.value,
                solve_time_ms=elapsed_ms(),
            )

        if not self.in_bounds(start):
            return failure("Start is outside the airspace")
        if not self.in_bounds(goal):
            return failure("Target is outside the airspace")
        if goal in static:
            return failure("Target is inside a no-fly zone")
        if goal in dynamic:
            return failure("Target is masked by an active threat")
        if start == goal:
            return PathResult(
                path=(start,),
                success=True,
                reason="Already at target",
                algorithm=algorithm.value,
                solve_time_ms=elapsed_ms(),
            )

        open_heap: list[tuple[float, float, int, Cell]] = []
        counter = 0
        use_heuristic = algorithm is SearchAlgorithm.ASTAR

        def estimate(node: Cell) -> float:
            return self.heuristic(node, goal) if use_heuristic else 0.0

        heapq.heappush(open_heap, (estimate(start), 0.0, counter, start))

        came_from: dict[Cell, Cell] = {}
        best_cost: dict[Cell, float] = {start: 0.0}
        expanded = 0

        while open_heap:
            _, current_g, _, current = heapq.heappop(open_heap)
            if current_g > best_cost.get(current, math.inf):
                continue
            expanded += 1
            if current == goal:
                route = [current]
                while current in came_from:
                    current = came_from[current]
                    route.append(current)
                route.reverse()
                return PathResult(
                    path=tuple(route),
                    success=True,
                    reason="Route found",
                    expanded_nodes=expanded,
                    cost=current_g,
                    algorithm=algorithm.value,
                    solve_time_ms=elapsed_ms(),
                )

            cx, cy = current
            for dx, dy in DIRECTIONS:
                neighbour = (cx + dx, cy + dy)
                if not self.in_bounds(neighbour) or neighbour in blocked:
                    continue
                # Disallow diagonal corner cutting through blocked cardinal cells.
                if dx and dy:
                    if (cx + dx, cy) in blocked or (cx, cy + dy) in blocked:
                        continue

                step = SQRT2 if dx and dy else 1.0
                multiplier = max(1.0, float(weather.get(neighbour, 1.0)))
                tentative_g = current_g + step * multiplier
                if tentative_g < best_cost.get(neighbour, math.inf):
                    best_cost[neighbour] = tentative_g
                    came_from[neighbour] = current
                    counter += 1
                    f = tentative_g + estimate(neighbour)
                    heapq.heappush(open_heap, (f, tentative_g, counter, neighbour))

        return failure("No safe route to target", expanded)


@dataclass
class MovingThreat:
    """Circular radar/SAM zone that patrols and bounces inside the grid."""

    label: str
    x: float
    y: float
    radius: float
    vx: float
    vy: float

    @property
    def position(self) -> Point:
        return self.x, self.y

    def update(self, dt: float, width: int, height: int) -> None:
        if dt <= 0:
            return
        self.x += self.vx * dt
        self.y += self.vy * dt

        lo_x, hi_x = self.radius, width - self.radius
        lo_y, hi_y = self.radius, height - self.radius
        if lo_x > hi_x:
            self.x, self.vx = width / 2.0, 0.0
        else:
            if self.x < lo_x:
                self.x = lo_x + (lo_x - self.x)
                self.vx = abs(self.vx)
            elif self.x > hi_x:
                self.x = hi_x - (self.x - hi_x)
                self.vx = -abs(self.vx)

        if lo_y > hi_y:
            self.y, self.vy = height / 2.0, 0.0
        else:
            if self.y < lo_y:
                self.y = lo_y + (lo_y - self.y)
                self.vy = abs(self.vy)
            elif self.y > hi_y:
                self.y = hi_y - (self.y - hi_y)
                self.vy = -abs(self.vy)

    def blocked_cells(
        self, width: int, height: int, clearance: float = 0.0
    ) -> set[Cell]:
        radius = self.radius + clearance
        min_x = max(0, math.floor(self.x - radius - 0.5))
        max_x = min(width - 1, math.ceil(self.x + radius - 0.5))
        min_y = max(0, math.floor(self.y - radius - 0.5))
        max_y = min(height - 1, math.ceil(self.y + radius - 0.5))
        cells: set[Cell] = set()
        for cy in range(min_y, max_y + 1):
            for cx in range(min_x, max_x + 1):
                if math.hypot(cx + 0.5 - self.x, cy + 0.5 - self.y) <= radius:
                    cells.add((cx, cy))
        return cells

    def distance_to_segment(self, a: Point, b: Point) -> float:
        ax, ay = a
        bx, by = b
        dx, dy = bx - ax, by - ay
        denom = dx * dx + dy * dy
        if denom == 0.0:
            return math.hypot(self.x - ax, self.y - ay)
        t = ((self.x - ax) * dx + (self.y - ay) * dy) / denom
        t = max(0.0, min(1.0, t))
        closest_x, closest_y = ax + t * dx, ay + t * dy
        return math.hypot(self.x - closest_x, self.y - closest_y)

    def intersects_route(self, points: Sequence[Point], clearance: float = 0.0) -> bool:
        if not points:
            return False
        if len(points) == 1:
            return math.hypot(self.x - points[0][0], self.y - points[0][1]) <= self.radius + clearance
        return any(
            self.distance_to_segment(points[i], points[i + 1]) <= self.radius + clearance
            for i in range(len(points) - 1)
        )


@dataclass
class DroneState:
    x: float = 0.0
    y: float = 0.0
    heading_deg: float = 90.0
    speed: float = 0.0
    battery: float = 100.0
    replan_count: int = 0
    status: MissionStatus = MissionStatus.READY


@dataclass(frozen=True)
class TelemetrySample:
    elapsed_s: float
    x: float
    y: float
    heading_deg: float
    speed_cells_s: float
    battery_pct: float
    replan_count: int
    mission_status: str
    target_x: int
    target_y: int
    route_nodes: int


@dataclass(frozen=True)
class SimEvent:
    elapsed_s: float
    message: str
    kind: str = "info"


@dataclass
class SimulationConfig:
    width: int = 40
    height: int = 30
    start: Cell = (3, 26)
    target: Cell = (36, 3)
    static_no_fly: set[Cell] = field(default_factory=set)
    weather: dict[Cell, float] = field(default_factory=dict)
    threats: list[MovingThreat] = field(default_factory=list)
    cruise_speed: float = 5.2
    threat_clearance: float = 0.45
    sample_interval: float = 0.1
    hold_retry_seconds: float = 0.45


def _rect(x0: int, y0: int, x1: int, y1: int) -> set[Cell]:
    return {(x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1)}


def _weather_blob(
    cells: set[Cell], cx: int, cy: int, radius: float, multiplier: float
) -> None:
    for y in range(max(0, cy - 6), min(30, cy + 7)):
        for x in range(max(0, cx - 6), min(40, cx + 7)):
            if math.hypot(x + 0.5 - cx, y + 0.5 - cy) <= radius:
                cells[(x, y)] = multiplier


def make_default_config() -> SimulationConfig:
    """Build the tactical training sector shown at startup."""

    no_fly: set[Cell] = set()
    no_fly |= _rect(12, 9, 15, 23)   # Restricted corridor A
    no_fly |= _rect(25, 1, 28, 13)  # Restricted corridor B
    no_fly |= _rect(31, 20, 35, 26)  # Southern exclusion block
    no_fly |= _rect(18, 15, 21, 18)  # Relay station buffer

    weather: dict[Cell, float] = {}
    _weather_blob(weather, 19, 25, 4.2, 3.1)
    _weather_blob(weather, 23, 11, 3.8, 2.6)
    _weather_blob(weather, 33, 15, 3.8, 3.4)
    _weather_blob(weather, 36, 6, 3.2, 4.2)
    for cell in no_fly:
        weather.pop(cell, None)

    threats = [
        MovingThreat("SAM-01", 9.5, 25.0, 2.0, 0.55, 0.35),
        MovingThreat("EW-02", 21.5, 11.5, 2.2, -0.45, 0.42),
        MovingThreat("RDR-03", 22.0, 9.0, 2.0, 0.60, -1.20),
    ]
    return SimulationConfig(
        start=(3, 26),
        target=(36, 3),
        static_no_fly=no_fly,
        weather=weather,
        threats=threats,
    )


class DroneSimulation:
    """Stateful mission simulation that can be driven by the Pygame UI or tests."""

    def __init__(self, config: SimulationConfig | None = None) -> None:
        self.config = config or make_default_config()
        if self.config.width < 1 or self.config.height < 1:
            raise ValueError("Grid dimensions must be positive")
        self.width = self.config.width
        self.height = self.config.height
        self.planner = AStarPlanner(self.width, self.height)

        self._base_start = self.config.start
        self._base_target = self.config.target
        self._base_static = set(self.config.static_no_fly)
        self._base_weather = dict(self.config.weather)
        self._base_threats = [replace(threat) for threat in self.config.threats]

        self.start: Cell = self._base_start
        self.target: Cell = self._base_target
        self.static_no_fly: set[Cell] = set()
        self.weather: dict[Cell, float] = {}
        self.threats: list[MovingThreat] = []
        self.drone = DroneState()
        self.path: list[Cell] = []
        self.trail: list[Point] = []
        self.history: list[TelemetrySample] = []
        self.events: list[SimEvent] = []
        self.elapsed = 0.0
        self.paused = False
        self.route_cost = 0.0
        self.last_replan_reason = ""
        self.algorithm = SearchAlgorithm.ASTAR
        self.last_search: SearchBenchmark | None = None
        self.benchmark_by_algorithm: dict[SearchAlgorithm, SearchBenchmark] = {}
        self._path_index = 1
        self._last_sample_elapsed = -math.inf
        self._next_hold_retry = 0.0
        self._resume_status = MissionStatus.EN_ROUTE
        self._low_battery_warned = False
        self.reset()

    # ------------------------------------------------------------------
    # Public state helpers
    # ------------------------------------------------------------------
    @property
    def position(self) -> Point:
        return self.drone.x, self.drone.y

    @property
    def remaining_route_points(self) -> list[Point]:
        points: list[Point] = [self.position]
        for cell in self.path[self._path_index:]:
            points.append((cell[0] + 0.5, cell[1] + 0.5))
        return points

    @property
    def route_cells(self) -> list[Cell]:
        return list(self.path)

    @property
    def is_active(self) -> bool:
        return self.drone.status in {
            MissionStatus.READY,
            MissionStatus.EN_ROUTE,
            MissionStatus.HOLDING,
        }

    def cell_at_drone(self) -> Cell:
        x = max(0, min(self.width - 1, int(math.floor(self.drone.x))))
        y = max(0, min(self.height - 1, int(math.floor(self.drone.y))))
        return x, y

    # ------------------------------------------------------------------
    # Mission lifecycle
    # ------------------------------------------------------------------
    def reset(self) -> None:
        """Restore the initial airspace and restart the mission."""

        self.static_no_fly = set(self._base_static)
        self.weather = dict(self._base_weather)
        self.threats = [replace(threat) for threat in self._base_threats]
        self.start = self._base_start
        self.target = self._base_target
        start_x, start_y = self.start[0] + 0.5, self.start[1] + 0.5
        self.drone = DroneState(x=start_x, y=start_y)
        self.path = []
        self.trail = [(start_x, start_y)]
        self.history = []
        self.events = []
        self.elapsed = 0.0
        self.paused = False
        self.route_cost = 0.0
        self.last_search = None
        self.benchmark_by_algorithm.clear()
        self._path_index = 1
        self._last_sample_elapsed = -math.inf
        self._next_hold_retry = self.config.hold_retry_seconds
        self._resume_status = MissionStatus.EN_ROUTE
        self._low_battery_warned = False
        self.last_replan_reason = "INITIAL PLAN"

        self._add_event(
            f"MISSION START // PLANNER: {self.algorithm.value.upper()}",
            "success",
        )
        self._initial_plan()
        self._record_telemetry(force=True)

    def _initial_plan(self) -> None:
        result = self._calculate_route()
        if result.success:
            self.path = list(result.path)
            self._path_index = 1
            self.route_cost = result.cost
            if len(self.path) <= 1:
                self._mark_complete()
            else:
                self.drone.status = MissionStatus.EN_ROUTE
                self._face_next_waypoint()
                self._add_event(
                    f"ROUTE ESTABLISHED // {len(self.path)} WAYPOINTS // "
                    f"COST {result.cost:.1f}",
                    "success",
                )
            return

        self.path = []
        self.route_cost = 0.0
        if self._static_route_exists():
            self.drone.status = MissionStatus.HOLDING
            self.drone.speed = 0.0
            self._next_hold_retry = self.elapsed + self.config.hold_retry_seconds
            self._add_event("OBJECTIVE MASKED BY THREAT // HOLDING", "warning")
        else:
            self.drone.status = MissionStatus.UNREACHABLE
            self.drone.speed = 0.0
            self._add_event(f"NO ROUTE AVAILABLE // {result.reason.upper()}", "danger")

    def toggle_pause(self) -> bool:
        """Pause/resume; returns True when the simulation is now paused."""

        if self.paused:
            self.paused = False
            if self.drone.status == MissionStatus.PAUSED:
                self.drone.status = self._resume_status
                if self.drone.status == MissionStatus.EN_ROUTE:
                    self.drone.speed = self.config.cruise_speed
            self._add_event("SIMULATION RESUMED", "info")
        else:
            self._resume_status = self.drone.status
            self.paused = True
            self.drone.status = MissionStatus.PAUSED
            self.drone.speed = 0.0
            self._add_event("SIMULATION PAUSED", "info")
            self._record_telemetry(force=True)
        return self.paused

    def toggle_algorithm(self) -> SearchAlgorithm:
        """Switch between A* and Dijkstra and benchmark a live re-solve.

        Switching algorithms recomputes the current route without counting as
        an autonomy-driven replan. The HUD reads the resulting search metrics.
        """

        self.algorithm = (
            SearchAlgorithm.DIJKSTRA
            if self.algorithm is SearchAlgorithm.ASTAR
            else SearchAlgorithm.ASTAR
        )
        label = self.algorithm.value.upper()
        self._attempt_replan(
            f"ALGORITHM SWITCH // {label}",
            count_replan=False,
            silent_failure=True,
            event_kind="info",
        )
        # Benchmark both searches on the same airspace snapshot so the HUD
        # comparison is apples-to-apples rather than a stale prior result.
        benchmarks = {
            algorithm: self._benchmark_algorithm(algorithm)
            for algorithm in (SearchAlgorithm.ASTAR, SearchAlgorithm.DIJKSTRA)
        }
        self.benchmark_by_algorithm.update(benchmarks)
        self.last_search = benchmarks[self.algorithm]
        self._add_event(f"PLANNER ACTIVE // {label}", "info")
        return self.algorithm

    # ------------------------------------------------------------------
    # Interactive map actions
    # ------------------------------------------------------------------
    def toggle_no_fly(self, cell: Cell) -> tuple[bool, str]:
        if not self.planner.in_bounds(cell):
            return False, "OUTSIDE AIRSPACE"
        if cell in self.static_no_fly:
            self.static_no_fly.remove(cell)
            self._add_event(f"NO-FLY ZONE REMOVED // {cell[0]:02d}/{cell[1]:02d}", "info")
            self._replan_after_map_change("AIRSPACE CLEARED")
            return True, "NO-FLY ZONE CLEARED"

        if cell in (self.start, self.target):
            return False, "HOME / OBJECTIVE CELL IS PROTECTED"
        if cell == self.cell_at_drone():
            return False, "DRONE OCCUPIES THAT CELL"

        self.static_no_fly.add(cell)
        self._add_event(f"NO-FLY ZONE ADDED // {cell[0]:02d}/{cell[1]:02d}", "warning")
        self._replan_after_map_change("NO-FLY ZONE ADDED")
        return True, "NO-FLY ZONE PLACED"

    def set_target(self, cell: Cell) -> tuple[bool, str]:
        if not self.planner.in_bounds(cell):
            return False, "OUTSIDE AIRSPACE"
        if cell == self.start:
            return False, "OBJECTIVE CANNOT BE THE HOME CELL"
        if cell in self.static_no_fly:
            return False, "OBJECTIVE IS INSIDE A NO-FLY ZONE"
        if cell == self.target:
            return False, "OBJECTIVE UNCHANGED"

        self.target = cell
        self._add_event(f"OBJECTIVE UPDATED // {cell[0]:02d}/{cell[1]:02d}", "info")
        self._replan_after_map_change("OBJECTIVE UPDATED", relaunch=True)
        if self.drone.status == MissionStatus.UNREACHABLE:
            return False, "NO ROUTE TO NEW OBJECTIVE"
        return True, "OBJECTIVE UPDATED"

    def _replan_after_map_change(self, reason: str, relaunch: bool = False) -> None:
        if self.drone.status == MissionStatus.COMPLETE and not relaunch:
            return
        self._attempt_replan(reason, count_replan=True, relaunch=relaunch)

    # ------------------------------------------------------------------
    # Movement and autonomy
    # ------------------------------------------------------------------
    def update(self, dt: float) -> None:
        if dt <= 0.0 or self.paused:
            self.drone.speed = 0.0
            return
        if self.drone.status in {MissionStatus.COMPLETE, MissionStatus.UNREACHABLE}:
            return
        if self.drone.status == MissionStatus.DEPLETED:
            return

        self.elapsed += dt
        for threat in self.threats:
            threat.update(dt, self.width, self.height)

        if self.drone.status == MissionStatus.HOLDING:
            self.drone.speed = 0.0
            if self.elapsed >= self._next_hold_retry:
                self._next_hold_retry = self.elapsed + self.config.hold_retry_seconds
                self._attempt_replan(
                    "THREAT HOLD RETRY", count_replan=True, silent_failure=True
                )

        if self.drone.status == MissionStatus.EN_ROUTE:
            threat = self._threat_intersecting_route()
            if threat is not None:
                self._attempt_replan(
                    f"THREAT INTERCEPT // {threat.label}", count_replan=True
                )

        if self.drone.status == MissionStatus.EN_ROUTE:
            self._advance(dt)

        if self.drone.status in {MissionStatus.EN_ROUTE, MissionStatus.HOLDING}:
            self._drain_battery(dt)
        if self.drone.status == MissionStatus.EN_ROUTE and self.drone.battery <= 0.0:
            self._deplete_battery()

        self._record_telemetry(force=False)

    def _advance(self, dt: float) -> None:
        if self._path_index >= len(self.path):
            if self.path:
                self._mark_complete()
            return

        distance_left = self.config.cruise_speed * dt
        self.drone.speed = self.config.cruise_speed
        while distance_left > 1e-9 and self._path_index < len(self.path):
            target_cell = self.path[self._path_index]
            target_x, target_y = target_cell[0] + 0.5, target_cell[1] + 0.5
            dx = target_x - self.drone.x
            dy = target_y - self.drone.y
            distance = math.hypot(dx, dy)
            if distance < 1e-8:
                self._path_index += 1
                continue
            self.drone.heading_deg = self._compass_heading(dx, dy)
            step = min(distance, distance_left)
            self.drone.x += dx / distance * step
            self.drone.y += dy / distance * step
            distance_left -= step
            self._append_trail()
            if step >= distance - 1e-8:
                self.drone.x, self.drone.y = target_x, target_y
                self._path_index += 1

        self._append_trail()
        if self._path_index >= len(self.path):
            self._mark_complete()

    def _drain_battery(self, dt: float) -> None:
        if self.paused:
            return
        hover_rate = 0.35
        drain = (hover_rate + 0.10 * self.drone.speed) * dt
        self.drone.battery = max(0.0, self.drone.battery - drain)
        if self.drone.status == MissionStatus.EN_ROUTE and not self._low_battery_warned:
            if self.drone.battery <= 20.0:
                self._low_battery_warned = True
                self._add_event("BATTERY BELOW 20% // RETURN CONTINGENCY ADVISED", "danger")

    def _deplete_battery(self) -> None:
        self.drone.battery = 0.0
        self.drone.speed = 0.0
        self.drone.status = MissionStatus.DEPLETED
        self._add_event("MISSION UNAVAILABLE // BATTERY DEPLETED", "danger")
        self._record_telemetry(force=True)

    def _mark_complete(self) -> None:
        if self.path:
            last_x, last_y = self.path[-1][0] + 0.5, self.path[-1][1] + 0.5
            if math.hypot(self.drone.x - last_x, self.drone.y - last_y) < 0.2:
                self.drone.x, self.drone.y = last_x, last_y
        self.drone.speed = 0.0
        self.drone.status = MissionStatus.COMPLETE
        self._append_trail()
        self._add_event("OBJECTIVE REACHED // MISSION COMPLETE", "success")
        self._record_telemetry(force=True)

    def _append_trail(self) -> None:
        if not self.trail:
            self.trail.append((self.drone.x, self.drone.y))
            return
        last_x, last_y = self.trail[-1]
        if math.hypot(self.drone.x - last_x, self.drone.y - last_y) >= 0.12:
            self.trail.append((self.drone.x, self.drone.y))
            if len(self.trail) > 5000:
                del self.trail[: len(self.trail) - 5000]

    # ------------------------------------------------------------------
    # Route planning
    # ------------------------------------------------------------------
    def _dynamic_blocked_cells(self) -> set[Cell]:
        blocked: set[Cell] = set()
        for threat in self.threats:
            blocked |= threat.blocked_cells(
                self.width, self.height, self.config.threat_clearance
            )
        return blocked

    def _run_search(self, algorithm: SearchAlgorithm) -> PathResult:
        return self.planner.plan(
            self.cell_at_drone(),
            self.target,
            static_blocked=self.static_no_fly,
            weather=self.weather,
            dynamic_blocked=self._dynamic_blocked_cells(),
            algorithm=algorithm,
        )

    @staticmethod
    def _make_benchmark(result: PathResult) -> SearchBenchmark:
        return SearchBenchmark(
            algorithm=result.algorithm,
            nodes_explored=result.expanded_nodes,
            solve_time_ms=result.solve_time_ms,
            path_cost=result.cost,
            route_nodes=len(result.path),
            success=result.success,
        )

    def _benchmark_algorithm(
        self, algorithm: SearchAlgorithm, repeats: int = 3
    ) -> SearchBenchmark:
        """Median-of-three timing on one fixed snapshot for a stable compare."""

        results = [self._run_search(algorithm) for _ in range(max(1, repeats))]
        ordered = sorted(result.solve_time_ms for result in results)
        median_ms = ordered[len(ordered) // 2]
        return replace(self._make_benchmark(results[0]), solve_time_ms=median_ms)

    def _calculate_route(self) -> PathResult:
        result = self._run_search(self.algorithm)
        benchmark = self._make_benchmark(result)
        self.last_search = benchmark
        self.benchmark_by_algorithm[self.algorithm] = benchmark
        return result

    def _static_route_exists(self) -> bool:
        return self.planner.plan(
            self.cell_at_drone(),
            self.target,
            static_blocked=self.static_no_fly,
            weather=self.weather,
            dynamic_blocked=(),
            algorithm=self.algorithm,
        ).success

    def _attempt_replan(
        self,
        reason: str,
        count_replan: bool = True,
        relaunch: bool = False,
        silent_failure: bool = False,
        event_kind: str = "warning",
    ) -> bool:
        previous_status = self.drone.status
        result = self._calculate_route()
        if result.success:
            self.path = list(result.path)
            self._path_index = 1
            self.route_cost = result.cost
            if count_replan:
                self.drone.replan_count += 1
            self.last_replan_reason = reason
            if self.paused:
                self._resume_status = MissionStatus.EN_ROUTE
                self.drone.status = MissionStatus.PAUSED
            elif len(self.path) <= 1:
                self._mark_complete()
            else:
                self.drone.status = MissionStatus.EN_ROUTE
                self._face_next_waypoint()
            self._add_event(
                f"ROUTE REVISED // {reason} // {len(self.path)} WP", event_kind
            )
            self._record_telemetry(force=True)
            return True

        self.path = []
        self.route_cost = 0.0
        self.last_replan_reason = reason
        static_route = self._static_route_exists()
        if self.paused:
            self._resume_status = (
                MissionStatus.HOLDING if static_route else MissionStatus.UNREACHABLE
            )
            self.drone.status = MissionStatus.PAUSED
        elif static_route:
            self.drone.status = MissionStatus.HOLDING
            self._next_hold_retry = self.elapsed + self.config.hold_retry_seconds
        else:
            self.drone.status = MissionStatus.UNREACHABLE
        self.drone.speed = 0.0

        if not silent_failure and self.drone.status != previous_status:
            detail = "OBJECTIVE MASKED" if static_route else result.reason.upper()
            kind = "warning" if static_route else "danger"
            self._add_event(f"ROUTE BLOCKED // {detail}", kind)
        self._record_telemetry(force=True)
        return False

    def _threat_intersecting_route(self) -> MovingThreat | None:
        points = self.remaining_route_points
        if len(points) < 2:
            return None
        clearance = self.config.threat_clearance * 0.25
        for threat in self.threats:
            if threat.intersects_route(points, clearance):
                return threat
        return None

    # ------------------------------------------------------------------
    # Telemetry and events
    # ------------------------------------------------------------------
    def telemetry(self) -> TelemetrySample:
        return TelemetrySample(
            elapsed_s=round(self.elapsed, 3),
            x=round(self.drone.x, 3),
            y=round(self.drone.y, 3),
            heading_deg=round(self.drone.heading_deg % 360.0, 2),
            speed_cells_s=round(self.drone.speed, 2),
            battery_pct=round(self.drone.battery, 2),
            replan_count=self.drone.replan_count,
            mission_status=self.drone.status.value,
            target_x=self.target[0],
            target_y=self.target[1],
            route_nodes=len(self.path),
        )

    def _record_telemetry(self, force: bool = False) -> None:
        if not force and self.elapsed - self._last_sample_elapsed < self.config.sample_interval:
            return
        self._last_sample_elapsed = self.elapsed
        self.history.append(self.telemetry())

    def _add_event(self, message: str, kind: str = "info") -> None:
        self.events.append(SimEvent(round(self.elapsed, 2), message, kind))
        if len(self.events) > 80:
            del self.events[: len(self.events) - 80]

    def export_flight_log(self, path: str | Path = "flight_log.csv") -> Path:
        """Write telemetry history to CSV and return the resolved path."""

        if not self.history or self.history[-1].elapsed_s != self.telemetry().elapsed_s:
            self.history.append(self.telemetry())
        output = Path(path).expanduser()
        if output.parent and not output.parent.exists():
            output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(asdict(self.history[0]).keys()))
            writer.writeheader()
            for sample in self.history:
                writer.writerow(asdict(sample))
        return output.resolve()

    # ------------------------------------------------------------------
    # Utilities
    # ------------------------------------------------------------------
    @staticmethod
    def _compass_heading(dx: float, dy: float) -> float:
        """0=N, 90=E in a y-down grid coordinate system."""

        return (math.degrees(math.atan2(dx, -dy)) + 360.0) % 360.0

    def _face_next_waypoint(self) -> None:
        if self._path_index >= len(self.path):
            return
        next_cell = self.path[self._path_index]
        dx = next_cell[0] + 0.5 - self.drone.x
        dy = next_cell[1] + 0.5 - self.drone.y
        if abs(dx) > 1e-8 or abs(dy) > 1e-8:
            self.drone.heading_deg = self._compass_heading(dx, dy)


__all__ = [
    "AStarPlanner",
    "Cell",
    "DroneSimulation",
    "DroneState",
    "MissionStatus",
    "MovingThreat",
    "PathResult",
    "SearchAlgorithm",
    "SearchBenchmark",
    "SimEvent",
    "SimulationConfig",
    "TelemetrySample",
    "make_default_config",
]
