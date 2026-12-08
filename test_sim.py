"""Unit and integration tests for the autonomous drone simulation."""

from __future__ import annotations

import csv
import math

import pytest

from sim_engine import (
    AStarPlanner,
    DroneSimulation,
    MissionStatus,
    MovingThreat,
    SearchAlgorithm,
    SimulationConfig,
    make_default_config,
)


# ---------------------------------------------------------------------------
# A* planner
# ---------------------------------------------------------------------------
def test_astar_avoids_no_fly_wall() -> None:
    planner = AStarPlanner(9, 7)
    wall = {(4, y) for y in range(0, 5)}

    result = planner.plan((1, 3), (7, 3), static_blocked=wall)

    assert result.success
    assert result.path[0] == (1, 3)
    assert result.path[-1] == (7, 3)
    assert not wall.intersection(result.path)
    # The only openings in the wall are rows 5 and 6.
    assert any(y >= 5 for _, y in result.path)
    assert result.cost >= math.hypot(6, 0)


def test_astar_prefers_detour_over_high_cost_weather() -> None:
    planner = AStarPlanner(8, 5)
    storm = {(3, y): 4.0 for y in range(1, 4)}

    result = planner.plan((1, 2), (6, 2), weather=storm)

    assert result.success
    assert not set(result.path).intersection(storm)
    assert result.path[-1] == (6, 2)


def test_astar_does_not_cut_blocked_diagonal_corners() -> None:
    planner = AStarPlanner(4, 4)
    blocked = {(1, 2), (2, 1)}

    result = planner.plan((1, 1), (2, 2), static_blocked=blocked)

    # A valid route exists around the two-cell corner-block and must not
    # squeeze diagonally between them.
    assert result.success
    for first, second in zip(result.path, result.path[1:]):
        if first[0] != second[0] and first[1] != second[1]:
            assert (second[0], first[1]) not in blocked
            assert (first[0], second[1]) not in blocked


def test_astar_reports_fully_enclosed_target_cleanly() -> None:
    planner = AStarPlanner(10, 8)
    goal = (8, 4)
    ring = {
        (x, y)
        for x in range(7, 10)
        for y in range(3, 6)
        if (x, y) != goal
    }

    result = planner.plan((1, 4), goal, static_blocked=ring)

    assert result.success is False
    assert result.path == ()
    assert "No safe route" in result.reason
    assert result.expanded_nodes > 0


def test_astar_distance_heuristic_is_euclidean() -> None:
    assert AStarPlanner.heuristic((0, 0), (3, 4)) == pytest.approx(5.0)


def test_dijkstra_finds_same_optimal_cost_with_more_expansions() -> None:
    planner = AStarPlanner(30, 22)
    weather = {(x, 10): 2.5 for x in range(8, 22)}
    start, goal = (2, 3), (27, 18)

    astar = planner.plan(start, goal, weather=weather, algorithm=SearchAlgorithm.ASTAR)
    dijkstra = planner.plan(start, goal, weather=weather, algorithm=SearchAlgorithm.DIJKSTRA)

    assert astar.success and dijkstra.success
    assert astar.path[0] == dijkstra.path[0] == start
    assert astar.path[-1] == dijkstra.path[-1] == goal
    # Both searches optimize the same weighted terrain cost; only the
    # heuristic differs, so Dijkstra must expand at least as many nodes.
    assert astar.cost == pytest.approx(dijkstra.cost)
    assert astar.expanded_nodes <= dijkstra.expanded_nodes
    assert astar.algorithm == "A*"
    assert dijkstra.algorithm == "Dijkstra"
    assert astar.solve_time_ms >= 0.0 and dijkstra.solve_time_ms >= 0.0


# ---------------------------------------------------------------------------
# Dynamic threats and replanning
# ---------------------------------------------------------------------------
def _open_config(**overrides: object) -> SimulationConfig:
    base = SimulationConfig(
        width=22,
        height=15,
        start=(1, 7),
        target=(19, 7),
        static_no_fly=set(),
        weather={},
        threats=[],
        cruise_speed=2.0,
    )
    for key, value in overrides.items():
        setattr(base, key, value)
    return base


def test_live_algorithm_toggle_benchmarks_without_counting_replan() -> None:
    sim = DroneSimulation(_open_config())
    assert sim.algorithm is SearchAlgorithm.ASTAR
    assert sim.last_search is not None
    assert sim.last_search.algorithm == "A*"
    replans = sim.drone.replan_count

    algorithm = sim.toggle_algorithm()

    assert algorithm is SearchAlgorithm.DIJKSTRA
    assert sim.algorithm is SearchAlgorithm.DIJKSTRA
    assert sim.drone.replan_count == replans
    assert sim.path and sim.path[-1] == sim.target
    assert sim.last_search is not None
    assert sim.last_search.algorithm == "Dijkstra"
    assert sim.last_search.nodes_explored > 0
    assert sim.last_search.solve_time_ms >= 0.0
    assert sim.benchmark_by_algorithm[SearchAlgorithm.ASTAR].algorithm == "A*"
    assert sim.benchmark_by_algorithm[SearchAlgorithm.DIJKSTRA].algorithm == "Dijkstra"

    assert sim.toggle_algorithm() is SearchAlgorithm.ASTAR
    assert sim.last_search is not None and sim.last_search.algorithm == "A*"
    assert sim.drone.replan_count == replans


def test_moving_threat_forces_real_time_replan() -> None:
    threat = MovingThreat("TEST-RADAR", 14.0, 12.0, 1.5, 0.0, -2.0)
    sim = DroneSimulation(_open_config(threats=[threat]))
    initial_route = tuple(sim.path)
    assert sim.drone.status == MissionStatus.EN_ROUTE

    for _ in range(200):
        sim.update(0.05)
        if sim.drone.replan_count:
            break

    assert sim.drone.replan_count >= 1
    assert sim.drone.status in {MissionStatus.EN_ROUTE, MissionStatus.HOLDING}
    assert tuple(sim.path) != initial_route
    assert any("THREAT INTERCEPT" in event.message for event in sim.events)
    # The newest route remains clear of every currently active threat.
    blocked = sim._dynamic_blocked_cells()
    assert not set(sim.path).intersection(blocked)


def test_initial_route_avoids_dynamic_threat_cells() -> None:
    threat = MovingThreat("STATIC-TEST", 11.0, 7.0, 2.0, 0.0, 0.0)
    sim = DroneSimulation(_open_config(threats=[threat]))

    assert sim.path
    blocked = threat.blocked_cells(
        sim.width, sim.height, sim.config.threat_clearance
    )
    assert not set(sim.path).intersection(blocked)


def test_threat_intersection_uses_segment_distance() -> None:
    threat = MovingThreat("SEG", 5.0, 5.0, 1.0, 0.0, 0.0)
    assert threat.intersects_route([(2.0, 5.0), (8.0, 5.0)])
    assert not threat.intersects_route([(2.0, 8.0), (8.0, 8.0)])


# ---------------------------------------------------------------------------
# Simulation lifecycle and interaction
# ---------------------------------------------------------------------------
def test_unreachable_target_marks_mission_and_keeps_running_state_clean() -> None:
    goal = (18, 7)
    ring = {
        (x, y)
        for x in range(17, 20)
        for y in range(6, 9)
        if (x, y) != goal
    }
    sim = DroneSimulation(_open_config(target=goal, static_no_fly=ring))

    assert sim.drone.status == MissionStatus.UNREACHABLE
    assert sim.path == []
    # Updating must not raise or move the drone when no route exists.
    x_before, y_before = sim.position
    sim.update(0.5)
    assert sim.drone.status == MissionStatus.UNREACHABLE
    assert sim.position == (x_before, y_before)


def test_simulation_completes_at_target_and_records_telemetry() -> None:
    sim = DroneSimulation(_open_config())

    for _ in range(1000):
        sim.update(0.05)
        if sim.drone.status == MissionStatus.COMPLETE:
            break

    assert sim.drone.status == MissionStatus.COMPLETE
    assert sim.drone.x == pytest.approx(19.5)
    assert sim.drone.y == pytest.approx(7.5)
    assert sim.drone.speed == 0
    assert sim.history
    assert sim.history[-1].mission_status == MissionStatus.COMPLETE.value
    assert sim.drone.battery < 100.0


def test_default_mission_replans_and_completes() -> None:
    sim = DroneSimulation(make_default_config())

    for _ in range(4000):
        sim.update(1 / 60)
        if sim.drone.status == MissionStatus.COMPLETE:
            break

    assert sim.drone.status == MissionStatus.COMPLETE
    assert sim.drone.replan_count >= 1
    assert any("THREAT INTERCEPT" in event.message for event in sim.events)


def test_pause_freezes_position_and_resumes() -> None:
    sim = DroneSimulation(_open_config())
    sim.update(0.4)
    paused_at = sim.position

    assert sim.toggle_pause() is True
    sim.update(2.0)
    assert sim.position == paused_at
    assert sim.drone.status == MissionStatus.PAUSED

    assert sim.toggle_pause() is False
    assert sim.drone.status == MissionStatus.EN_ROUTE
    sim.update(0.4)
    assert sim.position != paused_at


def test_toggle_no_fly_and_relocate_target() -> None:
    sim = DroneSimulation(_open_config())
    old_target = sim.target

    ok, message = sim.toggle_no_fly((5, 5))
    assert ok
    assert (5, 5) in sim.static_no_fly
    assert message == "NO-FLY ZONE PLACED"
    assert sim.drone.replan_count >= 1

    ok, _ = sim.toggle_no_fly((5, 5))
    assert ok
    assert (5, 5) not in sim.static_no_fly

    ok, _ = sim.set_target((15, 12))
    assert ok
    assert sim.target == (15, 12) != old_target
    assert sim.path and sim.path[-1] == (15, 12)

    ok, _ = sim.toggle_no_fly(sim.target)
    assert not ok


def test_csv_export_contains_header_and_history(tmp_path) -> None:
    sim = DroneSimulation(_open_config())
    for _ in range(12):
        sim.update(0.1)

    output = sim.export_flight_log(tmp_path / "nested" / "flight_log.csv")

    assert output.exists()
    with output.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    assert rows
    assert {
        "elapsed_s",
        "x",
        "y",
        "heading_deg",
        "speed_cells_s",
        "battery_pct",
        "replan_count",
        "mission_status",
        "target_x",
        "target_y",
        "route_nodes",
    } <= set(rows[0])
    assert float(rows[-1]["battery_pct"]) < 100.0
