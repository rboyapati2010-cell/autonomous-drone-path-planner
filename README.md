# AEGIS — Autonomous Drone Path Planner

![AEGIS airspace operations console](screenshot.png)

A complete, runnable autonomous-airspace simulation: a from-scratch A* and
Dijkstra planner, moving radar/SAM threats, live route revision, and a formal,
high-contrast mission operations console. No external art or font assets are
required.

`Python 3.10+` · `Pygame 2.6` · `pytest`

**[View the repository on GitHub](https://github.com/rboyapati2010-cell/autonomous-drone-path-planner)**

## Overview

AEGIS simulates a drone flying across a 40 × 30 airspace sector filled with
restricted corridors, high-cost weather, and three patrolling threat tracks.
The drone plans its own route, follows it in real time, and re-solves whenever
a moving threat intersects the remaining path.

The interface uses a **restrained aerospace mission-control theme**: deep
obsidian surfaces, slate-blue grids, electric-cyan telemetry, emerald planned
routes, coral threat footprints, and cobalt weather cells. Static range rings,
precise map symbology, and data-dense panels prioritize operational readability
over animation. A live search benchmark lets you switch between A* and Dijkstra
while the mission is running and compare nodes explored and solve time directly.

## Key Features

- **Two from-scratch planners** — A* with a Euclidean heuristic and Dijkstra's
  algorithm, sharing the same 8-connected movement and terrain-cost model.
- **Live algorithm benchmark** — press **M** at any time to switch search
  cores. The HUD shows the active algorithm, nodes explored, solve time in
  milliseconds, and a side-by-side result for both algorithms.
- **Moving threat avoidance** — radar/SAM circles patrol and bounce around the
  sector. Point-to-segment checks catch intrusions between waypoints and
  trigger an immediate re-plan from the drone's current position.
- **Static and weighted obstacles** — no-fly zones are impassable; weather
  cells are translucent cobalt cost multipliers rather than hard walls.
- **Autonomous failure handling** — temporarily masked targets enter
  `THREAT HOLD` and retry; permanently enclosed targets become `NO ROUTE`
  without exceptions or invalid partial paths.
- **Live telemetry** — position, heading, speed, battery, replans, route
  waypoints, mission clock, and status.
- **Flight logging** — export the full telemetry history to `flight_log.csv`.
- **Mission operations UI** — static range rings, precise route and track lines,
  threat footprints and safety buffers, NFZ/weather hatching, event log,
  mission status notices, and operator feedback.
- **Automated tests** — 16 pytest tests plus a headless render smoke mode.

### Interface palette

| Role | Color |
| --- | --- |
| Background | `#080C12` obsidian |
| Grid | `#162030` slate blue |
| Card panels / borders | `#0E1520` / `#233248` |
| Drone, trail, active metrics | `#00E5FF` electric cyan |
| Planned A* path, target | `#00E676` emerald |
| No-fly zones, threat rings | `#FF3B5C` crimson coral |
| Weather cost cells | `#3B82F6` cobalt |
| Primary / muted text | `#F1F5F9` ice white / `#94A3B8` cool silver |

## Pathfinding Math

Each grid cell is a graph node. Moving to a neighbour `n'` costs:

```text
step(n, n') = 1                  for cardinal moves
            = √2                 for diagonal moves

weight(n') = max(1.0, weather[n'])   # 1.0 = clear air
g(n')      = g(n) + step(n, n') × weight(n')
```

The heuristic is straight-line Euclidean distance in grid units:

```text
h(n) = √((n.x − goal.x)² + (n.y − goal.y)²)

f(n) = g(n) + h(n)
```

Because every movement multiplier is at least `1`, `h(n)` never overestimates
the true remaining cost. It is therefore **admissible**, and A* returns the
least-cost 8-connected route. Ties are broken deterministically with an
insertion counter, so results are stable.

**Dijkstra mode** is the same best-first search with `h(n) = 0`; it optimizes the
identical weighted cost but expands a broader frontier. The HUD reports both
algorithms' node counts and solve times so the heuristic's effect is visible.

No-fly cells and active threat footprints are excluded from expansion.
Diagonal moves are rejected if either adjacent cardinal cell is blocked, which
prevents routes from clipping obstacle corners. The drone's own start cell
remains traversable so it can escape if a threat passes over it; the target
must always be clear.

## Controls

| Input | Action |
| --- | --- |
| **Left click** | Place or remove a no-fly zone on the hovered cell |
| **Right click** | Relocate the target waypoint and replan immediately |
| **Space** | Pause / resume the simulation (threats included) |
| **R** | Reset the mission and restore the initial airspace |
| **L** | Export telemetry history to `flight_log.csv` |
| **M** | Toggle A* ⇄ Dijkstra and benchmark a live re-solve |
| **Esc / Q** | Quit |

Clicks on the home or target cells are rejected, as are attempts to set a
target inside a no-fly zone. Map edits made while paused still compute a new
route; motion stays frozen until Space is pressed again.

## How to Run

```bash
# Clone the published repository
git clone https://github.com/rboyapati2010-cell/autonomous-drone-path-planner.git
cd autonomous-drone-path-planner

# Set up the virtual environment
python3 -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
python -m pip install -r requirements.txt

# Verify the planner and simulation
pytest -q

# Launch the mission operations console
python main.py
```

The app opens a fixed 1240 × 820 window and begins the default mission
automatically. Press **M** to compare A* and Dijkstra, **L** to export the
flight log, and **Space** to pause.

Headless render check (useful in CI):

```bash
SDL_VIDEODRIVER=dummy AEGIS_SMOKE_FRAMES=30 .venv/bin/python main.py
```

## Architecture

```text
.
├── sim_engine.py      UI-independent model, A*/Dijkstra, threats, telemetry, CSV
├── main.py            Pygame app, operations renderer, input, benchmark HUD
├── test_sim.py        pytest unit + integration tests
├── requirements.txt   pygame + pytest
├── screenshot.png     Live UI capture from the default mission
└── README.md
```

`main.py` owns rendering and input only. It never computes routes; it calls
`toggle_no_fly()` / `set_target()` / `toggle_algorithm()` and renders the
engine's resulting state.

### `sim_engine.py`

| Component | Responsibility |
| --- | --- |
| `AStarPlanner` | Pure planner; returns `PathResult` with path, cost, expansions, algorithm, solve time, or a clear failure reason |
| `SearchAlgorithm` | `ASTAR` / `DIJKSTRA` search modes sharing one weighted graph model |
| `SearchBenchmark` | Snapshot of algorithm, nodes explored, solve time, cost, and route size |
| `MovingThreat` | Patrol motion, buffered footprint cells, route-segment intersection, point-to-segment math |
| `DroneSimulation` | Mission lifecycle, route execution, live replanning, map editing, battery/status state |
| `SimulationConfig` | Grid size, start/target, NFZ set, weather map, threat list, speed, clearance, sampling |
| `TelemetrySample` | Immutable telemetry rows used by the HUD export/log |

### Mission states

| State | Meaning |
| --- | --- |
| `EN ROUTE` | Valid route; drone moving |
| `THREAT HOLD` | Target temporarily masked; autonomous retries |
| `PAUSED` | Whole simulation frozen by Space |
| `MISSION COMPLETE` | Target cell reached |
| `NO ROUTE` | Target can no longer be reached statically |
| `BATTERY CRITICAL` | Battery exhausted before arrival |

## Dynamic Threat Replanning

Three `MovingThreat` circles patrol the map with their own velocity vectors and
bounce off the airspace boundary. Each has a configurable radius and safety
clearance.

Every active tick:

1. Threats move.
2. The engine builds the remaining route as a polyline (current position
   through every future waypoint), not just cell centres.
3. Each threat computes point-to-segment distance against that polyline,
   catching intrusions between two planned cells.
4. On intersection, the selected planner re-solves from the drone's current
   cell with all current threat footprints inflated by the clearance and
   treated as blocked.
5. The path, route cost, telemetry, HUD, and event stream update in place;
   `replan_count` increments.

If no route exists at that instant, the engine checks whether a static-only
route exists:

- **Static route exists** → `THREAT HOLD`; the drone waits and retries because
  the moving obstacle may uncover a corridor.
- **No static route** → `NO ROUTE` (`MissionStatus.UNREACHABLE`), reported
  cleanly with no invalid path.

## Telemetry CSV

Press **L** to write `flight_log.csv` next to the app:

```text
elapsed_s, x, y, heading_deg, speed_cells_s, battery_pct,
replan_count, mission_status, target_x, target_y, route_nodes
```

Samples are buffered at 10 Hz. Export includes a direct snapshot if the current
state is newer than the last sample. **R** starts a new mission with a fresh
trace.

## Tests

```bash
.venv/bin/python -m pytest -q
# 16 passed
```

The suite verifies:

- A* detours around a no-fly wall and avoids high-cost weather.
- Diagonal routes never cut blocked corners.
- Enclosed targets return `success=False`, an empty path, and a useful reason.
- A* and Dijkstra return the same optimal weighted cost, and A* expands no more
  nodes than Dijkstra.
- The live algorithm toggle benchmarks both searches without incrementing the
  mission replan counter.
- Initial routes avoid current dynamic threat cells.
- A threat moving into the remaining route triggers a real replan, changes the
  route, and produces a path that clears current threats.
- Pause freezes position and resume continues from the same point.
- NFZ placement/removal and target relocation update routes correctly.
- Unreachable missions remain stable when updated.
- The default mission replans in flight and completes.
- CSV export creates parent directories, includes the expected header, and
  writes telemetry rows.

## Configuring the Scenario

Pass a custom `SimulationConfig` to `DroneSimulation`, or edit
`make_default_config()`:

```python
from sim_engine import DroneSimulation, MovingThreat, SearchAlgorithm, SimulationConfig

config = SimulationConfig(
    width=40,
    height=30,
    start=(3, 26),
    target=(36, 3),
    static_no_fly={(10, 10), (11, 10)},
    weather={(20, 12): 3.5, (21, 12): 4.0},
    threats=[MovingThreat("RADAR-9", 18.0, 15.0, 2.2, 0.8, -0.4)],
    cruise_speed=5.2,
    threat_clearance=0.45,
)
sim = DroneSimulation(config)
sim.algorithm = SearchAlgorithm.DIJKSTRA   # optional: start in Dijkstra mode
```

Weather values are multipliers on the **incoming** step cost, not obstacles.
Threat clearance is measured in cells. Telemetry sampling, hold retry timing,
and cruise speed are also config fields.

## Notes and Limitations

- The Pygame UI is a single-window fixed layout for consistent operations
  review; the engine itself is display-independent.
- Threat footprints are conservatively rasterised to cells for planning, while
  collision checks use continuous circle/segment geometry.
- Weather changes route economics but not aircraft speed or battery drain.
- Benchmark comparisons use median-of-three wall-clock timings on one airspace
  snapshot; ordinary replans report single-run timing. These illustrate search
  behavior and are not a statistical performance study.
- No external art or font assets are required; the interface is drawn entirely
  with Pygame primitives and system fonts.
