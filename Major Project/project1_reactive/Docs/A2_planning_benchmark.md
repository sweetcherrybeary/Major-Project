# A2: grid, A* and travel times (results)

Work package A2 of the project plan: turn `building.yaml` into a planning grid,
find shortest paths with A*, and give the scheduler a travel-time matrix.

## What is implemented

| Plan step | Where |
| --- | --- |
| Load YAML, rasterize walls at 0.1 m, inflate by 0.27 m (robot radius 0.17 + 0.10 margin; raised to 0.45 m in B5, see below); hall segments kept as rectangles that can be blocked | `project1_reactive/tour/building.py` (`Building.grid(blocked)`, cached per blocked set; inflation done with NumPy instead of SciPy) |
| 8-connected A* with octile heuristic and `heapq`; returns waypoints and length in meters; line-of-sight shortcut; waypoints resampled at most 1 m apart | `project1_reactive/tour/astar.py` (`plan_path`) |
| Travel time = length x S / robot speed x per-segment `leg_multiplier`; matrix among start, stops and end cached; after a block only the robot's row is recomputed | `astar.py` (`TravelModel`) |
| Benchmark one A* call | `tools/benchmark_astar.py` (numbers below) |
| Tests | `test/test_tour_planning.py` (Building and A* section) and `test/test_astar.py` |

## Change made during A2 review

`line_of_sight` used to sample the line twice per cell and round, so the
shortcut step could graze cells of the inflated wall zone at inner corners.
Measured on `building.yaml` over all stop-to-stop paths, the closest any path
came to a wall was **0.250 m**, under the 0.27 m inflation (the robot still
cleared the wall by 8 cm). It now walks every cell the line touches
(`cells_on_line`, a supercover grid walk), and the closest approach is
**0.291 m**. `test_paths_keep_the_inflation_clearance` checks every path at
1 cm steps and fails on the old code.

## Benchmark (step 4)

`python3 tools/benchmark_astar.py` (and `--building config/building_lab.yaml`).
Measured Mon Dec 7, 2026 on the development machine; re-run on yours and
add a row.

| Building | Grid | One `plan_path` call (mean / max) | Robot travel-time row | Grid + full matrix after a block (worst) |
| --- | --- | --- | --- | --- |
| `building.yaml` (Gazebo, 12 x 8 m) | 120 x 80 at 0.1 m | 1.8 ms / 8.3 ms | 11 ms | 93 ms |
| `building_lab.yaml` (lab course) | 120 x 90 at 0.05 m | 2.0 ms / 7.3 ms | 19 ms | 104 ms |

Targets from the plan: one A* call under about 100 ms (met with a wide margin,
so the grid stays at 0.1 m; no need to coarsen to 0.2 m), and every replan
under 1 s (the worst full recompute after a block is about 0.1 s).

## Tests (A2 list in the plan)

| Plan test | Test |
| --- | --- |
| Straight hall length | `test_straight_hall_path_length` |
| A wall forces a detour / blocking a segment changes the route | `test_blocking_a_segment_forces_a_detour` |
| Unreachable goal returns None | `test_unreachable_goal_returns_none` |
| A* length equals Dijkstra on 50 random queries | `test_astar_matches_dijkstra_on_random_queries` (50 queries each with no block, `H_X`, and `H_S1` + `H_N2` blocked) |
| Waypoints never leave free space | `test_waypoints_are_free_and_close_together`, `test_paths_keep_the_inflation_clearance` |
| Detour rule (every single block leaves every stop reachable) | `test_any_single_blockage_keeps_every_stop_reachable` |
| Planning is fast | `test_one_plan_path_call_is_fast` |

## Later change (B5): inflation 0.45 m

Gazebo runs showed paths at 0.29 m from walls bring the robot inside the zone
where Avoid and Escape take over (0.47 m from its center), so it went back
and forth at junctions. `inflation_m` is now 0.45 in `building.yaml`; paths
stay at least 0.49 m from walls, every stop stays reachable with any single
hall blocked, and the tests above pass unchanged. See
`Docs/B5_gazebo_demo.md`.
