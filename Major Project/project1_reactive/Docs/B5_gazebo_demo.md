# B5: integration and Gazebo demo runs

Goal (project plan): show the full system working in Gazebo on one seed with a
blocked hall, for both policies. Done when: two logged Gazebo runs and two
videos on the same seed.

## Changes made for B5

| File | Change |
| --- | --- |
| `project1_reactive/tour_manager.py` | The tour clock uses the node clock (`clock_s()`), which is simulation time in Gazebo. Before, it used the computer's clock: with Gazebo at about 20 % of real time the robot covered a fifth of the planned distance per tour minute, so every tour ran late. On the real robot (`use_sim_time` false) nothing changes. |
| `launch/tour_sim.launch.py` | `use_sim_time: true` for the tour manager and the disruption injector (the injector reads the tour clock from `tour/status`); a static `map -> odom` transform at the spawn pose so RViz shows the building frame; uses `rviz/tour.rviz`. |
| `launch/project1.launch.py` | New `rviz_config` launch argument (default: the old `rviz/project1.rviz`); new `gz_gui` argument (`false` = Gazebo server only), also passed through by `tour_sim.launch.py`. |
| `rviz/tour.rviz` | New: building frame, status line (phase, tour clock, mode, slack, value), stop discs (blue planned, green visited, grey dropped), planned route (orange), current leg (yellow), robot, lidar, occupancy grid. |
| `config/building.yaml` | `inflation_m` 0.27 -> 0.45 (see below). `spawn.yaw` 0.0 -> 3.1416: the robot faces the dock, so the undock backs it into the open hall instead of toward the west wall (as found in B1). The world file was regenerated. The headless simulator starts at the entrance stop, so its results do not change. |
| `tools/check_calibration.py` (+ `test/test_calibration.py`) | Step 1: compares planned and actual leg times from a tour log, fits actual = a x planned + b, prints the finish error and a suggested `robot_speed_mps` and `turn_overhead_s`. |
| `tools/pick_demo_seed.py` | Step 2: ranks seeds for the demo (both policies meet a blockage, adaptive on time while fixed is late, one blocked hall). |
| `project1_reactive/odom_corrector.py`, `HeadingCorrector` in `geometry.py`, `test/test_odom_corrector.py`, `config/params.yaml` | Simulation odometry heading correction (see below). |
| `tools/check_odom_drift.py` | Odometry vs Gazebo truth, with the turn ratio for `yaw_scale`. |
| `project1_reactive/tour_manager.py` | Also: tour time limit (2 x budget) and log written on Ctrl+C; new `ended` column. |

## Timing

The tour clock is 3 x simulation time (D5): a 30-minute tour is 10 simulated
minutes. Check Gazebo's real-time factor (RTF, bottom right). At 20 % RTF a
10-minute simulated run takes about 50 real minutes, and the fixed policy's
late tour on the demo seed (about 39 tour minutes) about 65 real minutes.
A lab machine with a GPU runs much closer to real time.

## Gazebo window crashes (WSL)

Gazebo's 3D window can crash under WSL (`Segmentation fault` in
`MinimalScene ... RenderThreadRhiOpenGL`), and it takes the whole simulation
with it. The videos only need RViz, so add `gz_gui:=false` to every launch
below: Gazebo then runs server-only (physics, sensors and robot as before, no
window), which is also faster. The blockage shows up in RViz in the lidar
scan and the occupancy grid.

## Odometry heading drift (simulation)

`tools/check_odom_drift.py` compares odometry with Gazebo's true pose. The
first run showed the simulated Create 3 over-counting every turn in place:
the undock turn of 172 deg read as 184 deg, a ratio of 1.063 over 195 deg of
turning. Straight driving was accurate. The 12 deg heading error put the robot
0.2 m to the side per meter driven (0.57 m after 2.8 m), so it missed stops
and the occupancy grid showed rotated copies of the building. The real
Create 3 fuses a gyro, so this is a simulator effect.

Fix: the `odom_corrector` node (started by `tour_sim.launch.py`) divides each
heading change by `yaw_scale: 1.063` (config/params.yaml) and republishes
`/odom_corrected`; the controller, the mapper and the tour manager use it in
simulation. Check it with
`python3 tools/check_odom_drift.py --odom-topic odom_corrected`: the heading
error should stay within a few degrees and the turn ratio near 1.0. The new
`yaw_scale` is the old one times that ratio.

The tour manager also ends a tour that is still running at 2 x the budget
(`max_tour_factor`, logged as `ended: timeout`) and writes the log on Ctrl+C
(`ended: interrupted`).

## Paths kept outside the reflex zone

With odometry fixed, the robot still drove back and forth near walls at
junctions. Cause: Avoid and Escape take over when a wall is within 0.47 m of
the robot's center (radius 0.17 m + 1 ft), but A* only kept paths 0.27 m
from walls (`inflation_m`), and its shortcuts passed 0.29 m from inner
corners. The plan itself drove the robot into the reflex zone; Avoid turned
it away, FollowPath re-aimed at the same waypoint, and so on.

Fix: `inflation_m: 0.45` in config/building.yaml (A2 used 0.27). Planned paths
now stay at least 0.49 m from walls, every stop is still reachable with any
single hall blocked, and paths are about 3 % longer. All tests pass.
Headless (tuning seeds, medium): adaptive 80 % on time (unchanged), fixed
23 % (was 27 %).

## Step 1: undisturbed run and calibration

    ros2 launch project1_reactive tour_sim.launch.py policy:=adaptive budget_min:=30 use_injector:=false gz_gui:=false
    # wait for the "finish" event, Ctrl+C, then:
    cd ~/p1_ws/src/project1_reactive && python3 tools/check_calibration.py

If the finish error is more than about 10 %, put the suggested
`robot_speed_mps` and `turn_overhead_s` into `config/building.yaml`, rebuild,
and repeat. Then rerun the headless experiments (they use the same values).

Results (fill in):

| Run | Predicted finish | Actual finish | Error | robot_speed_mps | turn_overhead_s |
| --- | --- | --- | --- | --- | --- |
| 1 |  |  |  | 0.20 | 4 |

## Step 2: the two demo runs (seed 128, 30 minutes)

`python3 tools/pick_demo_seed.py` (test seeds 101-130, medium disruptions,
with `inflation_m: 0.45`) suggests seed 128: one blockage, hall `H_N1` (the
north hall, west half) at tour second 686. Headless: fixed meets it and
finishes at 35.8 min (late), value 52; adaptive meets it and finishes at
29.0 min (on time), value 54. (Seed 124 was the pick with the old 0.27 m
inflation; with the longer, safer paths its adaptive run ends at 30.8 min.) Gazebo injects only the blockage (no crowds or
small delays), so the Gazebo runs should be a little faster. Rerun the tool
after any calibration change.

    ros2 launch project1_reactive tour_sim.launch.py policy:=fixed budget_min:=30 seed:=128 gz_gui:=false
    ros2 launch project1_reactive tour_sim.launch.py policy:=adaptive budget_min:=30 seed:=128 gz_gui:=false

Record each run from the "plan start" event to the "finish" event, with RViz
visible (the status line shows mode and slack). Recording on Windows:
OBS Studio (Display Capture) records the whole screen, including the Gazebo
and RViz windows from WSL; the video can be sped up 4-5 x afterwards.

## Step 3: logs

Each run writes `~/tour_logs/<policy>_30min_seed128_<time>.json` (every event:
plans with mode and predicted finish, legs, arrivals, talks, blockages, the
summary row) and appends the summary to `~/tour_logs/robot_runs.csv`. Copy
both JSON files and the CSV into `results/gazebo/` for the report's timeline
figure.

Results (fill in):

| Policy | On time | Finish (tour min) | Value | Stops | Replans | Blocks met | Video |
| --- | --- | --- | --- | --- | --- | --- | --- |
| fixed |  |  |  |  |  |  |  |
| adaptive |  |  |  |  |  |  |  |

## Optional (step 4): 15-minute budget

    python3 tools/pick_demo_seed.py --budget 15
