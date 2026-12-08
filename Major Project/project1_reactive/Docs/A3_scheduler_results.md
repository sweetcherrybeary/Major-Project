# A3: scheduler (orienteering) results

Work package A3 of the project plan: choose which stops to visit, in what
order and with which talk version, to maximize value within the time left.

## What is implemented (`project1_reactive/tour/scheduler.py`)

| Plan step | Implementation |
| --- | --- |
| 1. Objective: value + 0.5 v full-talk bonus (D2); travel + talks + reserve <= time left; reserve 3 % of the budget | `plan()`; `reserve_fraction: 0.03` in `building.yaml`; 4 s per-stop turn overhead counted too |
| 2. Required stops: insertion from the robot to the end, then 2-opt; `feasible=False` with the best order if they do not fit | cheapest insertion (at least as good as nearest-neighbor insertion), `two_opt()` |
| 3. Optional stops: best value / extra time at the cheapest position while it fits | `_insert_optional()` |
| 4. 2-opt over the whole sequence (start and end fixed), retry insertion once | `plan()` |
| **Added: swap step** | `_swap_optional()`: replace one chosen optional stop with an unchosen one (refilling freed time) while the value rises (see below) |
| 5. Extend talks, best bonus per extra minute first | `_extend_talks()` |
| 6. Output: ETAs, predicted value, feasibility, `planning_ms` | `_make_plan()` |
| 7. Optimality check | `tools/optimality_gap.py` (results below) |
| 8. Works from any state (position, elapsed time, visited, blocked, slowdowns) | `TourState`; tested from mid-tour states |
| Deterministic ties (by stop id) | candidates sorted by id; strict comparisons keep the first |

## Change made during A3 review: the swap step

The value-per-minute rule can fill the spare time with a cheap stop and leave
no room for a better one. A brute-force check found such a case: six stops,
required tour plus 3 minutes spare; the greedy plan added S7 (value 5), while
the optimum adds S8 (value 6). After the greedy insertion and 2-opt, the
scheduler now tries replacing each chosen optional stop with each unchosen
one (cheapest insertion, 2-opt, then greedy refill), keeps the best improving
swap, and repeats until none helps. Every try is checked against the time
available, so plans still fit. That case is now a regression test.

## Optimality gap (step 7)

`python3 tools/optimality_gap.py --instances 50 [--seed N]`: random instances
of 7-8 stops (entrance included) from the real building, random budget 8-18
minutes, core talks only and no reserve so the scheduler and the brute force
solve the same problem. Gap = (optimum - scheduler) / optimum.

| Scheduler | Seed | Instances | Mean gap | Worst gap | Optimal |
| --- | --- | --- | --- | --- | --- |
| Before the swap step | 0 | 50 | 1.73 % | 12.5 % | 68 % |
| With the swap step | 0 | 50 | 0.07 % | 3.7 % | 98 % |
| With the swap step | 1 | 48 | 0.52 % | 13.0 % | 92 % |

(Instances where nothing but the required stops is possible are skipped, so a
seed can have fewer than 50.)

## Planning time ("done when": well under 1 s with 12 stops)

12 stops = the 10 real stops plus two extra (`--extra-stops` in
`tools/show_plan.py`, `EXTRA_STOPS` in `test/test_scheduler.py`). 45-minute
budget, measured Tue Dec 8, 2026 on the development machine:

| Stops | First plan (cold travel cache) | Replan (warm cache) | Replan after a new blockage |
| --- | --- | --- | --- |
| 10 | 157 ms | 0.6 ms | 135 ms |
| 12 | 201 ms | 1.4 ms | 184 ms |

The cold and new-blockage cases are dominated by the Dijkstra rows of the
travel-time model (A2); the scheduler itself takes about 1 ms.

## Milestone M2: plan() prints a valid tour for the real building file

`python3 tools/show_plan.py` prints the 15-, 30- and 45-minute tours.
Options: `--minutes`, `--elapsed`, `--at X Y`, `--visited ...`, `--blocked ...`,
`--extra-stops`. With the real building: 15 min, 6 stops, value 38; 30 min,
10 stops, value 67; 45 min, 10 stops, value 87 (the extra time goes to full
talks).

## Tests (A3 list in the plan)

| Plan test | Test |
| --- | --- |
| Required stops present when feasible | `test_plan_fits_and_keeps_required_stops` |
| Total time <= remaining | `test_plan_fits_and_keeps_required_stops`, `test_plans_fit_the_time_left_from_any_state` (mid-tour states with visited stops, blockages and slowdowns; reserve kept) |
| 2-opt never increases travel | `test_two_opt_never_increases_travel` |
| Visited stops never reappear | `test_visited_stops_never_reappear`, `test_plans_fit_the_time_left_from_any_state` |
| Same input gives same output | `test_same_input_same_plan` |
| Budget 15 < 30 < 45 in stops chosen | `test_bigger_budget_never_chooses_fewer_stops`, `test_bigger_budget_gives_more_value` |
| Matches brute force on tiny cases | `test_matches_brute_force_on_tiny_cases` (5 cases, exact), `test_close_to_brute_force_on_small_instance` |
| Required stops do not fit: feasible=False with the best order | `test_required_stops_that_do_not_fit_give_feasible_false` |
| Planning well under 1 s with 12 stops | `test_planning_with_twelve_stops_is_fast` |
