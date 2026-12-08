# A4: time monitor and replanning policies (results)

Work package A4 of the project plan: watch progress, classify it into four
modes, and decide when and how to replan.

## What is implemented

| Plan step | Implementation |
| --- | --- |
| 1. Slack (D6) and the four modes; behind vs critical by asking the scheduler whether a core-only plan fits | `TimeMonitor.assess()` and `classify()` in `tour/time_monitor.py` (`scheduler.remaining_time(core_only=True)`) |
| 2. Modes to actions; never cut a talk in progress | `AdaptivePolicy._replan()`: ahead / on track replan with full talks allowed (extend talks or add a stop when there is room); behind / critical replan with core talks only (upcoming talks shrink; if that still does not fit, the scheduler leaves out the lowest value-per-minute optional stops; required stops stay). Talks are never cut: the simulator and the tour manager send TICK and BLOCKED only while driving. |
| 3. Replan triggers (D10) with hysteresis | `mode_changed()` (a new mode must hold 2 checks), `can_replan()` (TICK replans at least 5 tour seconds apart), `leg_is_off()` (10 % and 20 s over the estimate). ARRIVED and BLOCKED always replan. |
| 4. Learn leg times (alpha 0.5, decay to 1 with tau 120 s) | `learn_leg()`, `decay()` |
| 5. BLOCKED: mark, A*, scheduler; unreachable next stop dropped | the caller adds the segment to `state.blocked`; policies replan or re-route; `Policy._reachable()` drops stops with no route |
| 6. Adaptive and Fixed (D8) through one `on_event()` | `tour/policies.py` (`FixedPolicy`, `AdaptivePolicy`, plus `NaivePolicy` for robot tests), `make_policy(name, scheduler)` |

## Starting point and changes

Colin's earlier full versions (in the Dec 7 repository, before they became
stubs) were the starting point. Changes during the A4 review:

* **Mode-dependent replans** (step 2). The old adaptive policy always replanned
  with full talks allowed; behind and critical now replan with core talks
  only, as the plan's mode-to-action table says. On tuning seeds this changed
  no headline number, so it is a faithfulness change, not a tuning change.
* **Unreachable stops dropped by every policy** (step 5). The fixed and naive
  policies now drop a stop with no route from the robot's position, not only
  one with no route to the end.
* `classify()` split out of `assess()` so the D6 thresholds can be tested on
  their own; `leg_is_off()` and `learn_leg()` ignore infinite estimates.

## Headless check on tuning seeds (1-10 only, per the plan)

`tour/sim.py`, 15/30/45-minute budgets x seeds 1-10 = 30 tours per row.
Test seeds 101-130 are kept for the real experiments.

| Disruptions | Policy | On time | Mean value | Required visited | Replans per tour |
| --- | --- | --- | --- | --- | --- |
| low | fixed | 80.0 % | 62.9 | 100 % | 0.2 |
| low | adaptive | 93.3 % | 61.6 | 100 % | 9.9 |
| medium | fixed | 26.7 % | 54.9 | 100 % | 0.9 |
| medium | adaptive | 80.0 % | 56.5 | 100 % | 11.9 |
| high | fixed | 13.3 % | 54.6 | 100 % | 0.8 |
| high | adaptive | 70.0 % | 54.7 | 100 % | 13.4 |

Why adaptive replans (medium, per tour): 8.2 on arrival, 1.2 slow leg,
1.1 mode change to ahead, 0.5 to on track, 0.8 blocked. So apart from the
one-per-arrival rule, about 3-4 monitor-driven replans per tour: the count
stays small. Slowest single plan: 195 ms.

**Late adaptive tours (medium):** all six are 15-minute tours or tours with
two blocks, where a blocked hall made even the required-stop tour longer than
the budget (for example `H_X`, the hall between the required stops S3 and S2).
Required stops cannot be dropped, so these are unavoidable for any policy;
consider this when setting the disruption model (D3, D9).

## Tests (A4 list in the plan)

`test/test_policies.py` (14 tests) and the A4 tests in `test_tour_planning.py`:

| Plan test / done-when | Test |
| --- | --- |
| Fixed policy never changes the stop list | `test_fixed_policy_keeps_its_stops`, `test_fixed_policy_keeps_stops_and_talks_after_a_reroute` |
| Adaptive drops optional stops when critical | `test_adaptive_drops_optional_stops_when_critical` |
| Behind gives core talks | `test_adaptive_uses_core_talks_when_behind` |
| Hysteresis: no more than one replan in 5 s | `test_no_more_than_one_tick_replan_in_five_seconds`, `test_one_odd_check_does_not_change_the_mode`, `test_mode_change_needs_two_checks` |
| A blocked stop is dropped rather than looping forever | `test_unreachable_stop_is_dropped` (fixed, adaptive, naive; `H_N2` + `H_E` cut off S9) |
| Scripted timeline gives the expected mode sequence | `test_scripted_timeline_gives_expected_mode_sequence` |
| Both policies callable through one interface | `test_all_policies_share_one_interface` |
| D6 thresholds, leg-off rule, learning, decay | `test_classify_follows_d6_thresholds`, `test_leg_is_off_needs_ten_percent_and_twenty_seconds`, `test_leg_learning_moves_toward_ratio`, `test_learned_slowdown_decays_back_toward_one`, `test_slow_leg_triggers_one_replan_and_learns` |
