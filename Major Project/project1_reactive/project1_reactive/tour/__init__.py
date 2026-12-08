"""
Deliberative layer for adaptive tour scheduling (pure Python, no ROS).

* ``tour_types``   -- Stop, PlanItem, TourPlan, TourState.
* ``building``     -- building.yaml loader and planning grid.
* ``astar``        -- A* paths, distance fields and the travel-time model.
* ``scheduler``    -- orienteering scheduler (greedy insertion, 2-opt, talk extension).
* ``time_monitor`` -- slack, the four modes and replan triggers.
* ``policies``     -- FixedPolicy, AdaptivePolicy and NaivePolicy.
* ``sim``          -- headless tour simulator with seeded disruptions.
"""
