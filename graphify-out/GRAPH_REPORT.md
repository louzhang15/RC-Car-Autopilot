# Graph Report - Autopilot- RC Car  (2026-12-21)

## Corpus Check
- 18 files · ~17,605 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 4 file(s) not represented in the graph (top: (none) 2, .ino 2)

## Summary
- 393 nodes · 745 edges · 16 communities (10 shown, 6 thin omitted)
- Extraction: 94% EXTRACTED · 6% INFERRED · 0% AMBIGUOUS · INFERRED: 44 edges (avg confidence: 0.86)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `0d444f26`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- test_laptop.py
- Proposed implementation plan
- PhoneTests
- mission.js
- server.py
- Receiver
- Pilot
- Grid
- plan
- run
- CarLink
- Mission
- Follower
- wrap

## God Nodes (most connected - your core abstractions)
1. `Pilot` - 23 edges
2. `Receiver` - 21 edges
3. `App` - 18 edges
4. `Event` - 16 edges
5. `PhoneTests` - 15 edges
6. `CarLink` - 14 edges
7. `run()` - 14 edges
8. `Grid` - 13 edges
9. `Proposed implementation plan` - 13 edges
10. `Mission` - 11 edges

## Surprising Connections (you probably didn't know these)
- `test_filter_reports_a_lost_position()` --uses--> `Pilot`  [INFERRED]
  tests/test_laptop.py → laptop/pilot.py
- `test_late_camera_picture_is_read_against_the_pose_it_was_taken_from()` --uses--> `Pilot`  [INFERRED]
  tests/test_laptop.py → laptop/pilot.py
- `test_mission_never_resumes_after_a_stop()` --uses--> `Pilot`  [INFERRED]
  tests/test_laptop.py → laptop/pilot.py
- `test_mission_saves_photo_and_report()` --uses--> `Pilot`  [INFERRED]
  tests/test_laptop.py → laptop/pilot.py
- `test_mission_saves_photo_and_report()` --calls--> `Mission`  [INFERRED]
  tests/test_laptop.py → laptop/mission.py

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Inspection mission: destination, verified photo, return** — docs_implementation_plan_runner, docs_product_requirements_point, docs_implementation_plan_arrival, docs_implementation_plan_photo, docs_product_requirements_home [EXTRACTED 1.00]
- **Layered stopping and explicit restart** — docs_product_requirements_r04, docs_implementation_plan_supervisor, docs_implementation_plan_watchdog, docs_implementation_plan_latch, docs_implementation_plan_preflight [EXTRACTED 1.00]

## Communities (16 total, 6 thin omitted)

### Community 0 - "test_laptop.py"
Cohesion: 0.06
Nodes (29): advance(), arc(), load_room(), shift(), draw(), locate_marker(), marker_corners_world(), people_on_floor() (+21 more)

### Community 1 - "Proposed implementation plan"
Cohesion: 0.08
Nodes (49): Acceptance evidence and fault checks, Arrival: navigation success, fresh pose and standstill, Planned inspection camera, Candidate Nav2 Collision Monitor, Hardware, initialization and operating decisions open, Measured footprint and minimum turning radius, Chassis and hardware feasibility gate, Initial-pose workflow remains undecided (+41 more)

### Community 3 - "mission.js"
Cohesion: 0.24
Nodes (17): buttons(), canvas, ctx, el(), enter(), fault(), finish(), frame() (+9 more)

### Community 4 - "server.py"
Cohesion: 0.14
Nodes (5): ensure_cert(), lan_ip(), main(), start(), make_app()

### Community 5 - "Receiver"
Cohesion: 0.08
Nodes (22): Receiver, cr_, discard_, Event, Armed, Hint, Invalid, Locked (+14 more)

### Community 6 - "Pilot"
Cohesion: 0.06
Nodes (6): Tracks, Pilot, App, detect_markers(), PersonDetector, test_filter_reports_a_lost_position()

### Community 8 - "plan"
Cohesion: 0.36
Nodes (6): distance(), headingError(), inside(), plan(), room, turn()

### Community 9 - "run"
Cohesion: 0.11
Nodes (7): visible(), seen_through(), Decoder, run(), World, car_to_world(), world_to_car()

### Community 10 - "CarLink"
Cohesion: 0.18
Nodes (3): CarLink, command_line(), parse_telemetry()

### Community 13 - "wrap"
Cohesion: 0.13
Nodes (5): Filter, plan(), key(), wrap(), move()

## Knowledge Gaps
- **22 isolated node(s):** `cr_`, `discard_`, `Armed`, `Hint`, `Invalid` (+17 more)
  These have ≤1 connection - possible missing edges. (Counts symbols only; 137 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **6 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Pilot` connect `Pilot` to `test_laptop.py`, `server.py`, `run`, `Mission`, `wrap`?**
  _High betweenness centrality (0.063) - this node is a cross-community bridge._
- **Are the 5 inferred relationships involving `Pilot` (e.g. with `App` and `test_filter_reports_a_lost_position()`) actually correct?**
  _`Pilot` has 5 INFERRED edges - model-reasoned connections that need verification._
- **What connects `cr_`, `discard_`, `Armed` to the rest of the system?**
  _22 weakly-connected nodes found - possible missing edges._
- **Should `test_laptop.py` be split into smaller, more focused modules?**
  _Cohesion score 0.0648018648018648 - nodes in this community are weakly interconnected._
- **Why does `Grid` connect `Grid` to `test_laptop.py`, `Pilot`?**
  _High betweenness centrality (0.053) - this node is a cross-community bridge._
- **Should `Proposed implementation plan` be split into smaller, more focused modules?**
  _Cohesion score 0.07738095238095238 - nodes in this community are weakly interconnected._
- **Why does `App` connect `Pilot` to `server.py`?**
  _High betweenness centrality (0.049) - this node is a cross-community bridge._