# Graph Report - RC-Car-Autopilot  (2026-12-27)

## Corpus Check
- 23 files · ~17,725 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 4 file(s) not represented in the graph (top: (none) 2, .ino 2)

## Summary
- 407 nodes · 759 edges · 18 communities (12 shown, 6 thin omitted)
- Extraction: 94% EXTRACTED · 6% INFERRED · 0% AMBIGUOUS · INFERRED: 45 edges (avg confidence: 0.87)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `fd1c672d`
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
- World
- CarLink
- Build guide: laptop-driven autopilot car
- Follower
- wrap
- FakeCar
- Tracks

## God Nodes (most connected - your core abstractions)
1. `Pilot` - 23 edges
2. `Receiver` - 21 edges
3. `App` - 19 edges
4. `Event` - 16 edges
5. `PhoneTests` - 15 edges
6. `CarLink` - 14 edges
7. `run()` - 14 edges
8. `Grid` - 13 edges
9. `Proposed implementation plan` - 13 edges
10. `Mission` - 12 edges

## Surprising Connections (you probably didn't know these)
- `test_mission_never_resumes_after_a_stop()` --uses--> `Mission`  [INFERRED]
  tests/test_laptop.py → laptop/mission.py
- `test_mission_saves_photo_and_report()` --uses--> `Mission`  [INFERRED]
  tests/test_laptop.py → laptop/mission.py
- `test_filter_reports_a_lost_position()` --uses--> `Pilot`  [INFERRED]
  tests/test_laptop.py → laptop/pilot.py
- `test_late_camera_picture_is_read_against_the_pose_it_was_taken_from()` --uses--> `Pilot`  [INFERRED]
  tests/test_laptop.py → laptop/pilot.py
- `test_mission_never_resumes_after_a_stop()` --uses--> `Pilot`  [INFERRED]
  tests/test_laptop.py → laptop/pilot.py

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Inspection mission: destination, verified photo, return** — docs_implementation_plan_runner, docs_product_requirements_point, docs_implementation_plan_arrival, docs_implementation_plan_photo, docs_product_requirements_home [EXTRACTED 1.00]
- **Layered stopping and explicit restart** — docs_product_requirements_r04, docs_implementation_plan_supervisor, docs_implementation_plan_watchdog, docs_implementation_plan_latch, docs_implementation_plan_preflight [EXTRACTED 1.00]

## Communities (18 total, 6 thin omitted)

### Community 0 - "test_laptop.py"
Cohesion: 0.07
Nodes (25): advance(), arc(), load_room(), plan(), key(), shift(), draw(), locate_marker() (+17 more)

### Community 1 - "Proposed implementation plan"
Cohesion: 0.08
Nodes (49): Acceptance evidence and fault checks, Arrival: navigation success, fresh pose and standstill, Planned inspection camera, Candidate Nav2 Collision Monitor, Hardware, initialization and operating decisions open, Measured footprint and minimum turning radius, Chassis and hardware feasibility gate, Initial-pose workflow remains undecided (+41 more)

### Community 3 - "mission.js"
Cohesion: 0.24
Nodes (17): buttons(), canvas, ctx, el(), enter(), fault(), finish(), frame() (+9 more)

### Community 4 - "server.py"
Cohesion: 0.13
Nodes (4): Mission, ensure_cert(), lan_ip(), main()

### Community 5 - "Receiver"
Cohesion: 0.08
Nodes (22): Receiver, cr_, discard_, Event, Armed, Hint, Invalid, Locked (+14 more)

### Community 6 - "Pilot"
Cohesion: 0.06
Nodes (10): Pilot, visible(), seen_through(), App, Decoder, run(), detect_markers(), PersonDetector (+2 more)

### Community 8 - "plan"
Cohesion: 0.36
Nodes (6): distance(), headingError(), inside(), plan(), room, turn()

### Community 9 - "World"
Cohesion: 0.15
Nodes (4): start(), make_app(), World, car_to_world()

### Community 10 - "CarLink"
Cohesion: 0.16
Nodes (4): CarLink, command_line(), parse_telemetry(), test_command_line_matches_decoder_format()

### Community 11 - "Build guide: laptop-driven autopilot car"
Cohesion: 0.14
Nodes (12): Command contract, ESP32 car controller, Host test of the decoder, Build guide: laptop-driven autopilot car, Car, First drive checklist, How it was checked without hardware, Known limits (+4 more)

### Community 13 - "wrap"
Cohesion: 0.21
Nodes (3): Filter, wrap(), move()

### Community 16 - "FakeCar"
Cohesion: 0.21
Nodes (6): FakeCar, test_link_recovers_after_laptop_restart_and_late_car(), scenario(), test_server_drives_the_car_over_udp(), capture(), scenario()

## Knowledge Gaps
- **22 isolated node(s):** `None`, `Armed`, `Hint`, `Stopped`, `Timeout` (+17 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 147 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **6 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Pilot` connect `Pilot` to `test_laptop.py`, `server.py`, `wrap`?**
  _High betweenness centrality (0.059) - this node is a cross-community bridge._
- **Are the 5 inferred relationships involving `Pilot` (e.g. with `App` and `test_filter_reports_a_lost_position()`) actually correct?**
  _`Pilot` has 5 INFERRED edges - model-reasoned connections that need verification._
- **What connects `None`, `Armed`, `Hint` to the rest of the system?**
  _22 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `test_laptop.py` be split into smaller, more focused modules?**
  _Cohesion score 0.07247223845704266 - nodes in this community are weakly interconnected._
- **Why does `Grid` connect `Grid` to `test_laptop.py`, `Pilot`?**
  _High betweenness centrality (0.049) - this node is a cross-community bridge._
- **Are the 2 inferred relationships involving `App` (e.g. with `Mission` and `Pilot`) actually correct?**
  _`App` has 2 INFERRED edges - model-reasoned connections that need verification._
- **Should `Proposed implementation plan` be split into smaller, more focused modules?**
  _Cohesion score 0.07738095238095238 - nodes in this community are weakly interconnected._