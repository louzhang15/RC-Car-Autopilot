# Graph Report - lidar-autopilot  (2026-12-28)

## Corpus Check
- 30 files · ~29,871 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 5 file(s) not represented in the graph (top: (none) 3, .ino 2)

## Summary
- 559 nodes · 996 edges · 30 communities (16 shown, 14 thin omitted)
- Extraction: 93% EXTRACTED · 7% INFERRED · 0% AMBIGUOUS · INFERRED: 65 edges (avg confidence: 0.88)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `35860a59`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- test_lidar.py
- Proposed implementation plan
- PhoneTests
- mission.js
- CarLink
- Receiver
- Pilot
- Grid
- plan
- sim.py
- server.py
- Build guide: laptop-driven autopilot car
- Follower
- Filter
- test_server_drives_the_car_over_udp
- test_laptop.py
- Record3D
- parametrize
- beside
- test_dashboard_script_has_no_syntax_error
- PersonDetector
- test_person_stepping_in_front_is_never_hit
- test_server_without_hardware_drives_the_simulated_car
- Tracks
- test_a_parked_car_does_not_drift
- Pilot
- test_carried_or_restarted_car_does_not_corrupt_the_pose

## God Nodes (most connected - your core abstractions)
1. `Pilot` - 33 edges
2. `Receiver` - 21 edges
3. `App` - 20 edges
4. `run()` - 17 edges
5. `Event` - 16 edges
6. `PhoneTests` - 15 edges
7. `CarLink` - 14 edges
8. `Grid` - 13 edges
9. `wrap()` - 13 edges
10. `Proposed implementation plan` - 13 edges

## Surprising Connections (you probably didn't know these)
- `Which sensor` --references--> `depth_to_scan()`  [INFERRED]
  docs/lidar.md → laptop/lidar.py
- `How it works` --references--> `depth_to_scan()`  [INFERRED]
  docs/lidar.md → laptop/lidar.py
- `How it works` --references--> `Record3D`  [INFERRED]
  docs/lidar.md → laptop/iphone.py
- `How it works` --references--> `LD19`  [INFERRED]
  docs/lidar.md → laptop/lidar.py
- `beside()` --uses--> `Pilot`  [INFERRED]
  tests/test_laptop.py → laptop/pilot.py

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Inspection mission: destination, verified photo, return** — docs_implementation_plan_runner, docs_product_requirements_point, docs_implementation_plan_arrival, docs_implementation_plan_photo, docs_product_requirements_home [EXTRACTED 1.00]
- **Layered stopping and explicit restart** — docs_product_requirements_r04, docs_implementation_plan_supervisor, docs_implementation_plan_watchdog, docs_implementation_plan_latch, docs_implementation_plan_preflight [EXTRACTED 1.00]

## Communities (30 total, 14 thin omitted)

### Community 0 - "test_lidar.py"
Cohesion: 0.08
Nodes (17): check_phone_scan(), packet(), phone_view(), record3d_picture(), test_a_hole_in_the_depth_picture_is_not_free_space(), test_a_jammed_ld19_does_not_report_turns(), test_a_phone_that_looks_down_claims_nothing_beyond_its_picture(), test_a_slow_laptop_skips_phone_pictures_instead_of_falling_behind() (+9 more)

### Community 1 - "Proposed implementation plan"
Cohesion: 0.08
Nodes (49): Acceptance evidence and fault checks, Arrival: navigation success, fresh pose and standstill, Planned inspection camera, Candidate Nav2 Collision Monitor, Hardware, initialization and operating decisions open, Measured footprint and minimum turning radius, Chassis and hardware feasibility gate, Initial-pose workflow remains undecided (+41 more)

### Community 3 - "mission.js"
Cohesion: 0.24
Nodes (17): buttons(), canvas, ctx, el(), enter(), fault(), finish(), frame() (+9 more)

### Community 4 - "CarLink"
Cohesion: 0.17
Nodes (3): CarLink, command_line(), parse_telemetry()

### Community 5 - "Receiver"
Cohesion: 0.08
Nodes (22): Receiver, cr_, discard_, Event, Armed, Hint, Invalid, Locked (+14 more)

### Community 6 - "Pilot"
Cohesion: 0.08
Nodes (3): Mission, App, detect_markers()

### Community 8 - "plan"
Cohesion: 0.36
Nodes (6): distance(), headingError(), inside(), plan(), room, turn()

### Community 9 - "sim.py"
Cohesion: 0.07
Nodes (7): seen_through(), start(), Car, Decoder, run(), World, car_to_world()

### Community 10 - "server.py"
Cohesion: 0.06
Nodes (20): decode_depth(), lens(), depth_to_scan(), advance(), arc(), load_room(), plan(), key() (+12 more)

### Community 11 - "Build guide: laptop-driven autopilot car"
Cohesion: 0.08
Nodes (21): Command contract, ESP32 car controller, Host test of the decoder, Build guide: laptop-driven autopilot car, Car, First drive checklist, How it was checked without hardware, Known limits (+13 more)

### Community 16 - "test_server_drives_the_car_over_udp"
Cohesion: 0.21
Nodes (7): FakeCar, test_link_recovers_after_laptop_restart_and_late_car(), scenario(), test_server_drives_the_car_over_udp(), capture(), scenario(), spin()

### Community 18 - "Record3D"
Cohesion: 0.08
Nodes (13): How it works, Obstacle detection with LiDAR, Open-source projects, What was tested, Which sensor, Wiring the D500 / LD19, Record3D, within() (+5 more)

### Community 19 - "parametrize"
Cohesion: 0.17
Nodes (8): test_a_hole_in_the_scan_does_not_erase_a_person(), test_lidar_drives_around_a_box_that_is_not_on_the_map(), test_mission_never_resumes_after_a_stop(), test_random_rooms_never_touch_anyone(), test_random_rooms_with_unmapped_boxes_never_touch_anything(), test_server_refuses_a_real_car_with_a_simulated_lidar(), test_simulated_mission_a_to_b_and_home(), with_boxes()

### Community 20 - "beside"
Cohesion: 0.17
Nodes (10): beside(), drive_past(), test_car_waits_while_someone_walks_near_and_only_then(), test_dashboard_drops_a_hit_when_the_planner_does(), test_lidar_ignores_the_car_itself(), test_lidar_keeps_a_box_that_stands_against_the_sofa(), test_lidar_keeps_the_pose_right_without_any_marker(), test_lidar_removes_a_person_the_camera_only_imagined() (+2 more)

### Community 27 - "test_a_parked_car_does_not_drift"
Cohesion: 0.50
Nodes (3): test_a_car_that_was_pushed_stops_instead_of_driving_on_a_wrong_position(), test_a_parked_car_does_not_drift(), watch()

### Community 29 - "Pilot"
Cohesion: 0.15
Nodes (8): Pilot, test_a_marker_in_the_wrong_place_is_ignored_while_the_walls_fit(), test_car_stands_still_before_it_changes_direction(), test_filter_reports_a_lost_position(), test_late_camera_picture_is_read_against_the_pose_it_was_taken_from(), test_least_throttle_that_turns_the_motors_is_respected(), test_lidar_forgets_what_has_moved_away(), test_mission_saves_photo_and_report()

## Knowledge Gaps
- **22 isolated node(s):** `cr_`, `discard_`, `Armed`, `Hint`, `Invalid` (+17 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 224 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **14 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Pilot` connect `Pilot` to `Pilot`, `sim.py`, `server.py`, `parametrize`, `beside`, `PersonDetector`, `test_a_parked_car_does_not_drift`?**
  _High betweenness centrality (0.071) - this node is a cross-community bridge._
- **Are the 13 inferred relationships involving `Pilot` (e.g. with `App` and `beside()`) actually correct?**
  _`Pilot` has 13 INFERRED edges - model-reasoned connections that need verification._
- **What connects `cr_`, `discard_`, `Armed` to the rest of the system?**
  _22 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `test_lidar.py` be split into smaller, more focused modules?**
  _Cohesion score 0.07657657657657657 - nodes in this community are weakly interconnected._
- **Why does `App` connect `Pilot` to `server.py`, `Record3D`, `Pilot`, `PersonDetector`?**
  _High betweenness centrality (0.047) - this node is a cross-community bridge._
- **Are the 11 inferred relationships involving `run()` (e.g. with `.go()` and `.on_camera()`) actually correct?**
  _`run()` has 11 INFERRED edges - model-reasoned connections that need verification._
- **Should `Proposed implementation plan` be split into smaller, more focused modules?**
  _Cohesion score 0.07738095238095238 - nodes in this community are weakly interconnected._