# Mission-Based Autonomous RC Car

Convert a ready-to-run RC car into a supervised rover that carries out missions in a mapped home. The operator chooses a destination and task; the rover localizes, plans, drives, performs the task, and reports the result.

**First mission:** go to **Inspection Point**, save a timestamped photo, and return to **Home**. Both destinations belong to a saved map of one room. The rover must work from more than one starting position without teaching a route or specifying turns.

## Laptop autopilot (current direction)

The laptop is the computer. An ESP32-CAM on the car sends camera frames to it over Wi-Fi and the car's ESP32 reports wheel ticks and an MPU-6050 gyro heading; the laptop finds people and wall markers, maps the room, plans a path the car can turn through, and sends steering and throttle to an ESP32 at 20 Hz. The [build guide](docs/build-guide.md) has the recommended car, parts list with prices, wiring, setup and first-drive steps.

- [laptop/server.py](laptop/server.py): pulls ESP32-CAM frames, serves the dashboard and runs the drive loop.
- [camera/camera.ino](camera/camera.ino): ESP32-CAM sketch that serves the newest JPEG frame.
- [laptop/mission.py](laptop/mission.py): the inspection mission: drive there, save a photo, drive Home, write a report.
- [laptop/pilot.py](laptop/pilot.py), [nav.py](laptop/nav.py), [vision.py](laptop/vision.py): localization (encoder, car gyro, ArUco wall markers), person detection and placement, car-shaped path planning and path following.
- [controller/controller.ino](controller/controller.ino): Wi-Fi UDP commands to servo and ESC pulses, range-sensor stop (front, rear and both front corners), wheel encoder, 250 ms failsafe.
- [cad/car-assembly.step](cad/car-assembly.step), built in SolidCraft with the printable parts beside it. The stock car is drawn from published sizes, so measure before printing.
- Checks without hardware: `.venv/Scripts/python -m pytest tests/test_laptop.py` and `.venv/Scripts/python laptop/sim.py --receiver build/receiver-test.exe`.

No part of this has run on a real car yet.

## Project status

The bench prototype runs locally. The actual car, sensors, ROS 2 distribution and operating limits remain open. No hardware has passed acceptance testing.

- Open the [mission simulator](phone/mission.html) in a browser. Choose one of three starts and select **Start run**. The phone or computer calculates a forward-only route in an empty simulated room. It saves a simulated map snapshot at Inspection Point and returns to Home. Try **Block path**, **Lose pose** or **Cancel** during either leg. Reports remain in browser storage for the last ten runs.
- Try the [vision tracker](phone/index.html) with a single bright pink card. It runs independently of the simulator. [Bench instructions](phone/bench.md) cover the live camera, local photo test and print fit.
- Print the [10 mm gauge](cad/fit-gauge.stl) before the [iPhone 15 cradle](cad/iPhone15-cradle.stl). Both have editable SolidCraft files in [cad](cad/).
- The [ESP32 bench receiver](controller/README.md) consumes serial samples and prints steering hints. There is no live phone-to-board connection or motor output.

The simulated room is 6 × 4 m with an assumed 0.56 m turn radius and 0.24 m footprint radius. The planner samples four arc–line–arc paths. It can miss valid paths. Simulated position is known, faults are injected by the operator, and the snapshot is a drawing. Real mapping, localization, obstacle sensing, inspection photography and vehicle control remain future work.

### Repeat the bench checks

Use Python with Playwright, Pillow and Chrome. Run these from the project root.

```sh
python tests/test_phone.py
python tests/test_mission.py
```

Build the [host receiver](controller/README.md) and run `python tests/replay.py ./receiver-test` with its executable path. This passes downloaded browser samples through the same decoder used by the sketch. Set `ROVER_WEBKIT` to a Playwright WebKit executable to repeat the mission and replay tests in that engine.

## Project documents

- [Product requirements, draft v0.2](docs/product-requirements.md): scope, requirements, acceptance tests, and expansion path.
- [Implementation plan](docs/implementation-plan.md): architecture, hardware measurements, delivery milestones, and decisions to resolve.

## Approach

Use [ROS 2 Nav2](https://github.com/ros-navigation/navigation2) for planning and path following. Keep mission orchestration separate from navigation. A vehicle adapter translates motion commands into stock steering-servo and speed-controller inputs. Odometry and a range sensor support navigation; a camera captures inspection photos. Donkeycar model training is not required.

The first release is supervised, indoors, and single-level. Stairs, public roads, and unattended operation are out of scope.
