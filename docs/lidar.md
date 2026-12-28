# Obstacle detection with LiDAR

The pilot takes LiDAR scans and drives around things that are not on the map. The scan format is the same for every source, so the sensor can change without touching the pilot: `server.py --lidar sim`, `ld19`, `iphone` or `none`. Simulated LiDAR is the default, and the server refuses to drive a real car with it. [Setup steps](simple-car-setup.md). Nothing here has run on a real sensor or a real car yet. Prices were read on 2026-12-27 and exclude shipping and tax.

## Which sensor

| Source | Cost | Works on the moving car from a Windows laptop | State in this repo |
|---|---|---|---|
| Spinning 2D LiDAR: Waveshare D500 kit (LDROBOT STL-19P, the LD19's successor) | US$95.99 / CA$135.14 at Waveshare, CA$149.99 at RobotShop Canada | Yes. One wire to the car's ESP32, which passes the bytes to the laptop | Reader written and tested against the LD19 manual's packet format. Not tried on the sensor |
| iPhone Pro LiDAR over USB with Record3D ($3.99) | $3.99 | No. The phone must stay on a cable to the laptop | Not written |
| iPhone Pro LiDAR over Wi-Fi with Record3D (+$2.99) | $6.98 | Yes. The stream is WebRTC video with depth packed as colour, 0 to 3 m, lossy, 44 degrees wide | [iphone.py](../laptop/iphone.py). Tested against a stand-in for the app and a recording from a real iPhone. Not tried on a live phone |
| iPhone Pro LiDAR with a self-built app | Free | Needs a Mac with Xcode to build the app | Not written |
| iPhone camera in a Safari page plus a depth model on the laptop | Free | Yes, on any iPhone. Distance is estimated from one picture, so glass and thin chair legs are missed | Not written. `depth_to_scan` would take the model's output |

A web page in iOS Safari cannot read the LiDAR. WebXR and its depth API are not supported on iOS.

Recommendation: the D500 kit. It weighs 45 g, sees all the way round out to 12 m, and needs no app and no command to start. The LD19 itself is discontinued at Waveshare and out of stock at RobotShop Canada. The runner-up is the Slamtec RPLIDAR C1 at US$69.00 (Bots and Gears) or CA$88.71: it is 110 g, draws 800 mA at start, needs a 4.8 to 5.2 V supply and a start command, and has no reader here.

An iPhone Pro (about 200 g, 150 mm long) is also a heavy load for a 229 x 118 mm car on two N20 motors.

Also needed for the D500: a 5 V 1 A buck-boost regulator (for example Pololu S7V8F5) and a 470 µF capacitor. Four AA cells swing from about 6.4 V to under 4.5 V, and the sensor accepts 4.5 to 5.5 V.

Not verified: that the STL-19P's packets match the LD19's byte for byte (two open-source drivers treat them as one family, and one of those, kaiaai/LDS, marks the STL-19P "needs testing"), which way the zero mark faces relative to the connector, and prices at Amazon.ca and AliExpress.

## Wiring the D500 / LD19

| Sensor pin | Goes to |
|---|---|
| 1 Tx | ESP32 GPIO 16 |
| 2 PWM | GND. The STL-19P data sheet (3.2 and 5.3) says it "must be grounded" when no speed signal is used, and it then holds 10 turns a second. Waveshare's page allows an open pin, but an open wire beside the motors can pick up pulses that the sensor reads as a speed signal |
| 3 GND | Common ground |
| 4 5 V | The regulator's output, with the capacitor across pins 3 and 4. Not the ESP32's 5 V pin |

Mount it higher than everything else on the car. The program ignores hits on the car itself, so whatever stands behind the camera mast stays unseen. Point the triangle mark on its cap toward the front of the car. Put its position in the `lidar` block of [room.json](../laptop/room.json): `x` and `y` in metres from the car's centre, `yaw` in degrees.

The beam is one flat sheet at the sensor's own height. Anything lower than the sensor (a cable, a shoe) and anything that overhangs above it (a table top) stays invisible to it. The four range sensors and the map cover those.

## How it works

- `lidar.LD19` rebuilds one scan per turn from the sensor's 47-byte packets and drops any packet with a wrong checksum.
- `Pilot.on_scan` places each hit on the map using the position the car had when the scan was taken. Hits within 10 cm (`clearance`) of a wall, furniture or person already on the map are left out, and so are hits on the car itself. Every cell a beam passes through is emptied, so a person who walks away leaves the map on the next scan. A part of the circle that is missing, for example after a lost Wi-Fi packet, empties nothing. A hit that is never looked at again is dropped after 30 s.
- The planner and the "is the next 25 cm clear" check then treat LiDAR hits like any other obstacle.
- The car stops when no scan with at least a third usable readings has arrived for 1 s ("stopped: LiDAR feed lost"). `--lidar none` drives without LiDAR.
- `iphone.Record3D` connects to the Record3D app, turns the colours back into metres and hands the picture to `lidar.depth_to_scan`. "Over 3 m" and "no reading" are the same colour in that video, so neither counts as free space. Nothing within 40 cm of the lens is erased, because the picture does not show the floor there. An obstacle that moved away can therefore stay on the map for up to 30 s.
- Any other source can send scans with `POST /scan` and a JSON body `{"angles": [...], "ranges": [...]}`: radians counter-clockwise from the sensor's forward, sorted by angle; metres, 0 for "not valid", `max_range` or more for "nothing there".

## What was tested

All in the simulator ([tests/test_laptop.py](../tests/test_laptop.py), [tests/test_lidar.py](../tests/test_lidar.py)), with the simple car's size, 1 cm range noise and scans arriving 100 ms late:

- A 40 cm box across the straight route that the map does not have: the car drives round it and arrives, with a 360 degree sensor and with the iPhone's view (44 degrees, 3 m).
- 10 random rooms for each of those two sensors, each with two unmapped boxes and two unmapped people: no contact. A separate run of 24 other rooms had no contact on 72 trips; 71 arrived and one stopped with "path blocked" (iPhone view).
- The person detector (YOLOv8n with its published weights; nothing is trained here) on 113 COCO validation photos of one standing person, cropped to what this camera would show: found in 73% at 1.0 m, 91% at 1.4 m, 96% at 1.8 m and 99% at 2.5 m. The simulator assumes 0% below 1.8 m and 85% beyond.
- 40 more random rooms, first with that detector and then with one that finds nobody: 119 of 120 trips arrived each time, no contact. LiDAR alone kept the car off people.
- A covered sensor, a black box that gives no depth, a tilted phone, the car's own mast, a box against the sofa and a gap in the LiDAR data each have their own test.
- A scan with a 48 degree hole (one lost packet) does not erase a person who stands there.
- Video in the Record3D format, sent over a real WebRTC connection by a stand-in for the app, comes out as the right scan. On 40 pictures of a recording from a real iPhone (the app author's sample, not kept here) the distances are plausible, and the filter for blended colours cut false near points from 196 to 1.5 a picture.
- LD19 bytes sent over UDP to the running server, as the ESP32 would send them, let the car start; without them it refuses.

One comparison run outside the test suite, 20 more random rooms of the same kind, three trips each:

| | Contacts | Trips finished | Mean time for the three trips |
|---|---|---|---|
| No LiDAR (camera and four range sensors) | 0 | 54 of 60 | 56 s |
| 360 degree LiDAR | 0 | 60 of 60 | 45 s |
| 60 degree forward LiDAR | 0 | 60 of 60 | 40 s |

Without LiDAR the car finds a box only when a range sensor is 30 cm from it, then backs off and replans, and six times it gave up. With LiDAR it sees the box from across the room and plans round it once.

The simulator takes each scan in an instant. A real sensor needs 100 ms a turn, so the scan smears while the car turns. A separate run with that smear had no contact and arrived on 12 of 12 trips in the mapped room.

The LiDAR does not correct the car's position. Wall markers still do that. It does not tell people from furniture either: the camera finds people.

## Open-source projects

| Project | License | Use here |
|---|---|---|
| [record3d-simple-wifi-streaming-demo](https://github.com/marek-simonik/record3d-simple-wifi-streaming-demo) and its [3D video demo](https://github.com/marek-simonik/record3d-wifi-streaming-and-rgbd-mp4-3d-video-demo) | MIT | The connection steps and colour code in `iphone.py` follow them |
| [aiortc](https://github.com/aiortc/aiortc) | BSD-3-Clause | Receives the iPhone's video |
| [Pololu VL53L1X library](https://github.com/pololu/vl53l1x-arduino) | BSD-3-Clause | Range sensors on the ESP32 |
| [arduino-esp32](https://github.com/espressif/arduino-esp32) | LGPL-2.1 | ESP32 core |
| [ultralytics](https://github.com/ultralytics/ultralytics) | AGPL-3.0 | Person detection. If you share this program or run it as a service for others, the AGPL asks you to publish its source too |
| [kaiaai/LDS](https://github.com/kaiaai/LDS), [ldlidar_stl_ros2](https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2), [sllidar_ros2](https://github.com/Slamtec/sllidar_ros2) | Apache-2.0, MIT, BSD-2-Clause | Not used. The ESP32 only passes bytes on, and the last two need ROS 2 |
| [record3d](https://github.com/marek-simonik/record3d) (Python, USB) | LGPL-2.1 | Not used: it needs a cable |
