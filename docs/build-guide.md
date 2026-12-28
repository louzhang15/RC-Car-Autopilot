# Build guide: laptop-driven autopilot car

The laptop does all the thinking. An ESP32-CAM on the car sends camera frames to the laptop over Wi-Fi, and the car's ESP32 reports wheel ticks and a gyro heading. The laptop finds people and wall markers, keeps a map, plans a path the car can actually drive, and sends steering and throttle to an ESP32 on the car 20 times a second. The ESP32 drives the stock steering servo and speed controller and stops the car on its own if commands stop for 250 ms, a range sensor sees something too close in the direction it is driving (30 cm front and rear, 15 cm at the front corners), or a range sensor stops answering.

![Front view of the assembly](../cad/car-assembly-front.png)

## Car

**Redcat Ascent LCG 1/10 crawler (RER22767).** Horizon Hobby lists it at $319.99, with sale prices down to $209.99. It has a separate crawler ESC (V4, 7.4 V BEC), a separate 4-channel receiver and a standard-size digital servo, so the ESP32 can take the receiver's place with plain 3-pin servo leads. A crawler suits a room: it is slow, has strong low-speed control, and has room on top for a printed deck, cage and camera mast. Check the current price and that the ESC has a forward/reverse mode before buying.

Avoid cars with an all-in-one receiver and ESC board (the 1/18 Ascent-18 and Traxxas models with an ECM module): the ESP32 cannot reach the throttle signal without replacing electronics.

## Parts list

| Part | Price (USD) | Notes |
|---|---|---|
| Redcat Ascent LCG 1/10 RTR | $210 to $320 | Check whether battery and charger are included |
| 2S LiPo, 5000 mAh shorty, 96 x 47 x 25 mm | about $35 (estimate) | If the RTR has none |
| LiPo balance charger | about $40 (estimate) | If the RTR has none |
| ESP32 DevKitC (WROOM-32) | about $10 (estimate) | Car controller, code targets `esp32:esp32:esp32` |
| ESP32-CAM (AI Thinker, OV2640) with ESP32-CAM-MB USB board | about $8 to $15 (estimate) | Camera, code targets `esp32:esp32:esp32cam` |
| MPU-6050 gyro board (GY-521) | about $5 to $13 (estimate) | Heading between wall markers |
| 4 VL53L1X distance sensor boards | $14.95 each (Adafruit) or $22.95 each (Pololu) | Front, rear and both front corners. The corner ones cover the spot beside the nose that neither the camera nor the front sensor sees. The board must have an XSHUT pin; the printed mounts fit the Adafruit hole spacing |
| A3144 hall sensor + 4 small magnets | about $6 (estimate) | Wheel encoder on the rear driveshaft |
| 5 V buck converter, 3 A | about $10 (estimate) | Powers both ESP32 boards from the LiPo |
| Inline fuse holder with 3 A fuse, small switch | about $6 (estimate) | In the buck converter's battery lead. The car's own switch does not turn this branch off |
| 2S LiPo low-voltage alarm | about $5 (estimate) | The speed controller protects the battery from the motor only; the electronics keep draining it |
| 10 kohm resistor, 470 uF 10 V capacitor | about $2 (estimate) | Encoder pull-up; steadies the camera's 5 V |
| M3 x 10 and M3 x 12 screws and nuts, 8 M2.5 x 6 screws | about $8 (estimate) | Mast, cage, ESP32 case, sensor boards |
| Servo Y-lead, jumper wires, heat shrink | about $10 (estimate) | |
| PLA for the printed parts | about $5 | Print files in `cad/` |
| 4 printed ArUco markers (DICT_4X4_50, ids 0 to 3) | paper | 15 cm squares on the walls |

Total is about $420 to $555 with the car, before tax and shipping. The laptop, a 256 mm printer and a balance charger if the car has none are extra.

## Wiring

Remove the car's receiver. Everything it did now goes through the ESP32.

| From | To | Why |
|---|---|---|
| ESC lead signal (white or yellow) | ESP32 GPIO 19 | Throttle pulses |
| Servo lead signal | ESP32 GPIO 18 | Steering pulses |
| ESC lead red (BEC +7.4 V) | Servo lead red only | The receiver used to pass BEC power to the servo. Never connect it to the ESP32 |
| ESC black, servo black | ESP32 GND | Common ground |
| LiPo balance or main lead through the 3 A fuse, switch and 5 V buck | ESP32 5V pin and GND | ESP32 power. Set the buck to 5.0 V with a meter before connecting anything |
| A3144 VCC / GND | 5 V / GND | Hall sensor needs 4.5 V or more |
| A3144 OUT | ESP32 GPIO 27 | Open collector. Add 10 kohm from GPIO 27 to 3V3 (never to 5 V): the built-in pull-up is weak next to a motor |
| All VL53L1X VIN / GND | ESP32 3V3 / GND | |
| All VL53L1X SDA / SCL | ESP32 GPIO 21 / GPIO 22 | I2C |
| Front VL53L1X XSHUT | ESP32 GPIO 25 | Lets the ESP32 wake the sensors one at a time and give each its own address |
| Rear VL53L1X XSHUT | ESP32 GPIO 26 | |
| Front left corner VL53L1X XSHUT | ESP32 GPIO 32 | |
| Front right corner VL53L1X XSHUT | ESP32 GPIO 33 | Swapping XSHUT wires swaps sensors, so check them (first drive, step 3) |
| MPU-6050 VCC / GND | ESP32 3V3 / GND | Mount it flat, chip side up, on the deck |
| MPU-6050 SDA / SCL | ESP32 GPIO 21 / GPIO 22 | Shares the I2C wires with the range sensors (addresses 0x68, 0x2A to 0x2D) |
| ESP32-CAM 5V / GND | Buck converter 5 V / GND | The camera board draws up to about 300 mA while sending; put the 470 uF capacitor across these two pins. Nothing else connects to it |

Glue the 4 magnets around the rear driveshaft (spaced evenly) and mount the hall sensor 2 to 3 mm away, as in the CAD. Then drive 2 m in a straight line, divide the tick count by 2, and put the result in `ticks_per_metre` in `laptop/room.json`.

## Printed parts and CAD

![Side view](../cad/car-assembly-side.png)

![Top view](../cad/car-assembly-top.png)

`cad/car-assembly.step` holds the whole car: 155 parts, 474 x 248 x 299 mm. The deck and roll cage are edited in the [3D Builds model](https://claude.ai/artifact/24GhLFCSWE7193u6BpEoeK). `cad/car-assembly.sc` (SolidCraft) still has the first deck and cage, so do not print those two from it. The wheelbase (313 mm), wheels (118 x 47 mm) and width follow the Ascent LCG's published size. **The stock chassis, axles, links, shocks, body posts and bumper tubes are drawn from photos and those few dimensions, so their exact positions are guesses until the real car is measured.**

| Print file | What it is | How it attaches |
|---|---|---|
| `print-HallBracket.stl` | Holder for the hall sensor | 2 M3 screws into the frame rail, sensor taped 2 to 3 mm from the magnets |
| `print-FrontSensorMount.stl` | Clamp for the front sensor and, above it, the two corner sensors facing 50 degrees out. Turned 5 degrees up so the beams miss the floor | Snaps on the 12 mm front bumper tube between the bumper plates, zip tie around it; each board on 2 M2.5 screws, wide side level |
| `print-RearSensorMount.stl` | The same clamp for the rear sensor only | The same, on the rear bumper tube |
| `print-CameraMast.stl` | ESP32-CAM mast, lens 266 mm up and level | 4 M3 screws and nuts; the board slides into the grooves from the top |
| `print-ESP32Case.stl`, `print-ESP32CaseLid.stl` | Box for the ESP32 DevKitC, pins up | 2 M3 screws and nuts through the floor |
| `print-Deck.stl` | 250 x 120 x 4 mm plate | 24 mm slots over the 4 body posts, body clips on top. The battery strap (up to 12 mm wide) goes through the 14 x 5 mm slots beside the battery |
| `print-RollCage.stl` | One piece, 246 x 118 x 169 mm, about 175 g of PLA with 4 walls and 40% infill | 6 M3 screws from under the deck into the feet. The file is already roof down; add supports under the two side bars |

All of them fit a 256 mm bed (Bambu A1). Print in the order of the table and stop to check the fit after each one. **Measure these on the car before printing the deck and the clamps:**

- Body posts: the slots accept x 98 to 122 mm from the car's centre and y 27.5 mm to each side.
- Bumper tube diameter: the clamp has a 12.2 mm bore.
- Front tires at full steering: in the CAD they clear everything at 30 degrees, and miss the deck by 3.6 mm with the wheel pushed up 15 mm. If the real tire touches the deck, put spacers under it.

The iPhone cradle files in `cad/` are from the earlier phone design and are no longer used.

## Software setup (Windows)

```powershell
python -m venv .venv
.venv\Scripts\python -m pip install "opencv-python>=4.8,<5" numpy aiohttp cryptography pytest ziglang
.venv\Scripts\python -m pip install ultralytics   # person detection; the server refuses to drive without it
arduino-cli lib install VL53L1X
```

1. Copy `controller/secrets.example.h` to `controller/secrets.h` and fill in Wi-Fi name, password and a long random `PILOT_KEY`. Do the same for `camera/secrets.example.h` with a different random `CAMERA_KEY`.
2. Flash the car: `arduino-cli compile --fqbn esp32:esp32:esp32 controller` then `arduino-cli upload -p COM5 --fqbn esp32:esp32:esp32 controller` (your COM port). Keep the car still for the first second after power-on while the gyro measures its offset.
3. Flash the camera on its ESP32-CAM-MB board: `arduino-cli compile --fqbn esp32:esp32:esp32cam camera` then `arduino-cli upload -p COM6 --fqbn esp32:esp32:esp32cam camera`. Its serial output prints its address.
4. Give both boards fixed addresses in the router, or read them from the router's client list.
5. Measure the room and edit `laptop/room.json`: room size, furniture boxes, marker positions, named places.
6. Print markers 0 to 3 (`cv2.aruco.generateImageMarker` with DICT_4X4_50) at 15 cm and tape them at 25 cm height where `room.json` says.
7. Start the laptop side and open the printed dashboard link:

```powershell
.venv\Scripts\python laptop\server.py --camera 192.168.1.51 --camera-key "your CAMERA_KEY" --car 192.168.1.50 --key "your PILOT_KEY"
```

Accept the certificate warning once. Put the car on a named place, pointing the way `room.json` says (the third number, in degrees), and press that place under "Car is at". Then:

- "Go to" drives to a place.
- "Take a photo at, then come Home" runs the inspection mission. The photo and `report.json` (steps, times, outcome) are saved in `laptop/runs/missions/`.
- Space bar or the red button stops the car.

The car stops and waits for a new command when: the path stays blocked for 15 s, its position becomes too uncertain, the camera or the car stops answering, a range sensor fails, the wheels do not turn, it goes faster than `max_speed`, or its ESP32 restarts. It never starts again on its own.

Disable laptop sleep while driving. Laptop, ESP32-CAM and car ESP32 must be on the same Wi-Fi.

## First drive checklist

1. Wheels off the ground. Run the server without `--car` and check the dashboard shows the camera, sees markers, and boxes a person standing 1.5, 2 and 3 m away. The camera is 27 cm up, so it sees legs and hips; if people are missed at 2 m, do not drive with people in the room.
2. Check `hfov_deg` in `room.json`: 55 degrees is typical for the stock OV2640 lens, wider lenses are sold too. Measure it if markers land in the wrong place.
3. Start with `--car`. Hold a hand 20 cm from each range sensor in turn: only that sensor's number on the dashboard may change. With nothing near, all four must read -1 on your floor.
4. Check `gyro_sign` (under `car`): turn the car left by hand; the dashboard heading should increase.
5. Calibrate `STEER_CENTER_US`, `STEER_SPAN_US` and the ESC limits at the top of `controller/controller.ino`. Positive steering must turn right and positive throttle must drive forward.
6. Set the ESC to its forward/reverse mode without a brake pause, if it has one. Switch the laptop's Wi-Fi off with the wheels turning: they must stop at once. Unplug a range sensor: the wheels must not turn that way.
7. On the floor, measure `ticks_per_metre` (2 m straight) and `min_turn_radius` (half the circle the rear axle's middle draws at full steering).
8. Measure the stopping distance from cruise speed. It must be under 20 cm, because the sensor stop starts at 30 cm. Lower `ESC_MAX_FWD_US` if it is longer.
9. `cruise_throttle` at 400, one short trip, hand near the space bar.

## Known limits

- The range sensors look ahead, back and 50 degrees to each side of the nose, each in a 27 degree cone 6 to 8 cm above the floor. The sides and rear corners are not covered. Thin chair legs there and table tops are only avoided if they are drawn in `room.json`.
- A person first seen closer than about 1.5 m is caught by the range sensors only.
- Commands and camera pictures cross the Wi-Fi with a shared key in plain text. Use a home network you control.

## How it was checked without hardware

- `controller/tests/receiver.cpp`: the ESP32 command decoder, including V2 throttle frames, replay protection and the 250 ms timeout.
- `tests/test_laptop.py`: 23 checks. They cover the command format, camera geometry, marker detection in a rendered image, the turning motion, the planner, late pictures, a lost position, the photo mission and its report, recovery after the laptop restarts or the car powers on late, and a server run against a fake camera and a fake car.
- Simulated drives in the same file: 12 round trips to B and Home past 3 people, 6 runs where someone steps in 45 cm ahead of the moving car, a goal that is walled off, and the whole Inspection Point, B, Home route in 25 rooms with 3 people at random unknown spots. A larger run of 300 random rooms had no contact; the car arrived on 96% of the trips that had a way through and stopped safely on the rest. Without the corner sensors, 7 of 60 such rooms ended with the car touching a person. The simulated car has the real outline, turns 10% wider than configured, gets pictures 250 ms late and commands 150 ms late, and starts 18 cm from where it thinks it is.
- CAD: no printed part overlaps another part, and the front tires clear at 30 degrees of steering with the wheel pushed up 15 mm. At 20 mm the tire touches the deck.
- Roll cage: three simulated rollovers onto a roof corner with 150 N (a 3 kg car at 5 g), feet held rigid, PLA. The lowest safety factor is an estimated 2.2 for a typical print. A poorly bonded print would break at about 0.87 of that load, so this is an estimate until a printed cage is tested.

The simulator assumes a person is detected when 0.8 m or more of them is in the picture. How well YOLO does that on real camera pictures has not been tested. Nothing here has run on a real car.
