# Set up the simple car (Windows)

For the 229 x 118 mm car with a DRV8833 motor driver. The [build guide](build-guide.md) describes the earlier, larger crawler. **Everything here has run only in simulation and in the compiler. No real car, LiDAR or iPhone has been connected yet.** Steps 1 and 2 need no hardware.

## 1. Install

Python 3.11, from the project folder:

```powershell
py -3.11 -m venv .venv
.venv\Scripts\python -m pip install "opencv-python>=4.8,<5" numpy aiohttp cryptography pytest ziglang
.venv\Scripts\python -m pip install ultralytics   # person detection; a real car will not drive without it
.venv\Scripts\python -m pip install aiortc        # only for the iPhone
arduino-cli core install esp32:esp32
arduino-cli lib install VL53L1X
```

On Python 3.10 install the iPhone part with `pip install aiortc "cryptography<49"`. With cryptography 51 the video never starts there.

## 2. Try it without hardware

```powershell
.venv\Scripts\python laptop\server.py
```

Open the printed address, accept the certificate warning once, and press **B** next to "Go to". The first line of the status box says SIMULATED. Orange squares are LiDAR hits that are not on the map, red circles are people the camera found. Space bar stops the car.

Run the tests (about 6 minutes in one go):

```powershell
mkdir build -Force
.venv\Scripts\python -m ziglang c++ -std=c++14 -Wall -Wextra controller/tests/receiver.cpp -o build/receiver-test.exe
build\receiver-test.exe
.venv\Scripts\python -m pytest tests/test_laptop.py tests/test_lidar.py
```

## 3. Wire the car

Battery disconnected. Check each supply with a meter before you connect a board to it.

| From | To |
|---|---|
| DRV8833 AIN1 and BIN1 | ESP32 GPIO 19 |
| DRV8833 AIN2 and BIN2 | ESP32 GPIO 23 |
| DRV8833 SLP (also called nSLEEP or EEP) | ESP32 3V3. Pololu's board does this itself; Adafruit's stays asleep without it |
| DRV8833 VM (VIN, Vmotor) | Battery plus, 2.7 to 10.8 V. Use 5 or 6 NiMH cells or a 2S lithium pack. Four new alkaline AA cells have 0.6 to 1.2 ohm together and lose 1.9 to 3.8 V when two 1.6 A motors stall. Over 6 V, lower `MOTOR_MAX_PERCENT` in `controller.ino` (2S: 70) |
| ESP32 5V pin, ESP32-CAM 5V, servo plus | A 5 V regulator of at least 2 A with 470 uF across its output. Not the LiDAR's 1 A regulator, and not the ESP32's 3V3 pin |
| Motor A and motor B | AOUT1/AOUT2 and BOUT1/BOUT2. Each output carries 1.5 A and switches off for a moment above 2 A, so two motors on one output must stall below 1 A each |
| One motor's encoder: channel A, plus, minus | GPIO 27, 3V3, GND |
| Steering servo signal | GPIO 18. Its power comes from a 5 V supply, not from the ESP32 |
| 4 range sensors and the MPU-6050 | As in the [build guide](build-guide.md#wiring): SDA GPIO 21, SCL GPIO 22, XSHUT GPIO 25, 26, 32, 33 |
| D500 LiDAR Tx | GPIO 16. Power and the other pins: [lidar.md](lidar.md#wiring-the-d500--ld19) |
| All GND | Together |

All four range sensors are required. The ESP32 does not drive toward a sensor that gives no reading.

## 4. Flash the boards

1. Copy `controller/secrets.example.h` to `controller/secrets.h` and `camera/secrets.example.h` to `camera/secrets.h`. Fill in the Wi-Fi name, its password and a long random key in each. Git ignores both files: never commit them.
2. Find the port with `arduino-cli board list`, then (COM5 and COM6 are examples):

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 controller
arduino-cli upload -p COM5 --fqbn esp32:esp32:esp32 controller
arduino-cli compile --fqbn esp32:esp32:esp32cam camera
arduino-cli upload -p COM6 --fqbn esp32:esp32:esp32cam camera
```

3. Give both boards fixed addresses in the router.

## 5. Describe your room and car

Edit `laptop/room.json`: room size, furniture, wall markers, places, and the `car` sizes, which are typical values until you measure them. For LiDAR fill in the block you use, with its position from the car's centre in metres:

- `lidar` for the spinning sensor.
- `iphone` for the phone, with the lens height above the floor, `pitch_deg`, and `blind`: the distance to the nearest floor the phone's picture shows, plus 3 cm.

Print wall markers 0 to 3 at 15 cm (`cv2.aruco.generateImageMarker`, DICT_4X4_50) and tape them with their middle 25 cm above the floor, where `room.json` says. The car corrects its position with them.

## 6. Start with real hardware

Spinning LiDAR:

```powershell
.venv\Scripts\python laptop\server.py --camera 192.168.1.51 --camera-key "CAMERA_KEY" --car 192.168.1.50 --key "PILOT_KEY" --lidar ld19
```

Windows asks whether Python may use the network the first time: allow private networks, or no LiDAR data arrives (UDP port 4211).

iPhone Pro: in Record3D buy the Wi-Fi streaming pack, choose Settings > Live RGBD Video Streaming > Wi-Fi, stand the phone upright on the car with the back camera forward, and press the red button. Use the address the app shows:

```powershell
.venv\Scripts\python laptop\server.py --camera 192.168.1.51 --camera-key "CAMERA_KEY" --car 192.168.1.50 --key "PILOT_KEY" --lidar iphone --iphone 192.168.1.52
```

Leave out `--car` and `--key` to watch the iPhone's scans without driving. `--lidar none` drives on the map, camera and range sensors only.

**Before every drive:** put the car on a named place, pointing the way `room.json` says (the third number, in degrees), and press that place next to "Car is at". Without this the program assumes Home and drives on a wrong position. Clear the floor of shoes, cables and low boxes: what lies below the LiDAR's beam and beside the range sensors' view gets touched. Keep people out of the car's way: in the simulator a walking person was touched in 1 of 5 rooms. Leave at least 3 cm free on every side: in the simulator the car touched an unmapped chair leg that stood 1 cm beside it at the start.

## 7. First checks, wheels off the ground

1. **Link stop.** Drive, then switch the laptop's Wi-Fi off. The wheels must stop within about a quarter of a second. Do not go on until they do.
2. **Directions.** Positive throttle drives forward and positive steering turns right. If one motor turns the wrong way, swap its two wires. If both do, swap the wires on GPIO 19 and 23.
3. **Crash stop.** Add `if (millis() > 30000) while (1) {}` as the first line of `loop()`, flash, and drive past the 30 s mark. The wheels must stop within 0.3 s. Then remove the line and flash again.
4. **Range sensors.** Hold a hand 20 cm from each one: only that number changes. Repeat with black trousers at 30 cm. A sensor that then shows -1 does not see dark clothes, so keep people in dark clothes away from that side.
5. **Gyro.** Turn the car left by hand: the heading on the dashboard must increase. If it falls, change the sign of `gyro_sign` in `room.json`.
6. **LiDAR direction.** Put a box 1 m to the car's left. The orange squares must appear on the car's left on the dashboard. If they are elsewhere, correct `yaw` in the `lidar` block.
7. **iPhone tilt.** Point the car at empty floor. Orange squares there mean `pitch_deg` or `height` is wrong.
8. **LiDAR loss.** Unplug the sensor, or stop Record3D, while the wheels turn. The status must change to "stopped: LiDAR feed lost" within about a second.

Then, on the floor, measure `ticks_per_metre` (2 m straight), `min_turn_radius`, `min_throttle` (the lowest throttle, 0 to 1000, at which the car starts to roll) and the stopping distance from cruise speed (it must be under 20 cm). Set `cruise_throttle` to 400, and make one short trip with a hand near the space bar.

## If something does not work

| What you see | Likely cause |
|---|---|
| "stopped: LiDAR feed lost" with the D500 | The Windows firewall blocks UDP 4211, or Tx is not on GPIO 16 |
| "stopped: camera feed lost" | The camera is off or out of Wi-Fi range, or the laptop is too busy: person detection needs 0.03 s per picture, and over 1 s when other programs use every core. Close them |
| "iPhone LiDAR: TimeoutError" in the terminal | Wrong address, the red button is not pressed, another device is already watching the stream, or the Python 3.10 note in step 1 |
| "stopped: range sensor not answering" | A dashboard number of -2 shows which one. Check its wires, then switch the car off and on |
| "stopped: gyro not answering" | A loose MPU-6050 wire or a dip in its supply. Switch the car off and on, and keep it still for the first 10 seconds |
| "stopped: position lost" | The car was pushed or lifted, `gyro_sign` is wrong, or a wall marker is not where `room.json` says. Put the car on a named place and press that place next to "Car is at" |
| "something moves near, waiting" | Someone walks within 1.3 m of the car. It drives on when nothing has moved there for 0.6 s |
| The car stops now and then with "no reply from car" or "camera feed lost" | Weak Wi-Fi. Connect the laptop to the router by cable |
| "stopped: wheels not turning" | SLP is not at 3V3, or the encoder wire is not on GPIO 27, or `min_throttle` in `room.json` is too low |
