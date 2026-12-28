# ESP32 car controller

The sketch takes steering and throttle commands from the laptop over Wi-Fi UDP (port 4210), or from USB serial on the bench, and drives the steering servo (GPIO 18) and the motors. With `DRV8833 = true` (the simple car) GPIO 19 and GPIO 23 feed the motor driver's forward and reverse inputs with 20 kHz PWM; with `false` GPIO 19 sends 50 Hz pulses to a speed controller. Bytes from a LiDAR on GPIO 16 (230400 baud) go to the laptop's UDP port 4211 unchanged. Wiring for the simple car is in [simple-car-setup.md](../docs/simple-car-setup.md), and for the larger crawler in [the build guide](../docs/build-guide.md).

Copy `secrets.example.h` to `secrets.h` (git-ignored) and fill it in, then compile:

```sh
arduino-cli lib install VL53L1X
arduino-cli compile --fqbn esp32:esp32:esp32 controller
```

Without `secrets.h` the sketch still compiles with the example values, which will not join any network.

## Host test of the decoder

`Receiver.h` holds all command parsing and the failsafe. It builds on the desktop with any C++14 compiler; on Windows `pip install ziglang` provides one:

```sh
python -m ziglang c++ -std=c++14 -Wall -Wextra controller/tests/receiver.cpp -o build/receiver-test.exe
build/receiver-test.exe
printf 'ARM\nV2,10,-375,300,1\nSTOP\n' | build/receiver-test.exe --stdin
```

The last command prints `ARMED,0,0`, `HINT,-375,300` and `STOP,0,0`. The stdin mode advances its clock 20 ms per line.

## Command contract

- Each UDP packet is `<PILOT_KEY> <line>`. Packets with the wrong key are ignored. Serial lines have no key.
- Send `ARM` once while stopped, then a frame at least every 250 ms (the laptop sends 20 per second).
- `V2,sequence,steer,throttle,valid`: steer and throttle each run from -1000 to 1000 (steer positive is right, throttle positive is forward). `V1,sequence,steer,valid` from the bench tracker still works with throttle 0.
- Sequence runs 0 to 65535 and wraps; each frame must be newer than the last (forward step below 32768).
- `STOP`, a lost-lock frame (valid 0), a malformed line, an old or repeated sequence, or 250 ms without a frame all latch neutral steering and throttle. Resume needs a fresh `ARM` and a newer frame.
- Forward throttle is cut while the front VL53L1X reads under 300 mm or a front corner one reads under 150 mm, and reverse while the rear one reads under 300 mm. A sensor that gives no reading for 200 ms blocks its direction too.
- A timer on the other core stops the motors 250 ms after the last obeyed frame even if the main loop hangs. After 500 ms the watchdog restarts the board. A crash stops the motors at once: the restart itself does not, because the PWM hardware runs on through it.
- Every event is answered with `T,EVENT,steer,throttle,hall_ticks,front,rear,left,right,yaw` to the sender. Ranges are in millimetres: `-1` when nothing is near and `-2` when that sensor is not working. `yaw` is the MPU-6050 heading in hundredths of a degree, counter-clockwise positive, or `-` when no gyro answers, it stops answering for 200 ms, or the car never stood still at power-on.

The shared key is sent in plain text, so anyone on the same Wi-Fi who captures a packet can drive the car. Use a home network you control.
