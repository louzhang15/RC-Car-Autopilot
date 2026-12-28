// ESP32 car controller: laptop commands over Wi-Fi UDP (or USB serial on the bench)
// drive the steering servo and the motors. Receiver.h owns the
// 250 ms failsafe, guardMotors() keeps it working while loop() is blocked, and
// every stop path stops the motors. An MPU-6050 on the same I2C
// wires as the four range sensors gives the heading the laptop uses between wall markers.
// A spinning LiDAR (LDROBOT LD19 or STL-19P) on LIDAR_RX_PIN is passed on to the laptop untouched.
#include <Ticker.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <esp_task_wdt.h>
#include "Receiver.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.example.h"
#endif

// Pins for an ESP32 DevKitC (WROOM-32).
constexpr int SERVO_PIN = 18, ESC_PIN = 19, HALL_PIN = 27, SDA_PIN = 21, SCL_PIN = 22;
constexpr uint16_t UDP_PORT = 4210;

// The simple car: two N20 gear motors on a DRV8833. Wire AIN1 and BIN1 to MOTOR_FWD_PIN, AIN2 and BIN2 to
// MOTOR_REV_PIN, and swap one motor's two wires if it turns the wrong way. One motor's encoder
// channel A goes to HALL_PIN. Set false for a car with a hobby speed controller on ESC_PIN.
constexpr bool DRV8833 = true;
constexpr int MOTOR_FWD_PIN = 19, MOTOR_REV_PIN = 23;
constexpr int MOTOR_MAX_PERCENT = 100;                       // caps speed; full is about 0.8 m/s with 100:1 motors on 6 V
constexpr uint32_t TICK_GAP_US = DRV8833 ? 100 : 3000;       // shorter gaps are motor noise: encoder ticks are 280 us apart at 0.8 m/s, hall ticks over 20 ms

// LiDAR Tx to this pin, its 5 V from its own regulator, its PWM pin as docs/lidar.md says. 0 bytes arrive if none is fitted.
constexpr int LIDAR_RX_PIN = 16;
constexpr uint16_t LIDAR_UDP_PORT = 4211;                    // lidar.PORT on the laptop

// Calibration: measure on the real car with the wheels off the ground.
constexpr int STEER_CENTER_US = 1500, STEER_SPAN_US = 400;  // +-400 us = full lock
constexpr int ESC_NEUTRAL_US = 1500;
constexpr int ESC_MAX_FWD_US = 120, ESC_MAX_REV_US = 120;    // caps speed near walking pace
constexpr uint32_t TOF_STALE_MS = 200;                       // no reading for this long counts as a broken sensor
constexpr uint8_t MPU_ADDR = 0x68;
constexpr float GYRO_LSB_PER_DPS = 65.5f;                    // +-500 dps range

Receiver receiver;
volatile uint32_t frameAt = 0;  // millis() of the last frame the car obeyed
Ticker motorGuard;
WiFiUDP udp;
struct Range {
  int xshutPin;
  uint8_t address;
  int stopMm;   // driving in `direction` is blocked while something is nearer; keep equal to "stop" in laptop/room.json
  int direction;
  VL53L1X chip;
  int mm = -2;  // -1: nothing near, -2: no working sensor
  uint32_t at = 0;
};
Range ranges[] = {{25, 0x2A, 300, 1}, {26, 0x2B, 300, -1}, {32, 0x2C, 150, 1}, {33, 0x2D, 150, 1}};  // front, rear, left, right
volatile uint32_t hallTicks = 0, hallMicros = 0;
bool mpuOk = false;
float gyroBias = 0, yawDeg = 0;
uint32_t gyroMicros = 0;
IPAddress pilotIp;
uint16_t pilotPort = 0;

void IRAM_ATTR onHall() {
  uint32_t now = micros();
  if (now - hallMicros < TICK_GAP_US) return;
  hallMicros = now;
  hallTicks = hallTicks + 1;
}

// All sensors power up at address 0x29, so they are released from reset one at a time and moved.
bool startRange(Range& r) {
  pinMode(r.xshutPin, INPUT);  // the sensor board pulls it up to its own supply
  delay(10);
  r.chip.setTimeout(50);
  if (!r.chip.init()) return false;
  r.chip.setAddress(r.address);
  r.chip.setDistanceMode(VL53L1X::Short);
  // Shorter than the period below, or every second reading is skipped (ST UM2510). The library leaves out ST's 1.075
  // clock correction, so its 33 ms are about 31 ms.
  r.chip.setMeasurementTimingBudget(25000);
  r.chip.setROISize(16, 6);  // full width, reduced height: the full cone would see the floor from 6 cm up
  r.chip.startContinuous(33);
  return true;
}

// True when r.mm changed.
bool updateRange(Range& r, uint32_t now) {
  int before = r.mm;
  if (r.at && r.chip.dataReady() && r.chip.last_status == 0) {
    int mm = r.chip.read(false);
    switch (r.chip.ranging_data.range_status) {
      case VL53L1X::RangeValid:
      case VL53L1X::RangeValidMinRangeClipped:  // very close
      case VL53L1X::RangeValidNoWrapCheckFail:
        r.mm = mm, r.at = now;
        break;
      case VL53L1X::SigmaFail:
      case VL53L1X::SignalFail:
      case VL53L1X::OutOfBoundsFail:
      case VL53L1X::WrapTargetFail:
        r.mm = -1, r.at = now;  // no usable echo: nothing near
        break;
      default:
        break;  // hardware error: let the reading go stale
    }
  }
  if (now - r.at > TOF_STALE_MS) r.mm = -2;
  return r.mm != before;
}

bool blocked(int gas) {
  for (const Range& r : ranges)
    if (gas * r.direction > 0 && (r.mm == -2 || (r.mm >= 0 && r.mm < r.stopMm))) return true;
  return false;
}

bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t count) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  return Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU_ADDR, count) == count;
}

// Also false after a dip in the chip's supply: it then sleeps with its settings cleared and answers 0 for every rate.
bool gyroZ(float& raw) {
  if (!mpuRead(0x1B, 1) || Wire.read() != 0x08 || !mpuRead(0x47, 2)) return false;  // GYRO_CONFIG, GYRO_ZOUT_H
  int high = Wire.read();
  raw = int16_t(high << 8 | Wire.read());
  return true;
}

// Car must stand still for a second while the bias is measured. If the rate varies by 2 dps the car was moved and the
// measurement starts again, up to 10 times; after that the car reports no heading instead of one that keeps turning.
void startGyro() {
  for (int attempt = 0; attempt < 10 && !mpuOk; attempt++) {
    if (!mpuWrite(0x6B, 0x00) || !mpuWrite(0x1A, 0x03) || !mpuWrite(0x1B, 0x08)) return;  // wake, 44 Hz filter, +-500 dps
    delay(100);
    float sum = 0, low = 40000, high = -40000, raw;
    int n = 0;
    for (int i = 0; i < 400; i++, delay(2))
      if (gyroZ(raw)) sum += raw, n++, low = min(low, raw), high = max(high, raw);
    mpuOk = n > 300 && high - low < 2 * GYRO_LSB_PER_DPS;
    gyroBias = n ? sum / n : 0;
  }
  gyroMicros = micros();
}

void updateYaw() {
  float raw;
  uint32_t now = micros();
  if (!mpuOk || now - gyroMicros < 5000) return;
  if (!gyroZ(raw)) {
    if (now - gyroMicros > 200000) mpuOk = false;  // report no heading instead of a frozen one
    return;
  }
  float rate = (raw - gyroBias) / GYRO_LSB_PER_DPS;
  if (receiver.throttle() == 0 && fabsf(rate) < 0.5f)
    gyroBias += 0.002f * (raw - gyroBias);  // parked: follow the slow zero drift instead of turning the map
  else
    yawDeg += rate * (now - gyroMicros) * 1e-6f;  // counter-clockwise positive, chip face up
  gyroMicros = now;
}

void writeUs(int pin, int us) { ledcWrite(pin, uint32_t(us) * 65535 / 20000); }

void setMotors(int gas) {
  if (!DRV8833) {
    writeUs(ESC_PIN, ESC_NEUTRAL_US + gas * (gas > 0 ? ESC_MAX_FWD_US : ESC_MAX_REV_US) / 1000);
    return;
  }
  // Both inputs high is the DRV8833's brake, so a stop holds the car instead of letting it roll on. Driving pulses one
  // input low and keeps the other high (slow decay): with the other low an N20 has almost no torque below half throttle.
  uint32_t duty = uint32_t(abs(gas)) * 1023 * MOTOR_MAX_PERCENT / 100000;
  ledcWrite(MOTOR_FWD_PIN, gas < 0 ? 1023 - duty : 1023);
  ledcWrite(MOTOR_REV_PIN, gas > 0 ? 1023 - duty : 1023);
}

void drive() {
  int steer = receiver.steering(), gas = receiver.throttle();
  writeUs(SERVO_PIN, STEER_CENTER_US + steer * STEER_SPAN_US / 1000);
  setMotors(blocked(gas) ? 0 : gas);
}

// Runs in the timer task on the other core, so the 250 ms stop also works while loop() is blocked.
void guardMotors() {
  uint32_t last = frameAt;
  if (millis() - last >= Receiver::timeoutMs) setMotors(0);
}

// A crash or the watchdog restarts only the CPU (esp_restart in esp_system.h): without this the PWM hardware drives the
// motors on through the crash report and the reboot, until setup() runs again.
void stopOnCrash(arduino_panic_info_t*, void*) {
  for (int pin : {MOTOR_FWD_PIN, MOTOR_REV_PIN}) {
    gpio_set_level(gpio_num_t(pin), DRV8833);  // both high is the brake; no pulses is neutral for a speed controller
    gpio_set_direction(gpio_num_t(pin), GPIO_MODE_OUTPUT);  // takes the pin away from the PWM hardware
  }
}

// Sends the LiDAR's bytes to the laptop five packets (235 bytes) at a time; the laptop checks each packet's checksum.
void relayLidar() {
  static uint8_t chunk[235];
  static size_t held = 0;
  while (Serial2.available() && held < sizeof chunk) chunk[held++] = Serial2.read();
  if (held < sizeof chunk) return;
  held = 0;
  if (!pilotPort) return;  // no laptop yet: drop
  udp.beginPacket(pilotIp, LIDAR_UDP_PORT);
  udp.write(chunk, sizeof chunk);
  udp.endPacket();
}

void report(Receiver::Event event, bool overUdp) {
  if (event == Receiver::None) return;
  char line[96], yaw[12] = "-";
  if (mpuOk) snprintf(yaw, sizeof yaw, "%ld", lroundf(yawDeg * 100));  // centidegrees
  // Throttle sign tells the laptop which way the hall ticks moved.
  snprintf(line, sizeof line, "T,%s,%d,%d,%lu,%d,%d,%d,%d,%s", Receiver::label(event), receiver.steering(),
           receiver.throttle(), (unsigned long)hallTicks, ranges[0].mm, ranges[1].mm, ranges[2].mm, ranges[3].mm, yaw);
  if (overUdp && pilotPort) {
    udp.beginPacket(pilotIp, pilotPort);
    udp.write((const uint8_t*)line, strlen(line));
    udp.endPacket();
  } else if (Serial.availableForWrite() >= 96) {
    Serial.println(line);  // drop under backpressure instead of blocking the failsafe
  }
}

// shortcut: plain shared key on the LAN, sniffable by anyone on the same Wi-Fi; use per-packet HMAC if the network is shared.
bool authorized(const char* packet, size_t len, size_t& bodyStart) {
  size_t keyLen = strlen(PILOT_KEY);
  if (len <= keyLen || packet[keyLen] != ' ') return false;
  uint8_t diff = 0;
  for (size_t i = 0; i < keyLen; i++) diff |= packet[i] ^ PILOT_KEY[i];
  bodyStart = keyLen + 1;
  return diff == 0;
}

void feedLine(const char* text, size_t len, uint32_t now, bool overUdp) {
  Receiver::Event event = Receiver::None;
  for (size_t i = 0; i < len; i++) {
    Receiver::Event e = receiver.feed(text[i], now);
    if (e != Receiver::None) event = e;
  }
  if (event == Receiver::Hint) frameAt = now;
  drive();
  report(event, overUdp);
}

void setup() {
  Serial.begin(115200);
  ledcAttach(SERVO_PIN, 50, 16);
  if (DRV8833) {
    ledcAttach(MOTOR_FWD_PIN, 20000, 10);
    ledcAttach(MOTOR_REV_PIN, 20000, 10);
  } else {
    ledcAttach(ESC_PIN, 50, 16);
  }
  drive();  // neutral first so the ESC arms safely
  motorGuard.attach_ms(20, guardMotors);
  set_arduino_panic_handler(stopOnCrash, nullptr);
  Serial2.setRxBufferSize(8192);  // 0.4 s of LiDAR bytes (about 20 kB a second), in case Wi-Fi stalls the loop
  Serial2.begin(230400, SERIAL_8N1, LIDAR_RX_PIN, -1);
  for (Range& r : ranges) {  // hold every range sensor in reset
    pinMode(r.xshutPin, OUTPUT);
    digitalWrite(r.xshutPin, LOW);
  }
  pinMode(HALL_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL_PIN), onHall, FALLING);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Wire.setTimeOut(10);  // a loose sensor wire must not hold up the 250 ms failsafe
  for (Range& r : ranges)
    if (startRange(r)) r.at = millis();
  startGyro();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // modem sleep adds 100+ ms of jitter
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  udp.begin(UDP_PORT);

  // If the loop ever hangs, restart. guardMotors() has stopped the motors by then.
  esp_task_wdt_config_t watchdog = {.timeout_ms = 500, .idle_core_mask = 0, .trigger_panic = true};
  esp_task_wdt_reconfigure(&watchdog);
  enableLoopWDT();
}

char serialLine[32];
size_t serialLength = 0;

void loop() {
  updateYaw();
  relayLidar();
  uint32_t now = millis();
  Receiver::Event timer = receiver.tick(now);
  if (timer != Receiver::None) {
    drive();
    report(timer, pilotPort != 0);
  }

  bool changed = false;
  for (Range& r : ranges) changed |= updateRange(r, now);
  if (changed) drive();

  // One UDP packet is one command line, prefixed with "<PILOT_KEY> ".
  int size = udp.parsePacket();
  static uint32_t heardAt = 0;
  if (size > 0) heardAt = now;
  if (now - heardAt > 1000) {  // 6 empty packets fill the socket's queue and parsePacket() never sees them: open a new one
    heardAt = now;
    udp.begin(UDP_PORT);
  }
  if (size > 0) {
    char packet[96];
    int len = udp.read(packet, sizeof packet - 1);
    udp.clear();  // the unread rest of a longer packet would make parsePacket() return 0 for ever
    size_t body;
    if (size < int(sizeof packet) - 1 && len == size && authorized(packet, len, body)) {
      pilotIp = udp.remoteIP();
      pilotPort = udp.remotePort();
      packet[len++] = '\n';
      feedLine(packet + body, len - body, now, true);
    }
  }

  // Bench input: whole serial lines only, so a half-typed line never mixes with UDP bytes.
  while (Serial.available()) {
    int c = Serial.read();
    if (c < 0) break;
    if (serialLength < sizeof serialLine) serialLine[serialLength++] = char(c);
    if (c == '\n' || serialLength == sizeof serialLine) {
      feedLine(serialLine, serialLength, millis(), false);
      serialLength = 0;
    }
  }
}
