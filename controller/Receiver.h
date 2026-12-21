#pragma once

#include <stdint.h>
#include <string.h>

// Line decoder shared by the ESP32 firmware and the host tests. No I/O here.
// V1,seq,steer,valid keeps throttle at 0. V2,seq,steer,throttle,valid adds it.
class Receiver {
 public:
  enum Event { None, Armed, Hint, Stopped, Timeout, Invalid, Lost, Replay, Locked };
  static constexpr uint32_t timeoutMs = 250;

  static const char* label(Event event) {
    static const char* names[] = {"", "ARMED", "HINT", "STOP", "TIMEOUT",
                                  "INVALID", "LOST", "REPLAY", "LOCKED"};
    return names[event];
  }

  bool armed() const { return armed_; }
  int steering() const { return steering_; }
  int throttle() const { return throttle_; }

  Event tick(uint32_t now) {
    if (armed_ && uint32_t(now - last_) >= timeoutMs) {
      if (length_) discard_ = true;
      return stop(Timeout);
    }
    return None;
  }

  Event feed(char c, uint32_t now) {
    Event timer = tick(now);
    if (discard_) {
      if (c == '\n') resetLine();
      return timer;
    }
    if (c == '\n') {
      line_[length_] = 0;
      resetLine();
      return parse(now);
    }
    if (!cr_ && c == '\r') {
      cr_ = true;
    } else if (cr_ || c < ' ' || c > '~' || length_ >= sizeof(line_) - 1) {
      discard_ = true;
      return stop(Invalid);
    } else {
      line_[length_++] = c;
    }
    return timer;
  }

 private:
  bool armed_ = false, seen_ = false, discard_ = false, cr_ = false;
  uint32_t last_ = 0;
  uint16_t sequence_ = 0;
  int steering_ = 0, throttle_ = 0;
  char line_[24] = {};
  unsigned length_ = 0;

  void resetLine() {
    length_ = 0;
    discard_ = cr_ = false;
  }

  Event stop(Event reason) {
    steering_ = throttle_ = 0;
    armed_ = false;
    return reason;
  }

  static bool number(const char*& p, unsigned limit, unsigned& out) {
    if (*p < '0' || *p > '9') return false;
    uint32_t value = 0;
    do {
      value = value * 10 + (*p++ - '0');
      if (value > limit) return false;
    } while (*p >= '0' && *p <= '9');
    out = unsigned(value);
    return true;
  }

  // Reads -1000..1000 followed by a comma.
  static bool signedValue(const char*& p, int& out) {
    bool negative = *p == '-';
    if (negative) ++p;
    unsigned magnitude;
    if (!number(p, 1000, magnitude) || *p++ != ',') return false;
    out = negative ? -int(magnitude) : int(magnitude);
    return true;
  }

  Event parse(uint32_t now) {
    if (!strcmp(line_, "STOP")) return stop(Stopped);
    if (!strcmp(line_, "ARM")) {
      if (armed_) return stop(Invalid);
      last_ = now;
      armed_ = true;
      return Armed;
    }
    bool v2 = !strncmp(line_, "V2,", 3);
    if (!v2 && strncmp(line_, "V1,", 3)) return stop(Invalid);
    const char* p = line_ + 3;
    unsigned seq;
    int steer, gas = 0;
    if (!number(p, 65535, seq) || *p++ != ',' || !signedValue(p, steer) ||
        (v2 && !signedValue(p, gas)) || (*p != '0' && *p != '1') || p[1])
      return stop(Invalid);
    // Retain the high-water mark across STOP and ARM, including observed
    // locked frames. Compare modulo 2^16 and reject the ambiguous half-turn.
    uint16_t delta = uint16_t(seq - sequence_);
    if (seen_ && (!delta || delta >= 32768)) return stop(Replay);
    sequence_ = uint16_t(seq);
    seen_ = true;
    if (*p == '0') return stop(Lost);
    if (!armed_) return Locked;
    steering_ = steer;
    throttle_ = gas;
    last_ = now;
    return Hint;
  }
};
