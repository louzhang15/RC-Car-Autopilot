#include "../Receiver.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using R = Receiver;

R::Event sendLine(R& r, const char* text, uint32_t now = 1) {
  R::Event result = R::None;
  do {
    auto event = r.feed(*text ? *text : '\n', now);
    if (event != R::None) result = event;
  } while (*text++);
  return result;
}

int main(int argc, char** argv) {
  R r;
  if (argc == 2 && !strcmp(argv[1], "--stdin")) {
    uint32_t now = 0;
    int c;
    while ((c = getchar()) != EOF) {
      auto event = r.feed(char(c), now);
      if (event != R::None) {
        printf("%s,%d,%d\n", R::label(event), r.steering(), r.throttle());
        fflush(stdout);
      }
      if (c == '\n') now += 20;
    }
    return 0;
  }

  assert(!r.armed() && r.steering() == 0);
  assert(sendLine(r, "V1,65534,200,1") == R::Locked);
  assert(sendLine(r, "ARM\r") == R::Armed);
  assert(sendLine(r, "V1,65535,-1000,1") == R::Hint && r.steering() == -1000);
  assert(sendLine(r, "V1,0,1000,1") == R::Hint && r.steering() == 1000);
  assert(sendLine(r, "V1,0,0,1") == R::Replay && !r.armed());
  assert(sendLine(r, "ARM") == R::Armed);
  assert(sendLine(r, "V1,65535,1,1") == R::Replay);
  assert(sendLine(r, "ARM") == R::Armed);
  assert(sendLine(r, "V1,32768,1,1") == R::Replay);
  assert(sendLine(r, "ARM") == R::Armed);
  assert(sendLine(r, "V1,3,1,0") == R::Lost);
  assert(sendLine(r, "V1,4,1,1") == R::Locked && !r.armed());
  assert(sendLine(r, "ARM") == R::Armed);
  assert(sendLine(r, "V1,4,1,1") == R::Replay);
  assert(sendLine(r, "ARM") == R::Armed);
  assert(sendLine(r, "STOP") == R::Stopped && !r.armed());
  assert(sendLine(r, "ARM", 100) == R::Armed);
  assert(sendLine(r, "V1,5,456,1", 300) == R::Hint);
  assert(r.tick(549) == R::None && r.steering() == 456);
  assert(r.tick(550) == R::Timeout && !r.armed() && r.steering() == 0);
  assert(sendLine(r, "ARM", UINT32_MAX - 99) == R::Armed);
  assert(r.tick(149) == R::None && r.tick(150) == R::Timeout);
  assert(sendLine(r, "ARM", 200) == R::Armed);
  assert(r.feed('V', 449) == R::None && r.feed('1', 450) == R::Timeout);
  assert(sendLine(r, "ARM", 451) == R::None && !r.armed());

  for (auto bad : {"", "ARM", "V1,-1,0,1", "V1,65536,0,1", "V1,1,-1001,1",
                   "V1,1,1001,1", "V1,1,1,2", "V1,1,1,01", "V1,1,1,1 ",
                   "V1,1,,1", "V1,1,-,1", "V1,1,0,", "V1,1,0", "V1,1,0,1\rx",
                   "V2,1,0,1", "V2,1,0,1001,1", "V2,1,0,-1001,1", "V2,1,0,,1",
                   "V1,1,0,5,1", "xxxxxxxxxxxxxxxxxxxxxxxxxxxxARM"}) {
    R fresh;
    assert(sendLine(fresh, "ARM") == R::Armed);
    assert(sendLine(fresh, "V1,0,55,1") == R::Hint);
    assert(sendLine(fresh, bad) == R::Invalid);
    assert(!fresh.armed() && fresh.steering() == 0);
  }
  R v;
  assert(sendLine(v, "ARM") == R::Armed);
  assert(sendLine(v, "V2,65535,-1000,-1000,1") == R::Hint &&
         v.steering() == -1000 && v.throttle() == -1000);
  assert(sendLine(v, "V2,0,20,350,1") == R::Hint && v.throttle() == 350);
  assert(sendLine(v, "V1,1,20,1") == R::Hint && v.throttle() == 0);
  assert(sendLine(v, "V2,2,20,350,1") == R::Hint);
  assert(v.tick(250) == R::None && v.tick(251) == R::Timeout && v.throttle() == 0 && v.steering() == 0);
  assert(sendLine(v, "ARM", 300) == R::Armed);
  assert(sendLine(v, "V2,3,0,400,0", 310) == R::Lost && v.throttle() == 0);
  assert(r.feed(0, 500) == R::Invalid);
  assert(sendLine(r, "ARM", 510) == R::None && !r.armed());
  puts("Receiver tests passed");
}
