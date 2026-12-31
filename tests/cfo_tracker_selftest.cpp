/* CfoTracker (src/CfoTracker.h) against a model of a crystal pair: offset =
 * (true cap - cap) * gain tail codes, heard only inside a window, the tail
 * wrapping like the signed byte it is. Headless. */
#include "CfoTracker.h"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>

using devourer::CfoTracker;

static int failures = 0;
#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                              \
    }                                                                          \
  } while (0)

struct Pair {
  double gain = 6;     /* tail codes per crystal code */
  double best = 55;    /* the cap with no offset */
  double reach = 110;  /* heard while |offset| is below this */
  double fps = 400;    /* frames sent per second */
  int noise = 6;       /* +- on every tail */
  double lag = 1;      /* ticks a frame is under way: a write shows this late */
  int cap = 39;
  int writes = 0, moves = 0, lo = 999, hi = -1; /* the codes visited */
  int hits[128] = {};                           /* and how often each */
  int was = -1; /* the cap the frames of this tick were heard with */
  bool write_ok = true;
  SelectedChannel ch{100, 0, CHANNEL_WIDTH_5};
  unsigned rng = 1;
  double due = 0;

  double offset(int c) const { return (best - c) * gain; }
  double offset() const { return offset(cap); }
  bool heard() const { return std::abs(offset()) < reach; }
  void run(CfoTracker &t, int ticks) {
    while (ticks--) {
      const int at = lag && was >= 0 ? was : cap;
      was = cap;
      for (due += fps * CfoTracker::kTickMs / 1000.0; due >= 1; due -= 1)
        if (std::abs(offset(at)) < reach) {
          rng = rng * 1103515245u + 12345u;
          const int n = static_cast<int>((rng >> 16) % (2 * noise + 1)) - noise;
          t.add(static_cast<int8_t>(std::lround(offset(at)) + n));
        }
      const int nc = t.tick(cap, ch);
      if (nc < 0)
        continue;
      writes++;
      if (write_ok) {
        moves += nc != cap;
        cap = nc;
        hits[nc]++;
        lo = (std::min)(lo, nc);
        hi = (std::max)(hi, nc);
      }
      t.applied(write_ok);
    }
  }
};

static devourer::CfoTuning jgr3() { return devourer::kCfoJaguar3; }

int main() {
  /* From inside the window: there within a second, then still. */
  for (int from : {39, 45, 55, 66, 72}) {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = from;
    p.run(t, 10);
    CHECK(std::abs(p.offset()) <= 5);
    /* No step on frames from before the last one: never past the goal. */
    CHECK(from > p.best || p.hi <= p.best + 1);
    CHECK(from < p.best || p.lo == 999 || p.lo >= p.best - 1);
    const int moves = p.moves;
    p.run(t, 600);
    CHECK(p.moves == moves);
  }
  /* The gain a factor two off either way still converges. */
  for (double g : {3.0, 12.0}) {
    CfoTracker t(jgr3());
    Pair p;
    p.gain = g;
    p.run(t, 30);
    CHECK(std::abs(p.offset()) <= g);
  }
  /* The other polarity: one wrong step, then the right way. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.gain = -6;
    p.cap = 50;
    p.run(t, 30);
    CHECK(std::abs(p.cap - p.best) <= 1);
  }
  /* 10 MHz has twice the grid, so half the tail for the same crystal. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.ch.ChannelWidth = CHANNEL_WIDTH_10;
    p.gain = 3;
    p.cap = 40;
    p.noise = 1;
    p.run(t, 2); /* the first tick measures nothing */
    CHECK(p.cap >= 50 && p.cap <= 52); /* 45 / 4, not 45 / 8 or 45 / 2 */
  }
  /* An offset under the dead band is let be, one just over it is not; once at
   * work it goes on down to the lower edge, and no further. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.noise = 0;
    p.gain = 1;
    p.cap = 51; /* 4 */
    p.run(t, 50);
    CHECK(p.writes == 0);
    p.cap = 50; /* 5 */
    p.run(t, 50);
    CHECK(p.cap == 51);
  }
  /* A coarse crystal cannot get inside the band: it must not rock. */
  {
    CfoTracker t(devourer::CfoTuning{.cap_max = 0x3f});
    Pair p;
    p.gain = 14;
    p.best = 40.5;
    p.cap = 36;
    p.noise = 0;
    p.run(t, 40);
    const int moves = p.moves;
    p.run(t, 300);
    CHECK(p.moves - moves <= 1);
  }
  /* Deaf at the start: found by looking, on either side. */
  for (int from : {25, 30, 85, 90}) {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = from;
    CHECK(!p.heard());
    p.run(t, 45);
    CHECK(std::abs(p.cap - p.best) <= 1);
  }
  /* The 8812A at 10 MHz: 1.8 to 3.3 a code on the card measured, and half as
   * much again for another. From anywhere, a sender at the low end or the
   * high end of the crystal, it is there within four seconds, and then still;
   * where it hears nothing it has to look. */
  int deaf = 0;
  for (double g : {1.8, 2.6, 3.3, 5.0})
    for (double best : {0.4, 15.0, 15.4, 50.0})
      for (int from : {0, 13, 30, 45, 63}) {
        CfoTracker t(devourer::kCfo8812A);
        Pair p;
        p.ch.ChannelWidth = CHANNEL_WIDTH_10;
        p.gain = g;
        p.best = best;
        p.reach = 125;
        p.noise = 1;
        p.cap = from;
        if ((from - 36 - best) * g > p.reach)
          continue; /* out of reach of the search as well */
        deaf += !p.heard();
        p.run(t, 40);
        CHECK(std::abs(p.offset()) <= 5.3);
        const int moves = p.moves;
        p.run(t, 300);
        CHECK(p.moves - moves <= 1);
      }
  CHECK(deaf >= 8);
  /* Tuned elsewhere in the middle of a search: back where it was, not left at
   * the look, also where the write fails once. */
  for (const devourer::CfoTuning &tu : {jgr3(), devourer::kCfo8822B, devourer::kCfo8812A})
    for (bool fails : {false, true})
      for (ChannelWidth_t w : {CHANNEL_WIDTH_20, CHANNEL_WIDTH_10}) {
        CfoTracker t(tu);
        Pair p;
        p.fps = 0;
        p.ch.ChannelWidth = CHANNEL_WIDTH_10;
        for (int k = 0; k < 10 && p.cap == 39; k++)
          p.run(t, 1);
        CHECK(p.cap != 39);
        p.ch = SelectedChannel{36, 0, w};
        p.write_ok = !fails;
        p.run(t, 1);
        CHECK(!t.measured());
        CHECK(fails ? t.parting() == 39 : p.cap == 39);
        p.run(t, fails ? 3 : 0); /* and more than once */
        CHECK(fails ? t.parting() == 39 : p.cap == 39);
        p.write_ok = true;
        for (int k = 0; k < 10 && p.cap != 39; k++)
          p.run(t, 1);
        CHECK(p.cap == 39);
        const int n = p.writes;
        p.run(t, w == CHANNEL_WIDTH_20 ? 100 : 0);
        CHECK(p.writes == n && p.cap == 39); /* and then it is quiet */
      }
  /* Deaf, but five frames of the time before make a measurement. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = 25;
    p.run(t, 1); /* the first tick throws away what is there */
    for (int i = 0; i < 8; i++)
      t.add(1);
    p.run(t, 70); /* a wait of 3 s, not of the 10 of a lock */
    CHECK(std::abs(p.cap - p.best) <= 1);
  }
  /* The same before the first tick costs nothing. */
  {
    CfoTracker t(jgr3());
    Pair p;
    for (int i = 0; i < 8; i++)
      t.add(-120);
    p.run(t, 8);
    CHECK(p.lo > 39);
    CHECK(std::abs(p.cap - p.best) <= 2);
  }
  /* No sender: a round, home, and ever longer rests. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.fps = 0;
    p.run(t, 60);
    CHECK(p.cap == 39);
    CHECK(p.writes == 7);
    CHECK(p.lo == 3 && p.hi == 75);
    CHECK(t.parting() == -1);
    const int first = p.writes;
    p.run(t, 6000); /* 10 minutes */
    CHECK(p.writes - first <= 14 * 7);
    CHECK(p.writes - first >= 10 * 7);
    /* and it is heard when it comes back */
    p.fps = 400;
    p.run(t, 700);
    CHECK(std::abs(p.cap - p.best) <= 1);
  }
  /* Resting after rounds without a sender, a change of channel looks at once. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = 25;
    p.fps = 0;
    p.run(t, 3000);
    CHECK(p.cap == 25);
    p.ch.Channel = 149;
    p.fps = 400;
    p.run(t, 45);
    CHECK(std::abs(p.cap - p.best) <= 1);
  }
  /* Frames from the channel before do not move the code on the new one. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.run(t, 30);
    const int moves = p.moves;
    p.ch.Channel = 149;
    for (int i = 0; i < 80; i++)
      t.add(-100);
    p.run(t, 30);
    CHECK(p.moves == moves);
  }
  /* A sender that stops for eight seconds moves nothing; for longer, the code
   * comes back to the last good one, and is left there by a stop midway. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.run(t, 30);
    const int good = p.cap, writes = p.writes;
    CHECK(t.parting() == -1);
    p.fps = 0;
    p.run(t, 80);
    CHECK(p.writes == writes);
    p.run(t, 30);
    CHECK(p.writes > writes && p.cap != good);
    CHECK(t.parting() == good);
    p.run(t, 40);
    CHECK(p.cap == good);
    CHECK(t.parting() == -1);
    /* A lock starts the rests over: after a long silence, the next one is
     * looked into as quickly as the first. */
    p.run(t, 3000);
    p.fps = 400;
    p.run(t, 700);
    CHECK(std::abs(p.offset()) <= 5);
    p.fps = 0;
    p.run(t, 150);
    p.fps = 400;
    p.best = p.cap + 20;
    p.run(t, 100);
    CHECK(std::abs(p.offset()) <= 5);
  }
  /* A slow sender is not searched away from, nor one that sends in bursts. */
  for (double fps : {5.0, 2.0, 1.0}) {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = 54;
    p.fps = fps;
    p.noise = 2;
    p.run(t, 300); /* below 2.5 a second it may take a round first */
    CHECK(fps < 2.5 || p.moves <= 1);
    const int moves = p.moves;
    p.run(t, 3000);
    CHECK(std::abs(p.offset()) <= 6);
    CHECK(p.moves == moves);
  }
  {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = 40;
    int moves = 0;
    for (int i = 0; i < 400; i++) {
      p.fps = i % 2 ? 0 : 100;
      p.run(t, i % 2 ? 9 : 1);
      if (i == 100)
        moves = p.moves;
    }
    CHECK(std::abs(p.offset()) <= 6);
    CHECK(p.moves == moves);
  }
  /* Nor taken for wrapped in the pause after a step from a tail near the edge,
   * where each burst comes within one tick. */
  for (int pause : {9, 14, 19, 24, 28}) {
    CfoTracker t(devourer::kCfo8822B);
    Pair p;
    p.best = 37;
    p.cap = 20;
    p.reach = 127;
    p.noise = 0;
    int moves = 0;
    for (int i = 0; i < 80; i++) {
      p.fps = 80;
      p.run(t, 1);
      p.fps = 0;
      p.run(t, pause);
      if (i == 9)
        moves = p.moves;
    }
    CHECK(p.cap == 37);
    CHECK(p.moves == moves);
  }
  /* A wrap found out by a short step, at a rail: where it was heard is still
   * the code to leave behind, by a tune and by the end of the loop. */
  for (bool tune : {false, true}) {
    CfoTracker t(devourer::kCfo8822B);
    Pair p;
    p.cap = 5;
    p.fps = 0;
    p.run(t, 1);
    for (int i = 0; i < 8; i++)
      t.add(-120);
    p.run(t, 1);
    CHECK(p.cap == 0);
    for (int k = 0; k < 60 && p.cap == 0; k++)
      p.run(t, 1);
    CHECK(p.cap == 10);
    CHECK(t.parting() == 5);
    if (!tune)
      continue;
    p.ch = SelectedChannel{36, 0, CHANNEL_WIDTH_20};
    p.run(t, 1);
    CHECK(p.cap == 5);
    CHECK(t.parting() == -1);
  }
  /* Writes that fail: nothing believed, tried again. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.write_ok = false;
    p.run(t, 20);
    CHECK(p.cap == 39);
    CHECK(p.writes >= 10);
    p.write_ok = true;
    p.run(t, 15);
    CHECK(std::abs(p.cap - p.best) <= 1);
  }
  /* 20 MHz: no search, at most one step in two seconds. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.ch.ChannelWidth = CHANNEL_WIDTH_20;
    p.gain = 1.5;
    p.noise = 2;
    p.run(t, 19);
    CHECK(p.writes == 0);
    p.run(t, 100);
    CHECK(p.writes >= 1 && p.writes <= 6);
    CHECK(p.cap - 39 == p.writes); /* one code a step */
    p.run(t, 400);
    CHECK(std::abs(p.offset()) <= 5);
    Pair q;
    q.ch.ChannelWidth = CHANNEL_WIDTH_20;
    q.fps = 0;
    CfoTracker u(jgr3());
    q.run(u, 600);
    CHECK(q.writes == 0);
  }
  /* 20 MHz where a code moves the tail by less than 1: a window of someone
   * else's frames turns the direction, the next ones turn it back. */
  for (int shift : {-6, 6})
    for (int at = 40; at < 60; at++) {
      CfoTracker t;
      Pair p;
      p.ch.ChannelWidth = CHANNEL_WIDTH_20;
      p.gain = 0.7;
      p.noise = 0; /* steps of 0 and 1 in whole tail codes */
      p.best = 0x20;
      p.cap = 0x08;
      p.run(t, at);
      p.best += shift;
      p.run(t, 20);
      p.best -= shift;
      p.run(t, 1200);
      CHECK(std::abs(p.offset()) <= 5);
    }
  /* A die without a measured reach: one code at a time, no search. */
  {
    CfoTracker t;
    Pair p;
    p.best = 0x20;
    p.cap = 0x2a;
    p.run(t, 3);
    CHECK(p.cap >= 0x28);
    p.run(t, 40);
    CHECK(std::abs(p.cap - p.best) <= 1);
    Pair q;
    q.fps = 0;
    CfoTracker u;
    q.run(u, 600);
    CHECK(q.writes == 0);
  }
  /* The rail: stays there, no writes for ever. */
  {
    CfoTracker t(devourer::CfoTuning{.cap_max = 0x3f});
    Pair p;
    p.best = 75;
    p.cap = 60;
    p.run(t, 100);
    CHECK(p.cap == 0x3f);
    CHECK(p.writes == 3);
  }
  /* The 8822B's two cards and what lies between and a little past them: there
   * within three seconds, then left alone. */
  for (double g : {3.3, 3.7, 4.5, 5.5, 7.5, 9.0}) {
    CfoTracker t(devourer::kCfo8822B);
    Pair p;
    p.gain = g;
    p.best = 40;
    p.cap = 40 - static_cast<int>(100 / g);
    p.run(t, 30);
    CHECK(std::abs(p.cap - p.best) <= 1);
    const int moves = p.moves;
    p.run(t, 600);
    CHECK(p.moves - moves <= 1); /* one code more at the band's edge, at most */
  }
  /* ...and the lowest of them, were it of the other polarity, is turned round. */
  {
    CfoTracker t(devourer::kCfo8822B);
    Pair p;
    p.gain = -3.3;
    p.best = 40;
    p.cap = 28;
    p.run(t, 100);
    CHECK(std::abs(p.cap - p.best) <= 1);
  }
  /* A look past a rail is not made twice, nor one at home: a round of 63, 44,
   * 32, 20 and home; of 17, 0, 29, 41 and home; of 12, 24, 36 and home. */
  for (int from : {56, 5, 0}) {
    CfoTracker t(devourer::kCfo8822B);
    Pair p;
    p.fps = 0;
    p.cap = from;
    p.run(t, 45);
    CHECK(p.cap == from);
    CHECK(p.writes == (from ? 5 : 4));
    CHECK(p.hits[from > 32 ? 63 : 0] == 1);
  }
  /* A tail across the edge: some of the frames read +127, some -128, and their
   * plain average is anything. */
  for (int from : {34, 76}) {
    CfoTracker t(jgr3());
    Pair p;
    p.reach = 150;
    p.cap = from; /* 126 off, +-6 */
    p.run(t, 12);
    CHECK(std::abs(p.offset()) <= 5);
  }
  /* Heard past the edge, where the tail has the other sign: at the start (132
   * off), and first at a look (deaf at 204, 132 at the look). The step it asks
   * for ends in silence, and that gives it away. Then still. */
  for (const devourer::CfoTuning &tu : {jgr3(), devourer::kCfo8821C})
    for (int from : {33, 21, 77, 89}) {
      CfoTracker t(tu);
      Pair p;
      p.reach = 140;
      p.best = tu.cap_max > 0x3f ? 55 : 32;
      p.cap = from - 55 + static_cast<int>(p.best);
      p.run(t, tu.raw_per_code_5mhz > 0 ? 65 : 150);
      CHECK(std::abs(p.cap - p.best) <= 1);
      CHECK(t.parting() == -1);
      const int moves = p.moves;
      p.run(t, 600);
      CHECK(p.moves == moves);
    }
  /* A sender that stops right after such a step was not past the edge: one
   * look to the other side, the rest of a round, and home is where it was
   * heard. Back again it is taken at its word. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = 38; /* 102 off */
    p.run(t, 2);
    CHECK(p.cap == 50);
    p.fps = 0;
    p.run(t, 28);
    CHECK(p.cap == 50);
    p.run(t, 6);
    CHECK(p.cap == 26 && t.parting() == 38);
    p.run(t, 30);
    CHECK(p.cap == 38 && p.hits[26] == 1 && p.hits[50] == 1);
    CHECK(p.lo == 2 && p.hi == 74);
    p.fps = 400;
    p.run(t, 100);
    CHECK(std::abs(p.cap - p.best) <= 1);
    CHECK(p.hits[26] == 1);
  }
  /* The write of such a step fails and the sender stops: the silence is not
   * that step's. Heard again far off on the other side, it is taken at its
   * word. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = 38; /* 102 off */
    p.write_ok = false;
    p.run(t, 2);
    CHECK(p.writes == 1 && p.cap == 38);
    p.fps = 0;
    p.run(t, 32); /* until the wrap would be concluded */
    p.write_ok = true;
    p.fps = 400;
    p.best = 21; /* 102 off the other way */
    p.run(t, 40);
    CHECK(p.hi <= 38);
    CHECK(std::abs(p.cap - p.best) <= 1);
  }
  /* A step's write fails and the sender stops: the round is about the code it
   * was heard at, not the one that was never written. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = 48; /* 42 off: a step of 5 */
    p.write_ok = false;
    p.run(t, 2);
    CHECK(p.writes == 1 && p.cap == 48);
    p.write_ok = true;
    p.fps = 0;
    p.run(t, 45);
    CHECK(p.moves > 0 && t.parting() == 48);
    p.run(t, 60);
    CHECK(p.cap == 48 && p.hits[60] == 1 && p.hits[36] == 1);
  }
  /* The write that ends a round fails: it is made again, and until then the
   * code to leave behind is still home. */
  {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = 39;
    p.fps = 0;
    while (p.moves < 6)
      p.run(t, 1);
    CHECK(p.cap == 3);
    p.write_ok = false;
    for (int n = p.writes; p.writes == n;)
      p.run(t, 1);
    CHECK(p.cap == 3 && t.parting() == 39);
    p.write_ok = true;
    p.run(t, 10);
    CHECK(p.cap == 39 && t.parting() == -1);
  }
  /* 20 MHz: two networks far off on either side are not one tail across the
   * edge. */
  {
    CfoTracker t(jgr3());
    int writes = 0;
    for (int k = 0; k < 100; k++) {
      for (int i = 0; i < 20; i++)
        t.add(i % 2 ? 80 : -80);
      writes += t.tick(39, SelectedChannel{100, 0, CHANNEL_WIDTH_20}) >= 0;
    }
    CHECK(writes == 0);
  }
  /* A slow sender far off: the silence between its frames is not that one. */
  for (double fps : {5.0, 2.0}) {
    CfoTracker t(jgr3());
    Pair p;
    p.cap = 38;
    p.fps = fps;
    p.noise = 2;
    p.run(t, 600);
    CHECK(p.lo >= 38);
    CHECK(std::abs(p.offset()) <= 6);
  }
  /* The thread runs its tick, no oftener than its period, and not after it is
   * gone. No check here depends on how busy the machine is. */
  {
    std::atomic<int> n{0};
    const auto t0 = std::chrono::steady_clock::now();
    {
      devourer::CfoTrackThread th([&] { n++; });
      while (n < 2 && std::chrono::steady_clock::now() - t0 <
                          std::chrono::seconds(60))
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const int at = n;
    CHECK(at >= 2);
    CHECK(at <= (std::chrono::steady_clock::now() - t0) /
                    std::chrono::milliseconds(CfoTracker::kTickMs));
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    CHECK(n == at);
  }
  /* A stop does not wait for the period to end: three of a minute each. */
  {
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 3; i++) {
      devourer::CfoTrackThread th([] {}, std::chrono::seconds(60));
      std::this_thread::sleep_for(std::chrono::milliseconds(5)); /* it waits */
    }
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(30));
  }
  if (!failures)
    std::puts("cfo_tracker: ok");
  return failures ? 1 : 0;
}
