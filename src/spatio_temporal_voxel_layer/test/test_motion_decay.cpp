// FW-mid local change (2026-10-16): standalone tests for motion_decay (no ROS needed)
//   g++ -std=c++17 -Iinclude test/test_motion_decay.cpp src/motion_decay.cpp -o /tmp/t && /tmp/t
#include <cmath>
#include <cstdio>
#include <random>
#include <set>
#include <vector>

#include "spatio_temporal_voxel_layer/motion_decay.hpp"

using volume_grid::CellKey;
using volume_grid::MakeCellKey;
using volume_grid::MotionDecayParams;
using volume_grid::MovingObstacleTracker;
using Pts = std::vector<std::pair<float, float>>;

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++fails; std::printf("  FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

static void blob(Pts & out, double cx, double cy, double w, double h, double step = 0.03)
{
  for (double x = cx - w / 2; x <= cx + w / 2 + 1e-9; x += step) {
    for (double y = cy - h / 2; y <= cy + h / 2 + 1e-9; y += step) {
      out.emplace_back(x, y);
    }
  }
}

static std::set<CellKey> cells_of(const Pts & p, double c)
{
  std::set<CellKey> s;
  for (auto & q : p) {s.insert(MakeCellKey(q.first, q.second, c));}
  return s;
}

int main()
{
  MotionDecayParams P;
  P.obstacle_enabled = true;
  P.robot_enabled = true;
  const double dt = 0.2;

  // ---- T1: person walks 1 m/s past a static box and along a wall ----
  {
    MovingObstacleTracker tr(P);
    Pts box, wall;
    blob(box, 2.5, 2.75, 0.4, 0.4);              // 0.55 m from the person's path edge
    blob(wall, 3.0, 3.6, 6.0, 0.1);
    auto box_c = cells_of(box, P.cell), wall_c = cells_of(wall, P.cell);
    std::set<CellKey> person_all, emitted;
    for (int k = 0; k <= 15; ++k) {
      const double t = k * dt, px = 1.0 + 1.0 * t;
      Pts f = box; f.insert(f.end(), wall.begin(), wall.end());
      Pts person; blob(person, px, 2.0, 0.4, 0.3);
      for (auto c : cells_of(person, P.cell)) {person_all.insert(c);}
      f.insert(f.end(), person.begin(), person.end());
      tr.Update(t, f, 0.0, 0.0);
      for (auto & kv : tr.TakeClears()) {emitted.insert(kv.first);}
    }
    int bad = 0;
    for (auto c : emitted) {if (box_c.count(c) || wall_c.count(c) || !person_all.count(c)) {++bad;}}
    std::printf("T1 person 1 m/s: emitted %zu trail cells, wrong %d\n", emitted.size(), bad);
    CHECK(bad == 0, "T1 emitted static/unknown cells");
    CHECK(emitted.size() > 20, "T1 too few trail cells (%zu)", emitted.size());
    // the cells around the start (x 0.8..1.2) must be emitted, the final position (x 4.0) not
    CHECK(emitted.count(MakeCellKey(1.05, 2.05, P.cell)), "T1 start cell not cleared");
    CHECK(!emitted.count(MakeCellKey(3.95, 2.05, P.cell)), "T1 current position cleared");
  }

  // ---- T2: static box whose visible part shifts (robot turning / partial view) ----
  {
    MovingObstacleTracker tr(P);
    size_t n = 0;
    for (int k = 0; k <= 20; ++k) {
      const double t = k * dt, a = k / 20.0;    // visible strip sweeps across a 0.6 m box
      Pts f; blob(f, 2.0 - 0.15 + 0.3 * a, 0.0, 0.3, 0.6);
      tr.Update(t, f, 0.0, 0.0);
      n += tr.TakeClears().size();
    }
    std::printf("T2 static box, visible part sweeping: emitted %zu\n", n);
    CHECK(n == 0, "T2 static box treated as moving");
  }

  // ---- T3: slow walker 0.1 m/s (below min speed) -> conservative, nothing cleared ----
  {
    MovingObstacleTracker tr(P);
    size_t n = 0;
    for (int k = 0; k <= 30; ++k) {
      const double t = k * dt; Pts f; blob(f, 1.5 + 0.1 * t, -1.0, 0.4, 0.3);
      tr.Update(t, f, 0.0, 0.0); n += tr.TakeClears().size();
    }
    std::printf("T3 slow walker 0.1 m/s: emitted %zu\n", n);
    CHECK(n == 0, "T3 slow walker cleared");
  }

  // ---- T4: static clusters with centroid noise and dropouts ----
  {
    MovingObstacleTracker tr(P);
    std::mt19937 rng(1); std::normal_distribution<double> nz(0.0, 0.04); std::uniform_real_distribution<double> u(0, 1);
    size_t n = 0;
    for (int k = 0; k <= 50; ++k) {
      const double t = k * dt; Pts f;
      if (u(rng) > 0.2) {blob(f, 2.0 + nz(rng), 1.0 + nz(rng), 0.3, 0.3);}
      if (u(rng) > 0.2) {blob(f, -1.5 + nz(rng), 2.0 + nz(rng), 0.5, 0.2);}
      tr.Update(t, f, 0.0, 0.0); n += tr.TakeClears().size();
    }
    std::printf("T4 noisy static clusters: emitted %zu\n", n);
    CHECK(n == 0, "T4 static noise treated as moving");
  }

  // ---- T5: walk, stand 2 s, walk away: the standing spot is cleared after leaving ----
  {
    MovingObstacleTracker tr(P);
    std::set<CellKey> emitted;
    double x = 1.0;
    for (int k = 0; k <= 40; ++k) {
      const double t = k * dt;
      if (t < 1.0) {x = 1.0 + 1.0 * t;} else if (t < 3.0) {x = 2.0;} else {x = 2.0 + 1.0 * (t - 3.0);}
      Pts f; blob(f, x, 1.5, 0.4, 0.3);
      tr.Update(t, f, 0.0, 0.0);
      for (auto & kv : tr.TakeClears()) {emitted.insert(kv.first);}
    }
    std::printf("T5 walk-stand-walk: standing spot cleared=%d, final spot cleared=%d\n",
      (int)emitted.count(MakeCellKey(2.05, 1.55, P.cell)), (int)emitted.count(MakeCellKey(7.05, 1.55, P.cell)));
    CHECK(emitted.count(MakeCellKey(2.05, 1.55, P.cell)), "T5 standing spot not cleared after leaving");
    CHECK(!emitted.count(MakeCellKey(7.05, 1.55, P.cell)), "T5 current spot cleared");
  }

  // ---- T6: cluster right next to the robot (robot body / arm) is ignored ----
  {
    MovingObstacleTracker tr(P);
    size_t n = 0;
    for (int k = 0; k <= 20; ++k) {
      const double t = k * dt, rx = 0.2 * t;      // robot drives at 0.2 m/s with an attached blob
      Pts f; blob(f, rx + 0.4, 0.0, 0.2, 0.2);
      tr.Update(t, f, rx, 0.0); n += tr.TakeClears().size();
    }
    std::printf("T6 blob attached to robot: emitted %zu\n", n);
    CHECK(n == 0, "T6 robot-attached blob tracked");
  }

  // ---- T9: person brushes past a static box (gap 0.1 m -> one cluster); the box then falls into
  //      the blind zone (no more fresh marks). The box cells must NOT be cleared. ----
  {
    MovingObstacleTracker tr(P);
    Pts box; blob(box, 2.5, 2.35, 0.3, 0.2);       // box edge at y 2.25, person edge at y 2.15
    auto box_c = cells_of(box, P.cell);
    std::set<CellKey> emitted;
    for (int k = 0; k <= 20; ++k) {
      const double t = k * dt, px = 0.5 + 1.0 * t;
      Pts f; Pts person; blob(person, px, 2.0, 0.4, 0.3);
      f.insert(f.end(), person.begin(), person.end());
      if (px < 3.0) {f.insert(f.end(), box.begin(), box.end());}   // box visible until the person passes
      tr.Update(t, f, 0.0, 0.0);
      for (auto & kv : tr.TakeClears()) {emitted.insert(kv.first);}
    }
    int bad = 0; for (auto c : emitted) {if (box_c.count(c)) {++bad;}}
    std::printf("T9 person brushing a box: emitted %zu, box cells among them %d\n", emitted.size(), bad);
    CHECK(bad == 0, "T9 box cells cleared");
  }

  // ---- T7: robot rule ----
  {
    volume_grid::RobotState r; r.valid = true; r.x = 0; r.y = 0; r.ux = 1; r.uy = 0; r.v_fwd = 0.2;
    auto cap = [&](double x, double y) {return volume_grid::RobotDecayCap(P, r, x, y, 15.0);};
    std::printf("T7 robot rule (0.2 m/s): behind 1.5 m -> %.2f s, near 0.8 m -> %.0f, ahead -> %.0f, side-behind -> %.2f\n",
      cap(-1.5, 0), cap(-0.8, 0), cap(0.5, 1.2), cap(-0.6, -1.0));
    CHECK(std::fabs(cap(-1.5, 0) - 3.0) < 1e-9, "T7 behind cap");
    CHECK(cap(-0.8, 0) < 0, "T7 keep radius");
    CHECK(cap(0.5, 1.2) < 0, "T7 ahead");
    CHECK(cap(-0.3, 1.2) < 0, "T7 beside (along -0.3 > -0.5)");
    CHECK(std::fabs(cap(-0.6, -1.0) - 3.0) < 1e-9, "T7 side-behind");
    r.v_fwd = 0.02; CHECK(cap(-1.5, 0) < 0, "T7 slow");
    r.v_fwd = -0.1; CHECK(cap(-1.5, 0) < 0, "T7 reversing");
    r.v_fwd = 0.1; CHECK(std::fabs(cap(-1.5, 0) - 6.0) < 1e-9, "T7 0.1 m/s");
    r.v_fwd = 1.0; CHECK(std::fabs(cap(-1.5, 0) - 1.0) < 1e-9, "T7 min_decay clamp");
    r.v_fwd = 0.03; CHECK(std::fabs(cap(-1.5, 0) - 15.0) < 1e-9, "T7 voxel_decay clamp");
    r.valid = false; r.v_fwd = 0.2; CHECK(cap(-1.5, 0) < 0, "T7 invalid odom");
    MotionDecayParams off = P; off.robot_enabled = false; r.valid = true;
    CHECK(volume_grid::RobotDecayCap(off, r, -1.5, 0, 15.0) < 0, "T7 disabled");
  }

  std::printf(fails ? "FAILED %d\n" : "ALL PASS\n", fails);
  return fails ? 1 : 0;
}
