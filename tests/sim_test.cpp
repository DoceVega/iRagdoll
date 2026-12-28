// Headless acceptance checks and benchmarks: `make test`.
#include <chrono>
#include <cstdio>
#include <cstring>
#include "../Core/Simulation.h"
using namespace irag;

static int failures = 0;
#define CHECK(c, ...) do { printf("%s ", (c) ? "ok  " : "FAIL"); if (!(c)) failures++; printf(__VA_ARGS__); printf("\n"); } while (0)

static void run(Simulation& s, float sec) { for (int i = 0; i < int(sec * 60); i++) s.tick(); }
static Vec3 bone(Simulation& s, int b) { return s.world.bodies[s.npcs[0]->human.body[b]].x; }
static float headY(Simulation& s) { return bone(s, HEAD).y; }
static void aim(Simulation& s, Vec3 target) {
  Vec3 d = normalize(target - s.player.eye());
  s.player.yaw = std::atan2(d.x, -d.z);
  s.player.pitch = std::asin(d.y);
}
static int fractures(Simulation& s) {
  int n = 0;
  for (auto& b : s.npcs[0]->damage.bones) n += b.integrity <= 0;
  return n;
}
static bool finite(Simulation& s) {
  bool ok = true;
  for (auto& p : s.world.particles) ok &= std::isfinite(p.x.x + p.x.y + p.x.z) && length(p.x) < 12;
  for (auto& b : s.world.bodies) ok &= std::isfinite(b.x.x + b.q.w) && length(b.x) < 12;
  return ok;
}
static void shove(Simulation& s, Vec3 impulse) {   // N*s applied to the rib cage
  s.world.wake(s.npcs[0]->human.group);
  s.world.bodies[s.npcs[0]->human.body[THORAX]].applyImpulse(impulse, {});
}
static const char* kState[] = {"standing", "fallen", "off"};
static void report(Simulation& s, const char* tag) {
  Motor& m = s.npcs[0]->motor;
  printf("      %s: %s head %.2f pelvis (%.2f %.2f %.2f) com (%.3f %.3f %.3f) load %.0f/%.0f N\n", tag, kState[m.state],
         headY(s), bone(s, PELVIS).x, bone(s, PELVIS).y, bone(s, PELVIS).z, m.com.x, m.com.y, m.com.z, m.load[0], m.load[1]);
}

int main(int argc, char** argv) {
  bool quick = argc > 1 && !std::strcmp(argv[1], "stand");
  {
    Simulation s; s.adaptive = false;
    Npc& n = *s.npcs[0];
    float m = 0;
    for (auto& b : s.world.bodies) if (b.group == n.human.group) m += b.mass();
    for (int id : n.tissue->nodes) m += 1 / s.world.particles[id].invMass;
    float vol = n.tissue->volume(s.world);
    printf("nodes %zu, tets %zu, SIMD batches %zu, springs %zu, mass %.1f kg, tissue %.1f L\n", n.tissue->nodes.size(),
           n.tissue->tets.size(), n.tissue->batches.size(), n.tissue->springs.size(), m, vol * 1000);
    CHECK(m > 72 && m < 80, "total mass conserved");
    for (int i = 0; i < 6; i++) { run(s, .5f); if (quick) report(s, "t"); }
    run(s, 7);
    CHECK(n.motor.state == Motor::Standing && headY(s) > 1.55f && finite(s), "stands unsupported for 10 s (head %.2f m)", headY(s));
    CHECK(std::fabs(n.tissue->volume(s.world) / vol - 1) < .15f, "tissue volume preserved (%.1f %%)", 100 * n.tissue->volume(s.world) / vol);
    float w = n.motor.load[0] + n.motor.load[1];
    CHECK(w > 600 && w < 900, "feet carry body weight (%.0f N, L %.0f R %.0f)", w, n.motor.load[0], n.motor.load[1]);
    CHECK(fractures(s) == 0 && n.tissue->torn == 0 && n.tissue->dead == 0, "no damage at rest (torn %d, dead %d)", n.tissue->torn, n.tissue->dead);
    if (quick) report(s, "rest");
  }
  // Disturbance response in the four directions.
  const Vec3 dirs[4] = {{0, 0, 1}, {0, 0, -1}, {1, 0, 0}, {-1, 0, 0}};
  const char* names[4] = {"forward", "backward", "left", "right"};
  for (int d = 0; d < 4; d++) {
    float survived = 0, moved = 0;
    for (float J : {8.f, 15.f, 25.f, 40.f}) {
      Simulation s; s.adaptive = false;
      run(s, 2);
      Vec3 p0 = bone(s, THORAX);
      shove(s, dirs[d] * J);
      float peak = 0;
      for (int i = 0; i < 300; i++) { s.tick(); peak = std::max(peak, length(bone(s, THORAX) - p0)); }
      if (s.npcs[0]->motor.state != Motor::Standing) break;
      survived = J;
      moved = peak;
    }
    CHECK(survived >= 8, "recovers from a %s push up to %.0f N*s (chest moved %.0f mm)", names[d], survived, moved * 1000);
  }
  {
    Simulation s; s.adaptive = false;
    run(s, 2);
    shove(s, {0, 0, -150});
    run(s, 4);
    CHECK(s.npcs[0]->motor.state == Motor::Fallen && headY(s) < .6f && finite(s), "150 N*s shove knocks it down (head %.2f)", headY(s));
    CHECK(fractures(s) == 0, "falling over breaks no bone (%d)", fractures(s));
  }
  {
    Simulation s; s.adaptive = false;
    run(s, 2);
    s.setMotor(false);
    run(s, 3);
    CHECK(headY(s) < .5f && finite(s), "motor off: passive ragdoll (head %.2f)", headY(s));
    CHECK(fractures(s) == 0, "limp collapse breaks no bone");
    run(s, 6);
    CHECK(s.world.groups[s.npcs[0]->human.group].asleep, "resting body sleeps");
  }
  {
    Simulation s; s.adaptive = false;
    run(s, 2);
    Npc& n = *s.npcs[0];
    Vec3 q = bone(s, THIGH_L);
    n.tissue->damageSphere(s.world, q + Vec3(0, -.05f, .05f), .16f, 2.f);
    n.tissue->damageSphere(s.world, q + Vec3(0, -.1f, -.04f), .16f, 2.f);
    s.world.wake(n.human.group);
    run(s, 4);
    CHECK(n.muscles.health[limbMuscle(0, QUADRICEPS)] < .7f, "tissue destruction weakens that muscle (L quadriceps %.2f, R %.2f)",
          n.muscles.health[limbMuscle(0, QUADRICEPS)], n.muscles.health[limbMuscle(1, QUADRICEPS)]);
    CHECK(finite(s), "stable with %d dead tets (state %s, head %.2f)", n.tissue->dead, kState[n.motor.state], headY(s));
  }
  {
    Simulation s; s.adaptive = false;
    run(s, 2);
    Npc& n = *s.npcs[0];
    n.damage.fracture(s.world, s.events, THIGH_L, bone(s, THIGH_L));
    s.world.wake(n.human.group);
    run(s, 4);
    CHECK(n.motor.state == Motor::Fallen && finite(s), "broken femur: cannot stand (head %.2f)", headY(s));
  }
  {
    Simulation s; s.adaptive = false;
    run(s, 2);
    aim(s, bone(s, SHANK_L));
    s.inventory.selected().use(s);
    run(s, 3);
    CHECK(finite(s), "gunshot to the shin: torn %d springs, %d dead tets, %d fractures, %s", s.npcs[0]->tissue->torn,
          s.npcs[0]->tissue->dead, fractures(s), kState[s.npcs[0]->motor.state]);
    CHECK(s.npcs[0]->tissue->torn > 0 && s.npcs[0]->tissue->dead > 0, "a wound cuts skin and destroys tissue");
  }
  {
    Simulation s; s.adaptive = false;
    run(s, 2);
    aim(s, bone(s, THORAX));
    s.inventory.select(1);
    s.inventory.selected().use(s);
    float peak = 0;
    Vec3 p0 = bone(s, THORAX);
    for (int i = 0; i < 180; i++) { s.tick(); peak = std::max(peak, length(bone(s, THORAX) - p0)); }
    CHECK(peak > .02f && finite(s), "ball impact felt (chest %.0f mm, %s)", peak * 1000, kState[s.npcs[0]->motor.state]);
  }
  {
    Simulation s; s.adaptive = false;
    run(s, 2);
    s.explode({.5f, .6f, .4f}, .5f);
    run(s, 4);
    CHECK(finite(s), "explosion stable (torn %d, dead %d, fractures %d, %s)", s.npcs[0]->tissue->torn,
          s.npcs[0]->tissue->dead, fractures(s), kState[s.npcs[0]->motor.state]);
  }
  {
    // One simulated minute of shots, throws, blasts and dragging.
    Simulation s;
    Npc& n = *s.npcs[0];
    unsigned seed = 7;
    auto rnd = [&] { seed = seed * 1103515245u + 12345u; return (seed >> 16 & 0x7fff) / 32767.f - .5f; };
    bool ok = true;
    for (int k = 0; k < 60; k++) {
      Vec3 c = bone(s, PELVIS);
      s.player.pos = {clampf(c.x + rnd(), -3, 3), 0, clampf(c.z + 1.4f, -3.5f, 3.5f)};
      aim(s, c + Vec3(rnd() * .3f, rnd() * .5f, 0));
      if (k % 10 == 9) {
        s.grab.body = n.human.body[PELVIS]; s.grab.local = {}; s.grab.distance = length(c - s.player.eye());
        s.player.pitch += .5f;
      } else {
        s.grab.release();
        for (auto& i : s.inventory.items) i->pickUp(s);
        s.inventory.select(k % 3);
        s.inventory.selected().use(s);
      }
      run(s, 1);
      ok &= finite(s);
    }
    CHECK(ok, "60 s of abuse stays finite (%d fractures, %d torn, %d dead tets)", fractures(s), n.tissue->torn, n.tissue->dead);
  }
  // Benchmarks: awake standing body.
  auto bench = [](int sub, bool simd, bool broad) {
    Simulation s; s.adaptive = false; s.substeps = sub;
    s.world.useSleeping = false; s.world.useBroadphase = broad; s.npcs[0]->tissue->simd = simd;
    run(s, 1);
    auto t0 = std::chrono::steady_clock::now();
    run(s, 3);
    float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count() / 180;
    printf("bench substeps=%2d simd=%d broadphase=%d : %.3f ms/step\n", sub, simd, broad, ms);
  };
  for (int sub : {6, 8, 10}) bench(sub, true, true);
  bench(8, false, true);
  bench(8, true, false);
  printf("%d failure(s)\n", failures);
  return failures;
}
