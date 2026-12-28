// Headless checks and benchmarks: `make test`.
#include <chrono>
#include <cstdio>
#include "../Core/Simulation.h"
using namespace irag;

static int failures = 0;
#define CHECK(c, ...) do { printf("%s ", (c) ? "ok  " : "FAIL"); if (!(c)) failures++; printf(__VA_ARGS__); printf("\n"); } while (0)

struct State { float maxSpeed = 0, maxGap = 0, minY = 9, vol = 0; bool finite = true; int fractures = 0; };
static State measure(Simulation& s) {
  State r;
  Npc& n = *s.npcs[0];
  for (int id : n.tissue->nodes) {
    Particle& p = s.world.particles[id];
    if (!std::isfinite(p.x.x + p.x.y + p.x.z)) r.finite = false;
    r.maxSpeed = std::max(r.maxSpeed, length(p.v));
    r.minY = std::min(r.minY, p.x.y);
  }
  for (auto& j : n.human.joints->joints)
    r.maxGap = std::max(r.maxGap, length(s.world.bodies[j.parent].toWorld(j.rp) - s.world.bodies[j.child].toWorld(j.rc)));
  r.vol = n.tissue->volume(s.world);
  for (auto& b : n.damage.bones) r.fractures += b.integrity <= 0;
  return r;
}
static void run(Simulation& s, float sec) { for (int i = 0; i < int(sec * 60); i++) s.tick(); }
static void printFractures(Simulation& s) {
  for (int i = 0; i < BONE_COUNT; i++) if (s.npcs[0]->damage.bones[i].integrity <= 0) printf("      broken: %s\n", kBoneNames[i]);
}
static void aim(Simulation& s, Vec3 target) {
  Vec3 d = normalize(target - s.player.eye());
  s.player.yaw = std::atan2(d.x, -d.z);
  s.player.pitch = std::asin(d.y);
}

int main() {
  {
    Simulation s; s.adaptive = false;
    Npc& n = *s.npcs[0];
    float m = 0;
    for (auto& b : s.world.bodies) if (b.group == n.human.group) m += b.mass();
    for (int id : n.tissue->nodes) m += 1 / s.world.particles[id].invMass;
    State a = measure(s);
    printf("bodies %zu, nodes %zu, tets %zu, mass %.1f kg, tissue volume %.1f L\n",
           s.world.bodies.size(), n.tissue->nodes.size(), n.tissue->tets.size(), m, a.vol * 1000);
    CHECK(m > 72 && m < 80, "total mass conserved");
    run(s, 4);
    State b = measure(s);
    Vec3 head = s.world.bodies[n.human.body[HEAD]].x;
    CHECK(b.finite && b.maxSpeed < 1.f, "hanging is stable (max node speed %.2f m/s, head y %.2f)", b.maxSpeed, head.y);
    CHECK(b.maxGap < .02f, "joints hold (max gap %.1f mm)", b.maxGap * 1000);
    CHECK(std::fabs(b.vol / a.vol - 1) < .15f, "tissue volume preserved (%.1f %%)", 100 * b.vol / a.vol);
    CHECK(b.fractures == 0, "no damage at rest");
    n.human.tether->active = false;
    s.world.wake(n.human.group);
    run(s, 5);
    State c = measure(s);
    head = s.world.bodies[n.human.body[HEAD]].x;
    CHECK(c.finite && head.y < .5f, "collapses under gravity (head y %.2f)", head.y);
    CHECK(c.minY > -.01f, "stays above the floor (min %.3f)", c.minY);
    CHECK(c.fractures == 0, "a limp collapse breaks nothing");
    printFractures(s);
    CHECK(c.maxSpeed < 1.f, "settles (%.2f m/s), asleep=%d", c.maxSpeed, s.world.groups[n.human.group].asleep);
  }
  {
    Simulation s; s.adaptive = false;
    run(s, 1);
    Body& th = s.world.bodies[s.npcs[0]->human.body[THIGH_L]];
    aim(s, th.x);
    s.inventory.select(0);
    s.inventory.selected().use(s);
    float vmax = 0;
    for (int i = 0; i < 120; i++) { s.tick(); vmax = std::max(vmax, length(th.v)); }
    CHECK(measure(s).finite, "handgun shot stable (femur peak %.2f m/s, integrity %.2f)", vmax,
          s.npcs[0]->damage.bones[THIGH_L].integrity);
    CHECK(s.npcs[0]->damage.bones[THIGH_L].muscle < 1, "gunshot impairs the struck segment");
  }
  {
    Simulation s; s.adaptive = false;
    run(s, 1);
    Body& chest = s.world.bodies[s.npcs[0]->human.body[THORAX]];
    aim(s, chest.x);
    s.inventory.select(1);
    s.inventory.selected().use(s);
    float vmax = 0;
    for (int i = 0; i < 90; i++) { s.tick(); vmax = std::max(vmax, length(chest.v)); }
    State r = measure(s);
    CHECK(r.finite && vmax > .15f, "ball transfers momentum (chest peak %.2f m/s)", vmax);
    printFractures(s);
  }
  {
    Simulation s; s.adaptive = false;
    s.npcs[0]->human.tether->active = false;
    run(s, 3);
    Vec3 p = s.world.bodies[s.npcs[0]->human.body[PELVIS]].x;
    s.explode(p + Vec3(.5f, .2f, 0), .5f);
    float vmax = 0;
    for (int i = 0; i < 180; i++) { s.tick(); vmax = std::max(vmax, length(s.world.bodies[s.npcs[0]->human.body[PELVIS]].v)); }
    State r = measure(s);
    CHECK(r.finite && r.maxGap < .05f && vmax > .3f, "explosion stable (pelvis peak %.2f m/s, gap %.1f mm)", vmax, r.maxGap * 1000);
    printFractures(s);
  }
  {
    Simulation s; s.adaptive = false;
    Npc& n = *s.npcs[0];
    run(s, .5f);
    n.damage.fracture(s.world, s.events, SHANK_L, s.world.bodies[n.human.body[SHANK_L]].x);
    n.damage.fracture(s.world, s.events, FARM_R, s.world.bodies[n.human.body[FARM_R]].x);
    n.human.tether->active = false;
    run(s, 4);
    State r = measure(s);
    CHECK(r.finite && r.maxGap < .05f && r.maxSpeed < 3, "fractured body stable (speed %.2f, gap %.1f mm)", r.maxSpeed, r.maxGap * 1000);
  }
  {
    // Sustained abuse: shots, throws, blasts and dragging for one simulated minute.
    Simulation s;
    Npc& n = *s.npcs[0];
    unsigned seed = 7;
    auto rnd = [&] { seed = seed * 1103515245u + 12345u; return (seed >> 16 & 0x7fff) / 32767.f - .5f; };
    bool finite = true;
    float worstGap = 0, grabMoved = 0;
    for (int k = 0; k < 60; k++) {
      Vec3 c = s.world.bodies[n.human.body[PELVIS]].x;
      s.player.pos = {clampf(c.x + rnd(), -3, 3), 0, clampf(c.z + 1.4f, -3.5f, 3.5f)};
      aim(s, c + Vec3(rnd() * .3f, rnd() * .5f, 0));
      if (k % 10 == 9) {                       // drag the body upward
        Vec3 t = c - s.player.eye();
        s.grab.body = n.human.body[PELVIS]; s.grab.local = {}; s.grab.distance = length(t);
        s.player.pitch += .5f;
      } else {
        s.grab.release();
        for (auto& i : s.inventory.items) i->pickUp(s);
        s.inventory.select(k % 3);
        s.inventory.selected().use(s);
      }
      if (k == 20) n.human.tether->active = false;
      for (int i = 0; i < 60; i++) s.tick();
      if (k % 10 == 9) grabMoved = std::max(grabMoved, length(s.world.bodies[n.human.body[PELVIS]].x - c));
      State r = measure(s);
      finite &= r.finite;
      worstGap = std::max(worstGap, r.maxGap);
    }
    for (auto& b : s.world.bodies) finite &= std::isfinite(b.x.x + b.q.w) && std::fabs(b.x.x) < 6 && b.x.y > -.5f && b.x.y < 6;
    State r = measure(s);
    CHECK(finite, "60 s of abuse stays finite and in the room (%d fractures, %.1f substeps)", r.fractures, float(s.substeps));
    CHECK(worstGap < .08f, "joints hold under abuse (worst sampled gap %.1f mm)", worstGap * 1000);
    CHECK(grabMoved > .15f, "grab drags the body (%.2f m)", grabMoved);
  }
  // Benchmarks: active body on the floor.
  auto bench = [](int sub, bool broad, bool sleep) {
    Simulation s; s.adaptive = false; s.substeps = sub;
    s.world.useBroadphase = broad; s.world.useSleeping = sleep;
    s.npcs[0]->human.tether->active = false;
    s.inventory.select(1); s.inventory.selected().use(s);
    run(s, sleep ? 8 : 2);
    auto t0 = std::chrono::steady_clock::now();
    run(s, 2);
    float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count() / 120;
    printf("bench substeps=%2d broadphase=%d sleeping=%d : %.3f ms/step (pairs %d+%d)\n", sub, broad, sleep, ms,
           s.world.stats.bodyPairs, s.world.stats.particlePairs);
  };
  for (int sub : {6, 8, 10}) bench(sub, true, false);
  bench(8, false, false);
  bench(8, true, true);
  printf("%d failure(s)\n", failures);
  return failures;
}
