#include "Simulation.h"
#include <chrono>
namespace irag {

Simulation::Simulation() {
  spawnNpc({0, 0, 0});
  auto g = std::make_unique<GrabConstraint>();
  g->grab = &grab;
  g->group = world.addGroup();
  grabConstraint = g.get();
  world.constraints.push_back(std::move(g));
  inventory.items.push_back(std::make_unique<Handgun>());
  inventory.items.push_back(std::make_unique<Throwable>(*this, "Ball 4.5 kg", 4.5f, .10f, 9.f, 0.f));
  inventory.items.push_back(std::make_unique<Throwable>(*this, "Grenade", .4f, .045f, 8.f, 3.f));
}

Npc& Simulation::spawnNpc(Vec3 at) {
  auto n = std::make_unique<Npc>();
  int firstBody = (int)world.bodies.size();
  n->human = buildSkeleton(world, at);
  n->tissue = buildSoftBody(world, n->human);
  n->tissue->muscles = &n->muscles;
  n->damage.attach(n->human, n->tissue, &n->muscles, (int)npcs.size());
  // Bones that already touch in the rest pose never collide with each other.
  for (int i = firstBody; i < (int)world.bodies.size(); i++)
    for (int j = i + 1; j < (int)world.bodies.size(); j++) {
      const Body &a = world.bodies[i], &b = world.bodies[j];
      bool touch = false;
      for (int x = 0; x < a.shapes; x++)
        for (int y = 0; y < b.shapes; y++) {
          Vec3 c1, c2;
          closestSegments(a.toWorld(a.shape[x].a), a.toWorld(a.shape[x].b), b.toWorld(b.shape[y].a), b.toWorld(b.shape[y].b), c1, c2);
          touch |= length(c1 - c2) < a.shape[x].r + a.fleshPad + b.shape[y].r + b.fleshPad + .025f;
        }
      if (touch) world.excludePair(i, j);
    }
  for (auto& jt : n->human.joints->joints) world.excludePair(jt.parent, jt.child);
  npcs.push_back(std::move(n));
  Npc& p = *npcs.back();
  p.motor.update(world, p.human, p.tissue->nodes, p.muscles, kStep);
  return p;
}

void Simulation::setMotor(bool on) {
  for (auto& n : npcs) {
    n->motor.enabled = on;
    n->motor.state = on ? Motor::Standing : Motor::Off;   // re-enabling after a fall is allowed
    world.wake(n->human.group);
  }
}

// Spherical TNT charge, Kinney & Graham (1985) specific impulse, loaded on
// every exposed skin node and loose object. No fragments, no occlusion.
void Simulation::explode(Vec3 at, float W) {
  float cube = std::cbrt(W);
  auto impulsePerArea = [&](float R) {       // Pa*s
    float Z = std::max(R / cube, .5f);
    float num = .067f * std::sqrt(1 + std::pow(Z / .23f, 4.f));
    float den = Z * Z * std::cbrt(1 + std::pow(Z / 1.55f, 3.f));
    return num / den * cube * 100.f;         // bar*ms -> Pa*s
  };
  for (auto& np : npcs) {
    Npc& n = *np;
    world.wake(n.human.group);
    n.tissue->updateNormals(world);
    int base = n.tissue->nodes[0];
    float boneLoad[BONE_COUNT] = {0};
    for (int id : n.tissue->nodes) {
      if (id - base >= (int)n.tissue->nodeArea.size()) continue;
      float area = n.tissue->nodeArea[id - base];
      if (area <= 0) continue;
      Particle& p = world.particles[id];
      Vec3 d = p.x - at;
      float R = std::max(length(d), .05f);
      Vec3 dir = d / R;
      float facing = std::max(0.f, -dot(n.tissue->normals[id - base], dir));
      float J = impulsePerArea(R) * area * (1 + facing) * std::max(facing, .15f);
      // 70 % is transmitted to the segment as a whole, 30 % deforms local tissue.
      Body& b = world.bodies[p.body];
      b.applyImpulse(dir * (J * .7f), p.x - b.x);
      p.v += dir * std::min(J * .3f * p.invMass, 8.f);
      int bone = n.damage.boneOfBody(p.body);
      if (bone >= 0) boneLoad[bone] += J;
      if (R < .9f) n.tissue->damageSphere(world, p.x, .03f, (.9f - R) * .5f);
      if (R < .5f) n.tissue->puncture(world, p.x, (.5f - R) * .06f);
    }
    for (int i = 0; i < BONE_COUNT; i++)
      if (boneLoad[i] > 0) {
        Body& b = world.bodies[n.human.body[i]];
        n.damage.muscleTrauma(i, std::min(boneLoad[i] * .01f, .6f));
        b.loadImpulse += boneLoad[i] * .8f;
      }
  }
  for (Body& b : world.bodies) {
    if (!b.enabled) continue;
    bool human = false;
    for (auto& np : npcs) human |= np->human.group == b.group;
    if (human) continue;
    Vec3 d = b.x - at;
    float R = std::max(length(d), .05f);
    b.applyImpulse(d / R * (impulsePerArea(R) * 3.14159f * b.shape[0].r * b.shape[0].r), {});
    world.wake(b.group);
  }
  events.emit({Event::Explosion, -1, -1, W, at});
}

void Simulation::tick() {
  if (grab.active()) {
    grabConstraint->target = player.eye() + player.forward() * grab.distance;
    for (auto& n : npcs) world.wake(n->human.group);
  }
  world.wake(grabConstraint->group);
  player.update(world, kStep);
  auto t0 = std::chrono::steady_clock::now();
  for (auto& n : npcs)
    if (!world.groups[n->human.group].asleep)
      n->motor.update(world, n->human, n->tissue->nodes, n->muscles, kStep);
  world.step(kStep, substeps);
  for (auto& n : npcs) n->damage.update(world, events, kStep);
  for (auto& i : inventory.items) i->update(*this, kStep);
  float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
  stepMs += (ms - stepMs) * .05f;
  // Adaptive quality: trade substeps for frame time, within stable bounds.
  if (adaptive) {
    if (++qualityHold > 30) {
      if (stepMs > 9 && substeps > 6) { substeps--; qualityHold = 0; }
      else if (stepMs < 5 && substeps < 8) { substeps++; qualityHold = 0; }
    }
  }
}

void Simulation::advance(float frameDt) {
  accumulator = std::min(accumulator + frameDt, 3 * kStep);   // drop time, never spiral
  while (accumulator >= kStep) {
    tick();
    accumulator -= kStep;
  }
}
}  // namespace irag
