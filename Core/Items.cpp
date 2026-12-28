#include "Items.h"
#include "Simulation.h"
namespace irag {

static float rayTriangle(Vec3 o, Vec3 d, Vec3 a, Vec3 b, Vec3 c) {   // Moeller-Trumbore
  Vec3 e1 = b - a, e2 = c - a, p = cross(d, e2);
  float det = dot(e1, p);
  if (std::fabs(det) < 1e-10f) return -1;
  float inv = 1 / det;
  Vec3 s = o - a;
  float u = dot(s, p) * inv;
  if (u < 0 || u > 1) return -1;
  Vec3 q = cross(s, e1);
  float v = dot(d, q) * inv;
  if (v < 0 || u + v > 1) return -1;
  return dot(e2, q) * inv;
}

// Distance along the ray to a capsule's surface (sampled closest approach).
static float rayCapsule(Vec3 o, Vec3 d, Vec3 a, Vec3 b, float r, float maxT) {
  Vec3 c1, c2;
  closestSegments(o, o + d * maxT, a, b, c1, c2);
  float dist2 = len2(c1 - c2);
  if (dist2 > r * r) return -1;
  return std::max(dot(c1 - o, d) - std::sqrt(r * r - dist2), 0.f);
}

RayHit raycastBodies(const World& w, Vec3 o, Vec3 d, float maxT) {
  RayHit h;
  for (int i = 0; i < (int)w.bodies.size(); i++) {
    const Body& b = w.bodies[i];
    if (!b.enabled) continue;
    for (int k = 0; k < b.shapes; k++) {
      float t = rayCapsule(o, d, b.toWorld(b.shape[k].a), b.toWorld(b.shape[k].b), b.shape[k].r, maxT);
      if (t >= 0 && t < h.t) { h.t = t; h.body = i; h.point = o + d * t; }
    }
  }
  return h;
}

// Ballistics: instant flight (6 ms across the room), then a wound channel.
// In tissue dv/dx = -k v with k = rho*Cd*A/(2m).
void Handgun::use(Simulation& s) {
  if (cooldown > 0) return;
  cooldown = .18f;
  recoil = 1;
  flash = .04f;
  shots++;
  Vec3 o = s.player.eye(), d = s.player.forward();
  s.events.emit({Event::Shot, -1, -1, 1, o});
  float speed = kSpeed;
  const float area = 6.4e-5f, k = 1040.f * .30f * area / (2 * kMass);
  traceStart = o + d * .4f - s.player.up() * .1f + s.player.right() * .1f;
  traceEnd = o + d * 12;

  for (auto& npcp : s.npcs) {
    Npc& n = *npcp;
    World& w = s.world;
    float entry = 1e9f, exit = -1;
    for (auto& t : n.tissue->faces) {
      float x = rayTriangle(o, d, w.particles[t.v[0]].x, w.particles[t.v[1]].x, w.particles[t.v[2]].x);
      if (x > 0) { entry = std::min(entry, x); exit = std::max(exit, x); }
    }
    if (exit < 0) continue;
    w.wake(n.human.group);
    Vec3 in = o + d * entry;
    s.events.emit({Event::BulletHit, n.damage.humanId, -1, speed, in});
    traceEnd = in;
    n.tissue->puncture(w, in, .022f);
    const float step = .02f;
    bool boneDone[BONE_COUNT] = {false};
    for (float x = entry; x <= exit && speed > 40; x += step) {
      Vec3 p = o + d * x;
      // Is this part of the path inside flesh?
      int nearest = -1;
      float best = .09f * .09f;
      for (int id : n.tissue->nodes) {
        float q = len2(w.particles[id].x - p);
        if (q < best) { best = q; nearest = id; }
      }
      if (nearest < 0) continue;
      float before = speed;
      speed *= std::exp(-k * step);
      // Bone struck?
      for (int i = 0; i < BONE_COUNT; i++) {
        for (int id : {n.human.body[i], n.damage.bones[i].fragment}) {
          if (id < 0 || boneDone[i]) continue;
          Body& b = w.bodies[id];
          bool hit = false;
          for (int k = 0; k < b.shapes; k++)
            hit |= len2(closestOnSegment(p, b.toWorld(b.shape[k].a), b.toWorld(b.shape[k].b)) - p) < n.human.boneRadius[i] * n.human.boneRadius[i];
          if (!hit) continue;
          boneDone[i] = true;
          float after = speed * .55f;
          float joules = .5f * kMass * (speed * speed - after * after);
          b.applyImpulse(d * (kMass * (speed - after)), p - b.x);
          speed = after;
          n.damage.muscleTrauma(i, .35f);
          n.damage.boneEnergy(w, s.events, i, p, joules);
        }
      }
      // Remaining momentum lost in this step goes to the surrounding tissue.
      float dp = kMass * (before - speed);
      Particle& pt = w.particles[nearest];
      int bone = n.damage.boneOfBody(pt.body);
      pt.v += d * std::min(dp * .5f * pt.invMass, 6.f);
      w.bodies[pt.body].applyImpulse(d * (dp * .5f), p - w.bodies[pt.body].x);
      if (bone >= 0) n.damage.muscleTrauma(bone, .012f);
      // Permanent cavity along the path plus a wider stretch injury.
      n.tissue->damageSphere(w, p, .028f, 1.4f);
      n.tissue->damageSphere(w, p, .06f, .25f);
    }
    if (speed <= 40) break;   // round stopped inside the body
    n.tissue->puncture(w, o + d * exit, .025f);
  }
  s.player.look(0, .018f);
}

Throwable::Throwable(Simulation& s, const char* l, float mass, float radius, float sp, float f)
    : label(l), speed(sp), fuse(f) {
  group = s.world.addGroup();
  Body b;
  float I = .4f * mass * radius * radius;
  b.setMass(mass, Mat3::diag(I));
  b.addShape({}, {}, radius);
  b.friction = .5f;
  b.restitution = .35f;
  b.group = group;
  b.enabled = false;
  body = s.world.addBody(b);
}

void Throwable::use(Simulation& s) {
  if (loose) return;
  Body& b = s.world.bodies[body];
  b.x = b.xPrev = s.player.eye() + s.player.forward() * (.3f + b.shape[0].r) - s.player.up() * .12f;
  b.v = s.player.forward() * speed + Vec3(0, 1.2f, 0);
  b.w = s.player.right() * -6;
  b.enabled = true;
  s.world.wake(group);
  loose = true;
  timer = fuse;
  s.events.emit({Event::Throw, -1, -1, speed, b.x});
}

void Throwable::update(Simulation& s, float dt) {
  if (!loose) return;
  Body& b = s.world.bodies[body];
  b.w *= std::exp(-dt * .8f);   // rolling resistance
  if (fuse > 0 && (timer -= dt) <= 0) {
    Vec3 at = b.x;
    reset(s);
    s.explode(at, .5f);
  }
}

void Throwable::reset(Simulation& s) {
  Body& b = s.world.bodies[body];
  b.enabled = false;
  b.v = b.w = {};
  loose = false;
}

void GrabConstraint::solve(World& w, float h) {
  if (!grab || !grab->active()) return;
  Body& b = w.bodies[grab->body];
  Vec3 r = b.q.rotate(grab->local), d = target - (b.x + r);
  float c = length(d);
  if (c > 1e-5f) {
    Vec3 n = d / c;
    float l = std::min(c / (b.genInvMass(r, n) + 4e-4f / (h * h)), 900 * h * h);   // <= 900 N
    b.applyPositional(n * l, r);
    b.v *= 1 - std::min(3 * h, .5f);
    b.w *= 1 - std::min(3 * h, .5f);
  }
  if (grab->particle >= 0) {
    Particle& p = w.particles[grab->particle];
    Vec3 dd = target - p.x;
    float cc = length(dd);
    if (cc > 1e-5f) p.x += dd * (std::min(cc / (p.invMass + 2e-3f / (h * h)), 60 * h * h) * p.invMass / cc);
  }
}
}  // namespace irag
