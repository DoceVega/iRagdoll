#include "World.h"
namespace irag {

Vec3 closestOnSegment(Vec3 p, Vec3 a, Vec3 b) {
  Vec3 d = b - a;
  float l = len2(d);
  return l < 1e-12f ? a : a + d * clampf(dot(p - a, d) / l, 0, 1);
}

void closestSegments(Vec3 p1, Vec3 q1, Vec3 p2, Vec3 q2, Vec3& c1, Vec3& c2) {
  Vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
  float a = len2(d1), e = len2(d2), f = dot(d2, r), s = 0, t = 0;
  if (a > 1e-12f && e > 1e-12f) {
    float c = dot(d1, r), b = dot(d1, d2), den = a * e - b * b;
    if (den > 1e-12f) s = clampf((b * f - c * e) / den, 0, 1);
    t = (b * s + f) / e;
    if (t < 0) { t = 0; s = clampf(-c / a, 0, 1); }
    else if (t > 1) { t = 1; s = clampf((b - c) / a, 0, 1); }
  } else if (a > 1e-12f) s = clampf(-dot(d1, r) / a, 0, 1);
  else if (e > 1e-12f) t = clampf(f / e, 0, 1);
  c1 = p1 + d1 * s;
  c2 = p2 + d2 * t;
}

void World::excludePair(int a, int b) { exclusions.push_back({std::min(a, b), std::max(a, b)}); }
bool World::excluded(int a, int b) const {
  auto k = std::make_pair(std::min(a, b), std::max(a, b));
  return std::find(exclusions.begin(), exclusions.end(), k) != exclusions.end();
}

// Once per frame: conservative candidate lists (bounding spheres swept by speed).
void World::broadphase(float dt) {
  bodyPairs.clear();
  particlePairs.clear();
  int n = (int)bodies.size();
  std::vector<Vec3> c(n);
  std::vector<float> r(n);
  for (int i = 0; i < n; i++) {
    const Body& b = bodies[i];
    c[i] = b.x;
    float reach = 0;
    for (int k = 0; k < b.shapes; k++)
      reach = std::max(reach, std::max(length(b.shape[k].a), length(b.shape[k].b)) + b.shape[k].r);
    r[i] = reach + b.fleshPad + length(b.v) * dt + .03f;
  }
  for (int i = 0; i < n; i++)
    for (int j = i + 1; j < n; j++) {
      const Body &a = bodies[i], &b = bodies[j];
      if (!a.enabled || !b.enabled || !a.collides || !b.collides) continue;
      if (sleeping(a.group) && sleeping(b.group)) continue;
      float rr = r[i] + r[j];
      if (useBroadphase && len2(c[i] - c[j]) > rr * rr) continue;
      if (excluded(i, j)) continue;
      bodyPairs.push_back({i, j});
    }
  // Particles only test against bodies of other groups (objects, other humans).
  for (int i = 0; i < n; i++) {
    const Body& b = bodies[i];
    if (!b.enabled || !b.collides || b.fleshPad > 0) continue;
    for (int p = 0; p < (int)particles.size(); p++) {
      const Particle& pt = particles[p];
      if (pt.group == b.group || pt.invMass == 0) continue;
      if (sleeping(pt.group) && sleeping(b.group)) continue;
      float rr = r[i] + pt.radius + length(pt.v) * dt;
      if (useBroadphase && len2(pt.x - c[i]) > rr * rr) continue;
      particlePairs.push_back({p, i});
    }
  }
  stats.bodyPairs = (int)bodyPairs.size();
  stats.particlePairs = (int)particlePairs.size();
}

void World::step(float dt, int substeps) {
  broadphase(dt);
  for (auto& b : bodies) b.floorImpulse = 0;
  for (auto& c : constraints)
    if (!sleeping(c->group)) c->prepare(*this, dt);
  float h = dt / substeps;
  float keep = std::exp(-h / loadTau);
  for (int s = 0; s < substeps; s++) {
    for (auto& b : bodies) {
      b.loadImpulse *= keep;
      if (!b.enabled || b.invMass == 0 || sleeping(b.group)) continue;
      b.v += gravity * h;
      b.xPrev = b.x;
      b.x += b.v * h;
      // Implicit gyroscopic torque (one Newton step), stable for slender bones.
      Vec3 wb = b.q.invRotate(b.w);
      Vec3 Iw = b.I * wb;
      Vec3 f = cross(wb, Iw) * h;
      Mat3 J = b.I + (skew(wb) * b.I - skew(Iw)) * h;
      wb -= J.inverse() * f;
      b.w = b.q.rotate(wb);
      b.qPrev = b.q;
      b.q.addRotation(b.w * h);
    }
    for (auto& p : particles) {
      if (p.invMass == 0 || sleeping(p.group)) continue;
      p.v += gravity * h;
      p.prev = p.x;
      p.x += p.v * h;
    }
    for (auto& c : constraints)
      if (!sleeping(c->group)) c->solve(*this, h);
    solveContacts(h);
    for (auto& b : bodies) {
      if (!b.enabled || b.invMass == 0 || sleeping(b.group)) continue;
      b.v = (b.x - b.xPrev) / h;
      Quat dq = b.q * b.qPrev.conj();
      float sg = dq.w >= 0 ? 2.f / h : -2.f / h;
      b.w = Vec3(dq.x, dq.y, dq.z) * sg;
      float sp = length(b.v), ws = length(b.w);
      if (sp > 60) b.v *= 60 / sp;          // safety clamps
      if (ws > 60) b.w *= 60 / ws;
    }
    for (auto& p : particles) {
      if (p.invMass == 0 || sleeping(p.group)) continue;
      p.v = (p.x - p.prev) / h;
      float sp = length(p.v);
      if (sp > 40) p.v *= 40 / sp;
    }
    solveVelocities(h);
    for (auto& c : constraints)
      if (!sleeping(c->group)) c->velocity(*this, h);
  }
  updateSleep(dt);
}

void World::solveContacts(float h) {
  contacts.clear();
  const float R = roomHalf;
  const Vec3 planeN[5] = {{0, 1, 0}, {1, 0, 0}, {-1, 0, 0}, {0, 0, 1}, {0, 0, -1}};
  const float planeD[5] = {0, -R, -R, -R, -R};   // dot(n,x) >= d

  // Rigid bodies against room planes (exact for capsules via end spheres).
  for (int i = 0; i < (int)bodies.size(); i++) {
    Body& b = bodies[i];
    if (!b.enabled || !b.collides || b.invMass == 0 || sleeping(b.group)) continue;
    // 1) Normal projection for every penetrating point of the compound shape.
    Vec3 loc[60];                   // contact points in the body frame
    int plane[60], count = 0;
    float total[5] = {0};
    size_t first = contacts.size();
    for (int sh = 0; sh < b.shapes; sh++) {
      const Capsule cap = b.shape[sh];
      bool sphere = len2(cap.a - cap.b) < 1e-10f;
      for (int e = 0; e < (sphere ? 1 : 2); e++)
        for (int k = 0; k < 5; k++) {
          Vec3 n = planeN[k];
          Vec3 c = b.toWorld(e ? cap.b : cap.a);
          float d = dot(n, c) - cap.r - planeD[k];
          if (d >= .0005f || count >= 60) continue;
          Vec3 r = c - n * cap.r - b.x;
          float vn = dot(b.velocityAt(r), n), l = 0;
          loc[count] = b.q.invRotate(r);
          if (d < 0) {
            l = -d / b.genInvMass(r, n);
            b.applyPositional(n * l, r);
          }
          total[k] += l;
          plane[count++] = k;
          contacts.push_back({i, -1, r, {}, n, vn, l, b.friction, b.restitution});
        }
    }
    // 2) Static friction with the load shared by all points touching a plane, so a
    // flat foot resists twisting instead of pivoting about its first contact.
    int per[5] = {0};
    for (int c = 0; c < count; c++) per[plane[c]]++;
    for (int it = 0; it < 2; it++)
      for (int c = 0; c < count; c++) {
        int k = plane[c];
        if (total[k] <= 0) continue;
        Vec3 n = planeN[k], r = b.q.rotate(loc[c]);
        Vec3 slip = (b.x + r) - (b.xPrev + b.qPrev.rotate(loc[c]));
        slip -= n * dot(slip, n);
        float sl = length(slip);
        if (sl < 1e-9f) continue;
        Vec3 t = slip / sl;
        float lt = std::min(sl / b.genInvMass(r, t), b.friction * total[k] / per[k]);
        b.applyPositional(-t * lt, r);
      }
    for (int c = 0; c < count; c++) contacts[first + c].lambda = per[plane[c]] ? total[plane[c]] / per[plane[c]] : 0;
    float sum = total[0] + total[1] + total[2] + total[3] + total[4];
    b.loadImpulse += sum / h;
    b.floorImpulse += total[0] / h;
  }

  // Capsule-capsule.
  for (auto& pr : bodyPairs) {
    Body &a = bodies[pr.first], &b = bodies[pr.second];
    bool self = a.group == b.group;
    for (int i = 0; i < a.shapes; i++)
      for (int j = 0; j < b.shapes; j++) {
        float ra = a.shape[i].r + (self ? a.fleshPad : 0), rb = b.shape[j].r + (self ? b.fleshPad : 0);
        Vec3 c1, c2;
        closestSegments(a.toWorld(a.shape[i].a), a.toWorld(a.shape[i].b), b.toWorld(b.shape[j].a), b.toWorld(b.shape[j].b), c1, c2);
        Vec3 d = c1 - c2;
        float dist = length(d), pen = ra + rb - dist;
        if (pen <= 0 || dist < 1e-6f) continue;
        if (sleeping(a.group)) wake(a.group);
        if (sleeping(b.group)) wake(b.group);
        Vec3 n = d / dist;
        Vec3 r1 = c1 - n * ra - a.x, r2 = c2 + n * rb - b.x;
        float vn = dot(a.velocityAt(r1) - b.velocityAt(r2), n);
        float w = a.genInvMass(r1, n) + b.genInvMass(r2, n);
        if (w <= 0) continue;
        // Self-contact is soft (flesh), external contact is rigid.
        float alpha = self ? 2e-6f / (h * h) : 0;
        float l = pen / (w + alpha);
        a.applyPositional(n * l, r1);
        b.applyPositional(-n * l, r2);
        if (!self) { a.loadImpulse += l / h; b.loadImpulse += l / h; }
        contacts.push_back({pr.first, pr.second, r1, r2, n, vn, l, std::sqrt(a.friction * b.friction),
                            self ? 0 : std::max(a.restitution, b.restitution)});
      }
  }

  // Soft particles against room planes.
  for (auto& p : particles) {
    if (p.invMass == 0 || sleeping(p.group)) continue;
    for (int k = 0; k < 5; k++) {
      Vec3 n = planeN[k];
      float d = dot(n, p.x) - p.radius - planeD[k];
      if (d >= 0) continue;
      p.x -= n * d;
      Vec3 slip = p.x - p.prev;
      slip -= n * dot(slip, n);
      float sl = length(slip);
      if (sl > 1e-9f) p.x -= slip * std::min(1.f, .8f * -d / sl);
      if (p.body >= 0) {
        bodies[p.body].loadImpulse += -d / (p.invMass * h);
        if (k == 0) bodies[p.body].floorImpulse += -d / (p.invMass * h);
      }
    }
  }

  // Soft particles against other groups' bodies (two-way momentum exchange).
  for (auto& pr : particlePairs) {
    Particle& p = particles[pr.first];
    Body& b = bodies[pr.second];
    for (int k = 0; k < b.shapes; k++) {
      Vec3 c = closestOnSegment(p.x, b.toWorld(b.shape[k].a), b.toWorld(b.shape[k].b));
      Vec3 d = p.x - c;
      float dist = length(d), pen = p.radius + b.shape[k].r - dist;
      if (pen <= 0 || dist < 1e-6f) continue;
      if (sleeping(p.group)) wake(p.group);
      Vec3 n = d / dist, r = c + n * b.shape[k].r - b.x;
      float wb = b.genInvMass(r, n), w = p.invMass + wb;
      if (w <= 0) continue;
      float l = pen / w;
      p.x += n * (l * p.invMass);
      b.applyPositional(-n * l, r);
      if (p.body >= 0) bodies[p.body].loadImpulse += l / h;
    }
  }
  stats.contacts = (int)contacts.size();
}

void World::solveVelocities(float h) {
  for (auto& c : contacts) {
    Body& a = bodies[c.a];
    Body* b = c.b >= 0 ? &bodies[c.b] : nullptr;
    Vec3 v = a.velocityAt(c.ra) - (b ? b->velocityAt(c.rb) : Vec3());
    float vn = dot(v, c.n);
    Vec3 vt = v - c.n * vn;
    float vtl = length(vt);
    Vec3 dv;
    if (vtl > 1e-6f) dv -= vt * (std::min(c.friction * c.lambda / h * (a.invMass + (b ? b->invMass : 0)), vtl) / vtl);
    float e = std::fabs(c.vnPre) < 2 * 9.81f * h ? 0 : c.restitution;
    // Near-contacts that carried no load must not glue the body to the plane.
    if (c.lambda > 0) dv += c.n * (std::max(-e * c.vnPre, 0.f) - vn);
    float l = length(dv);
    if (l < 1e-7f) continue;
    Vec3 n = dv / l;
    float w = a.genInvMass(c.ra, n) + (b ? b->genInvMass(c.rb, n) : 0);
    if (w <= 0) continue;
    a.applyImpulse(dv / w, c.ra);
    if (b) b->applyImpulse(-dv / w, c.rb);
  }
}

// Island sleeping on RMS speed, so one jittering tissue node cannot keep a body awake.
void World::updateSleep(float dt) {
  if (!useSleeping) return;
  std::vector<float> e(groups.size(), 0);
  std::vector<int> n(groups.size(), 0);
  for (auto& b : bodies)
    if (b.enabled && b.invMass > 0) { e[b.group] += len2(b.v) + .01f * len2(b.w); n[b.group]++; }
  for (auto& p : particles)
    if (p.invMass > 0) { e[p.group] += len2(p.v) * .25f; n[p.group]++; }
  for (size_t g = 0; g < groups.size(); g++) {
    Group& gr = groups[g];
    if (gr.asleep || !gr.canSleep || !n[g]) continue;
    gr.quiet = e[g] / n[g] < .0016f ? gr.quiet + dt : 0;
    if (gr.quiet > 1.f) {
      gr.asleep = true;
      for (auto& b : bodies) if (b.group == (int)g) { b.v = {}; b.w = {}; }
      for (auto& p : particles) if (p.group == (int)g) p.v = {};
    }
  }
}
}  // namespace irag
