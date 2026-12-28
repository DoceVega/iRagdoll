#include "Damage.h"
namespace irag {
namespace {
// Approximate peak tolerable loads (N) for a healthy adult; order-of-magnitude
// values from impact biomechanics, not patient-specific. 0 = cannot fracture here.
const float kTolerance[BONE_COUNT] = {
    10000, 9000, 9000, 4500, 7000,
    3000, 4000, 3500, 0, 9000, 7500, 0,
    3000, 4000, 3500, 0, 9000, 7500, 0};
bool splittable(int b) {
  int k = b < 5 ? -1 : (b - 5) % 7;
  return k == 1 || k == 2 || k == 4 || k == 5;   // humerus, forearm, femur, tibia
}
}  // namespace

void DamageSystem::attach(Human& h, SoftBody* t, MuscleState* m, int id) {
  human = &h;
  tissue = t;
  muscles = m;
  humanId = id;
}

int DamageSystem::boneOfBody(int body) const {
  for (int i = 0; i < BONE_COUNT; i++)
    if (human->body[i] == body || bones[i].fragment == body) return i;
  return -1;
}

void DamageSystem::muscleTrauma(int bone, float a) {
  int side = bone >= CLAV_R, o = side * 7;
  auto hurt = [&](std::initializer_list<LimbMuscle> list) {
    for (LimbMuscle m : list) nerve[limbMuscle(side, m)] += a;
  };
  if (bone == ABDOMEN || bone == THORAX) { nerve[ERECTORS] += a * .5f; nerve[ABDOMINALS] += a * .5f; }
  else if (bone == NECK || bone == HEAD) { nerve[NECK_EXTENSORS] += a; nerve[NECK_FLEXORS] += a; }
  else if (bone == PELVIS) for (int k = 0; k < 2; k++) nerve[limbMuscle(k, GLUTEALS)] += a * .5f;
  else if (bone == UARM_L + o) hurt({BICEPS, TRICEPS, DELTOID});
  else if (bone == FARM_L + o || bone == HAND_L + o) hurt({FOREARM_M});
  else if (bone == THIGH_L + o) hurt({QUADRICEPS, HAMSTRINGS, GLUTEALS});
  else if (bone == SHANK_L + o || bone == FOOT_L + o) hurt({CALF, TIBIALIS});
}

void DamageSystem::boneEnergy(World& w, EventQueue& ev, int bone, Vec3 at, float joules) {
  if (bone < 0 || kTolerance[bone] == 0) return;
  bones[bone].integrity -= joules / 90.f;   // ~90 J breaks an intact long bone
  if (bones[bone].integrity <= 0) fracture(w, ev, bone, at);
}

void DamageSystem::update(World& w, EventQueue& ev, float dt) {
  for (int i = 0; i < BONE_COUNT; i++) {
    int ids[2] = {human->body[i], bones[i].fragment};
    for (int id : ids) {
      if (id < 0) continue;
      Body& b = w.bodies[id];
      float force = b.loadImpulse / w.loadTau;
      float tol = kTolerance[i] > 0 ? kTolerance[i] : 6000;
      if (force < .55f * tol) continue;
      float x = force / tol;
      muscleTrauma(i, (x - .55f) * .12f);
      tissue->damageSphere(w, b.x, .10f, (x - .55f) * .3f);
      if (kTolerance[i] > 0) {
        bones[i].integrity -= std::max(x - .75f, 0.f) * .6f + (x > 1.f ? 1.f : 0.f);
        if (bones[i].integrity <= 0) fracture(w, ev, i, b.x);
      }
      b.loadImpulse *= .3f;   // do not count one impact many times
    }
  }
  // Ligaments: joints forced far beyond their anatomical range.
  auto& js = human->joints->joints;
  for (size_t i = 0; i < js.size(); i++) {
    Joint& j = js[i];
    jointCooldown[i % 64] -= dt;
    float over = j.violation - .45f;
    j.violation = 0;
    if (over <= 0 || j.broken || j.ligament >= 1) continue;
    j.ligament = std::min(1.f, j.ligament + over * dt * 3);
    if (j.ligament > .25f && jointCooldown[i % 64] <= 0) {
      jointCooldown[i % 64] = 3;
      ev.emit({Event::Ligament, humanId, boneOfBody(j.child), j.ligament, w.bodies[j.child].x});
    }
  }
  // Tissue overload is checked at 20 Hz; muscle strength follows what survives.
  if ((timer += dt) >= .05f) {
    tissue->accumulateDamage(w, timer);
    timer = 0;
    float health[MUSCLE_COUNT];
    tissue->muscleHealth(health);
    for (int m = 0; m < MUSCLE_COUNT; m++) muscles->health[m] = std::max(0.f, health[m] - nerve[m]);
  }
}

// Splits the bone body into two fragments joined by a loose, toneless joint.
void DamageSystem::fracture(World& w, EventQueue& ev, int bone, Vec3 at) {
  bones[bone].integrity = 0;
  if (bones[bone].fragment >= 0) return;
  int ia = human->body[bone];
  muscleTrauma(bone, .45f);
  ev.emit({Event::Fracture, humanId, bone, 1, at});
  if (!splittable(bone)) return;   // recorded and impairing, but not split

  Body& a0 = w.bodies[ia];
  Vec3 pa = a0.toWorld(a0.shape[0].a), pb = a0.toWorld(a0.shape[0].b);
  Vec3 seg = pb - pa;
  float t = clampf(dot(at - pa, seg) / std::max(len2(seg), 1e-6f), .3f, .7f);
  Vec3 cut = pa + seg * t, axis = normalize(seg);
  float L = length(seg), m = a0.mass();

  Body a = a0, b = a0;
  auto shape = [&](Body& f, Vec3 p0, Vec3 p1, float frac) {
    f.x = f.xPrev = (p0 + p1) * .5f;
    float r = f.shape[0].r, len = L * frac + r, mm = m * frac;
    float It = mm * (3 * r * r + len * len) / 12, Il = mm * r * r * .5f;
    Vec3 ax = f.q.invRotate(axis);
    f.setMass(mm, Mat3::diag(It) + Mat3::outer(ax, ax) * (Il - It));
    f.shape[0].a = f.toLocal(p0);
    f.shape[0].b = f.toLocal(p1);
    f.v = a0.velocityAt(f.x - a0.x);
    f.loadImpulse = 0;
  };
  float gap = std::min(.025f, L * .1f);
  shape(a, pa, cut - axis * gap, t);
  shape(b, cut + axis * gap, pb, 1 - t);
  Body old = a0;
  w.bodies[ia] = a;
  int ib = w.addBody(b);
  bones[bone].fragment = ib;
  w.excludePair(ia, ib);
  // Inherit collision exclusions so fragments do not explode against neighbours.
  for (int i = 0; i < ib; i++)
    if (i != ia && w.excluded(ia, i)) w.excludePair(ib, i);

  auto distal = [&](Vec3 p) { return dot(p - cut, axis) > 0; };
  for (Joint& j : human->joints->joints) {
    auto move = [&](int& body, Vec3& r) {
      if (body != ia) return;
      Vec3 world = old.x + old.q.rotate(r);
      body = distal(world) ? ib : ia;
      r = w.bodies[body].toLocal(world);
    };
    move(j.parent, j.rp);
    move(j.child, j.rc);
  }
  Joint f;
  f.parent = ia;
  f.child = ib;
  f.childBone = bone;
  f.rp = w.bodies[ia].toLocal(cut);
  f.rc = w.bodies[ib].toLocal(cut);
  f.lo = {-.7f, -.5f, -.7f};
  f.hi = {.7f, .5f, .7f};
  f.damping = 1.5f;
  f.broken = true;
  human->joints->joints.push_back(f);

  for (auto& an : tissue->anchors) {
    auto move = [&](int& body, Vec3& local) {
      if (body != ia) return;
      Vec3 world = old.toWorld(local);
      body = distal(world) ? ib : ia;
      local = w.bodies[body].toLocal(world);
    };
    move(an.bodyA, an.la);
    move(an.bodyB, an.lb);
  }
  for (size_t n = 0; n < tissue->noSelf.size(); n++)
    if (ib < 64 && (tissue->noSelf[n] >> ia & 1)) tissue->noSelf[n] |= 1ull << ib;
  for (int n : tissue->nodes) {
    Particle& p = w.particles[n];
    if (p.body == ia && distal(p.x)) p.body = ib;
  }
  tissue->damageSphere(w, cut, .09f, .6f);
  w.wake(human->group);
}
}  // namespace irag
