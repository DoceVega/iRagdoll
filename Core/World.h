// Generic XPBD physics world: rigid bodies + particles in one solver.
// Knows nothing about anatomy, items or rendering.
// Method: Mueller et al. 2020, "Detailed rigid body simulation with XPBD",
// with "small steps" (Macklin et al. 2019): many substeps, one iteration each.
#pragma once
#include <memory>
#include <vector>
#include "Vec.h"
namespace irag {

struct Capsule { Vec3 a, b; float r = .05f; };   // body frame; a==b is a sphere

struct Body {
  Vec3 x, xPrev, v, w;              // COM, linear and angular velocity (world)
  Quat q, qPrev;
  float invMass = 0;
  Mat3 I, invI;                     // inertia tensor, body frame
  Capsule shape[6];                 // compound collision geometry
  int shapes = 0;
  float fleshPad = 0;               // extra radius for self-collision
  float friction = .6f, restitution = .1f;
  int group = 0;                    // one island per group
  bool enabled = true, collides = true;
  float loadImpulse = 0;            // leaky integral of contact impulse (N*s)
  float floorImpulse = 0;           // ground reaction impulse during the last step
  void addShape(Vec3 a, Vec3 b, float r) { if (shapes < 6) shape[shapes++] = {a, b, r}; }

  Vec3 toWorld(Vec3 local) const { return x + q.rotate(local); }
  Vec3 toLocal(Vec3 world) const { return q.invRotate(world - x); }
  Vec3 applyInvI(Vec3 v_) const { return q.rotate(invI * q.invRotate(v_)); }
  Vec3 velocityAt(Vec3 r) const { return v + cross(w, r); }
  // Generalised inverse mass for a unit impulse n applied at offset r.
  float genInvMass(Vec3 r, Vec3 n) const {
    Vec3 rn = cross(r, n);
    return invMass + dot(rn, applyInvI(rn));
  }
  void applyPositional(Vec3 p, Vec3 r) {
    x += p * invMass;
    q.addRotation(applyInvI(cross(r, p)));
  }
  void applyImpulse(Vec3 p, Vec3 r) {
    v += p * invMass;
    w += applyInvI(cross(r, p));
  }
  void setMass(float m, const Mat3& inertia) {
    invMass = m > 0 ? 1.f / m : 0;
    I = inertia;
    invI = inertia.inverse();
  }
  float mass() const { return invMass > 0 ? 1.f / invMass : 0; }
};

struct Particle {
  Vec3 x, prev, v;
  float invMass = 0, radius = .015f;
  float damage = 0;                 // 0..1, set by the damage system
  int body = -1;                    // bone that receives contact load
  int group = 0;
};

class World;
// Anything that constrains bodies/particles plugs in through this.
struct ConstraintSet {
  int group = 0;
  virtual ~ConstraintSet() = default;
  virtual void prepare(World&, float) {}       // once per step
  virtual void solve(World&, float h) = 0;
  virtual void velocity(World&, float) {}
};

struct Group {
  bool asleep = false, canSleep = true;
  float quiet = 0;
};

class World {
 public:
  std::vector<Body> bodies;
  std::vector<Particle> particles;
  std::vector<Group> groups;
  std::vector<std::unique_ptr<ConstraintSet>> constraints;
  Vec3 gravity{0, -9.81f, 0};
  float roomHalf = 4.f;
  bool useBroadphase = true, useSleeping = true;
  float loadTau = .010f;            // contact load window (s)

  int addGroup() { groups.push_back({}); return (int)groups.size() - 1; }
  int addBody(const Body& b) { bodies.push_back(b); return (int)bodies.size() - 1; }
  int addParticle(const Particle& p) { particles.push_back(p); return (int)particles.size() - 1; }
  void excludePair(int a, int b);
  bool excluded(int a, int b) const;
  void wake(int group) { groups[group].asleep = false; groups[group].quiet = 0; }
  void step(float dt, int substeps);

  struct Stats { int bodyPairs = 0, particlePairs = 0, contacts = 0; } stats;

 private:
  struct Contact {                  // rigid contact kept for the velocity pass
    int a, b;
    Vec3 ra, rb, n;
    float vnPre, lambda, friction, restitution;
  };
  std::vector<std::pair<int, int>> bodyPairs, particlePairs, exclusions;
  std::vector<Contact> contacts;
  void broadphase(float dt);
  void solveContacts(float h);
  void solveVelocities(float h);
  void updateSleep(float dt);
  bool sleeping(int g) const { return groups[g].asleep; }
};

// Closest points between segments p1-q1 and p2-q2 (Ericson, RTCD 5.1.9).
void closestSegments(Vec3 p1, Vec3 q1, Vec3 p2, Vec3 q2, Vec3& c1, Vec3& c2);
Vec3 closestOnSegment(Vec3 p, Vec3 a, Vec3 b);
}  // namespace irag
