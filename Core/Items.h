// Usable items and the inventory. New items: subclass Item, add in Simulation().
#pragma once
#include <memory>
#include "World.h"
namespace irag {
struct Simulation;

class Item {
 public:
  virtual ~Item() = default;
  virtual const char* name() const = 0;
  virtual bool available() const { return true; }
  virtual void use(Simulation&) {}
  virtual void update(Simulation&, float) {}
  virtual void reset(Simulation&) {}
  // World body that can be picked up again, or -1.
  virtual int pickupBody() const { return -1; }
  virtual void pickUp(Simulation&) {}
  int group = -1;
};

struct Handgun : Item {
  const char* name() const override { return "Handgun"; }
  void use(Simulation&) override;
  void update(Simulation&, float dt) override { cooldown -= dt; recoil *= std::exp(-dt * 14); flash -= dt; }
  float cooldown = 0, recoil = 0, flash = 0;
  int shots = 0;
  // 9x19 mm FMJ.
  static constexpr float kMass = .008f, kSpeed = 360.f;
  Vec3 traceStart, traceEnd;
};

// A dynamic sphere that is either stowed or loose in the world.
struct Throwable : Item {
  Throwable(Simulation&, const char* label, float mass, float radius, float speed, float fuse);
  const char* name() const override { return label; }
  bool available() const override { return !loose; }
  void use(Simulation&) override;
  void update(Simulation&, float dt) override;
  void reset(Simulation&) override;
  int pickupBody() const override { return loose && fuse == 0 ? body : -1; }
  void pickUp(Simulation& s) override { reset(s); }
  const char* label;
  int body;
  float speed, fuse, timer = 0;
  bool loose = false;
};

struct Inventory {
  std::vector<std::unique_ptr<Item>> items;
  int current = 0;
  Item& selected() { return *items[current]; }
  void select(int i) { if (i >= 0 && i < (int)items.size()) current = i; }
};

// Drags a bone (and pinches the skin) toward a point held in front of the player.
struct Grab {
  int body = -1, particle = -1;
  Vec3 local;
  float distance = 1;
  bool active() const { return body >= 0; }
  void release() { body = particle = -1; }
};
struct GrabConstraint : ConstraintSet {
  Grab* grab = nullptr;
  Vec3 target;
  void solve(World&, float h) override;
};

// Ray/geometry queries used by the handgun and grabbing.
struct RayHit {
  float t = 1e9f;
  int body = -1, particle = -1;
  Vec3 point;
};
RayHit raycastBodies(const World&, Vec3 origin, Vec3 dir, float maxT);
}  // namespace irag
