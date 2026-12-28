// Simulation -> presentation messages (HUD, haptics, future AI).
#pragma once
#include <string>
#include <vector>
#include "Math.h"
namespace irag {
struct Event {
  enum Type { Shot, BulletHit, Fracture, Ligament, Explosion, Pickup, Throw } type;
  int human = -1, bone = -1;
  float magnitude = 0;
  Vec3 position;
};
struct EventQueue {
  std::vector<Event> items;
  void emit(Event e) { if (items.size() < 64) items.push_back(e); }
};
}  // namespace irag
