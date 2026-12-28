// First-person kinematic controller.
#pragma once
#include "World.h"
namespace irag {
struct Player {
  Vec3 pos{0, 0, 2.4f};
  float yaw = 0, pitch = -.25f;     // yaw 0 looks toward -Z
  float eyeHeight = 1.65f, radius = .22f, speed = 1.8f;
  float moveX = 0, moveZ = 0;       // stick input: right, forward

  Vec3 eye() const { return pos + Vec3(0, eyeHeight, 0); }
  Vec3 forward() const {
    return {std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch)};
  }
  Vec3 right() const { return {std::cos(yaw), 0, std::sin(yaw)}; }
  Vec3 up() const { return cross(right(), forward()); }
  void look(float dyaw, float dpitch) {
    yaw += dyaw;
    pitch = clampf(pitch + dpitch, -1.45f, 1.45f);
  }
  void update(const World& w, float dt) {
    Vec3 f(std::sin(yaw), 0, -std::cos(yaw));
    Vec3 d = f * moveZ + right() * moveX;
    float l = length(d);
    if (l > 1) d *= 1 / l;
    pos += d * (speed * dt);
    // Do not walk through bones.
    for (const Body& b : w.bodies) {
      if (!b.enabled || !b.collides || b.invMass == 0) continue;
      for (int k = 0; k < b.shapes; k++) {
        Vec3 c = closestOnSegment(Vec3(pos.x, clampf(b.x.y, .1f, eyeHeight), pos.z), b.toWorld(b.shape[k].a), b.toWorld(b.shape[k].b));
        Vec3 o(pos.x - c.x, 0, pos.z - c.z);
        float m = length(o), need = radius + b.shape[k].r;
        if (m < need && m > 1e-4f && b.mass() > 1) pos += o * ((need - m) / m);
      }
    }
    float lim = w.roomHalf - radius;
    pos.x = clampf(pos.x, -lim, lim);
    pos.z = clampf(pos.z, -lim, lim);
  }
};
}  // namespace irag
