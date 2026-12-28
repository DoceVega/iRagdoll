// Physical motor system (not AI): posture servos plus inverted-pendulum balance
// feedback. It only writes joint targets and torque limits; all motion comes from
// those internal torques and ground contact. No force is ever applied to the root.
#pragma once
#include "Muscles.h"
namespace irag {

struct Motor {
  enum State { Standing, Fallen, Off };
  bool enabled = true;
  State state = Standing;
  Vec3 com, comVel, capture;        // whole-body COM and capture point
  float load[2] = {0, 0};           // ground force under each leg (N)
  float error = 0;                  // capture point distance from target (m)

  void update(World&, Human&, const std::vector<int>& nodes, MuscleState&, float dt);
};
}  // namespace irag
