// Human skeleton: segments, anthropometry and anatomical joints.
#pragma once
#include <string>
#include "World.h"
namespace irag {

enum Bone {
  PELVIS, ABDOMEN, THORAX, NECK, HEAD,
  CLAV_L, UARM_L, FARM_L, HAND_L, THIGH_L, SHANK_L, FOOT_L,
  CLAV_R, UARM_R, FARM_R, HAND_R, THIGH_R, SHANK_R, FOOT_R, BONE_COUNT
};
extern const char* const kBoneNames[BONE_COUNT];

struct Joint {
  int parent, child;                // world body indices
  Vec3 rp, rc;                      // anchor in parent / child frame
  Vec3 lo, hi;                      // limits: x flexion, y twist, z abduction (rad)
  float toneK = 0, toneMax = 0;     // muscle stiffness (Nm/rad) and torque limit (Nm)
  float damping = 1;                // passive viscous damping (Nms/rad)
  float health = 1;                 // muscle drive multiplier (impairment)
  float ligament = 0;               // 0..1 damage: laxity
  float violation = 0;              // worst limit violation since last read (rad)
  bool broken = false;              // true for fracture "joints"
};

// XPBD ball joint with swing-twist limits and torque-limited postural drive.
struct JointSet : ConstraintSet {
  std::vector<Joint> joints;
  void solve(World&, float h) override;
  void velocity(World&, float h) override;
};

// Unilateral harness rope for the test rig (can be cut).
struct Tether : ConstraintSet {
  int body = -1;
  Vec3 local, anchor;
  float length = 0;
  bool active = true;
  void solve(World&, float h) override;
};

struct Human {
  int group = 0;
  int body[BONE_COUNT];             // proximal fragment of each segment
  Vec3 prox[BONE_COUNT], dist[BONE_COUNT];   // rest-pose bone ends (world)
  float segMass[BONE_COUNT];
  float boneRadius[BONE_COUNT];     // cortical bone, for projectile tests
  JointSet* joints = nullptr;
  Tether* tether = nullptr;
};

// Builds the skeleton standing at `origin`, facing +Z.
Human buildSkeleton(World&, Vec3 origin, float totalMass = 75.f);
}  // namespace irag
