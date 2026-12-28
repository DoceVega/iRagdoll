// Human skeleton: segments, anthropometry, compound bone geometry and joints.
#pragma once
#include "World.h"
namespace irag {

enum Bone {
  PELVIS, ABDOMEN, THORAX, NECK, HEAD,
  CLAV_L, UARM_L, FARM_L, HAND_L, THIGH_L, SHANK_L, FOOT_L,
  CLAV_R, UARM_R, FARM_R, HAND_R, THIGH_R, SHANK_R, FOOT_R, BONE_COUNT
};
extern const char* const kBoneNames[BONE_COUNT];

// All frames coincide with world axes in the rest pose, so a joint's x/y/z are
// flexion / axial twist / abduction about the parent's axes.
struct Joint {
  int parent, child;                // world body indices
  int childBone = -1;               // anatomical joint identity
  Vec3 rp, rc;                      // anchor in parent / child frame
  Vec3 lo, hi;                      // limits (rad)
  float damping = 1;                // passive viscous damping (Nms/rad)
  // Written by the motor system, zero when passive.
  Vec3 target;                      // desired relative rotation vector
  float stiffness = 0, motorDamping = 0;
  bool planted = false;             // child is held by the ground (see Motor)
  Vec3 maxPos, maxNeg;              // torque available about +axis / -axis (Nm)
  Vec3 torque;                      // applied motor torque, low-passed (Nm)
  float ligament = 0;               // 0..1 damage: laxity
  float violation = 0;              // worst limit violation since last read (rad)
  bool broken = false;              // true for fracture "joints"
};

// XPBD ball joint: swing-twist limits plus a torque-limited servo per axis.
struct JointSet : ConstraintSet {
  std::vector<Joint> joints;
  void solve(World&, float h) override;
  void velocity(World&, float h) override;
};

struct Human {
  int group = 0;
  int body[BONE_COUNT];             // proximal fragment of each segment
  Vec3 prox[BONE_COUNT], dist[BONE_COUNT];   // rest-pose bone ends (world)
  float segMass[BONE_COUNT];
  float boneRadius[BONE_COUNT];     // cortical bone, for projectile tests
  JointSet* joints = nullptr;
};

// Builds the skeleton standing at `origin`, facing +Z.
Human buildSkeleton(World&, Vec3 origin, float totalMass = 75.f);
}  // namespace irag
