// Localised damage on anatomical structures: bone, ligament, muscle, soft tissue.
#pragma once
#include "Events.h"
#include "Tissue.h"
namespace irag {

struct BoneState {
  float integrity = 1;      // cortical bone
  int fragment = -1;        // distal body after a fracture
};

class DamageSystem {
 public:
  Human* human = nullptr;
  SoftBody* tissue = nullptr;
  MuscleState* muscles = nullptr;
  BoneState bones[BONE_COUNT];
  int humanId = 0;

  void attach(Human& h, SoftBody* t, MuscleState* m, int id);
  // Reads contact loads and joint violations after a physics step.
  void update(World&, EventQueue&, float dt);
  // Direct trauma (projectile): energy in joules delivered to a bone.
  void boneEnergy(World&, EventQueue&, int bone, Vec3 point, float joules);
  // Nerve/tendon trauma of the muscles crossing a segment.
  void muscleTrauma(int bone, float amount);
  void fracture(World&, EventQueue&, int bone, Vec3 point);
  // -1 if the body is not part of this human.
  int boneOfBody(int body) const;

 private:
  float nerve[MUSCLE_COUNT] = {0};
  float jointCooldown[64] = {0};
  float timer = 0;
};
}  // namespace irag
