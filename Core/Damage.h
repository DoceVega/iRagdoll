// Localised damage on anatomical structures: bone, ligament, muscle, soft tissue.
#pragma once
#include "Events.h"
#include "SoftTissue.h"
namespace irag {

struct BoneState {
  float integrity = 1;      // cortical bone
  float muscle = 1;         // muscle function of the segment
  int fragment = -1;        // distal body after a fracture
};

class DamageSystem {
 public:
  Human* human = nullptr;
  SoftTissue* tissue = nullptr;
  BoneState bones[BONE_COUNT];
  int humanId = 0;

  void attach(Human& h, SoftTissue* t, int id);
  // Reads contact loads and joint violations after a physics step.
  void update(World&, EventQueue&, float dt);
  // Direct trauma (projectile): energy in joules delivered to a bone.
  void boneEnergy(World&, EventQueue&, int bone, Vec3 point, float joules);
  void muscleTrauma(int bone, float amount);
  void fracture(World&, EventQueue&, int bone, Vec3 point);
  // -1 if the body is not part of this human.
  int boneOfBody(int body) const;

 private:
  void refreshImpairment(World&);
  float jointCooldown[64] = {0};
};
}  // namespace irag
