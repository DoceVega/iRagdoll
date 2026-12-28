// Muscle groups: which joint torques each one can produce, and how much.
// Volumetric muscle tissue is tagged with these ids, so damage to the tissue
// removes strength from exactly the directions that muscle serves.
#pragma once
#include "Anatomy.h"
namespace irag {

enum AxialMuscle { NECK_FLEXORS, NECK_EXTENSORS, PECTORALS, UPPER_BACK, ABDOMINALS,
                   OBLIQUE_L, OBLIQUE_R, ERECTORS, AXIAL_MUSCLES };
enum LimbMuscle { DELTOID, BICEPS, TRICEPS, FOREARM_M, GLUTEALS, HIP_FLEXORS, ABDUCTORS,
                  ADDUCTORS, QUADRICEPS, HAMSTRINGS, CALF, TIBIALIS, LIMB_MUSCLES };
constexpr int MUSCLE_COUNT = AXIAL_MUSCLES + 2 * LIMB_MUSCLES;
inline int limbMuscle(int side, LimbMuscle m) { return AXIAL_MUSCLES + side * LIMB_MUSCLES + m; }

struct MuscleState {
  float health[MUSCLE_COUNT];       // 0..1
  float activation[MUSCLE_COUNT];   // 0..1, derived from motor torque demand
  MuscleState() { for (int i = 0; i < MUSCLE_COUNT; i++) { health[i] = 1; activation[i] = 0; } }
};

// Fills each joint's directional torque limits from muscle health.
void applyStrength(Human&, const MuscleState&, float scale);
// Activation = demanded torque / available torque in that direction.
void updateActivation(const Human&, MuscleState&, float dt);
}  // namespace irag
