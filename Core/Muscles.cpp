#include "Muscles.h"
namespace irag {
namespace {
struct Action { int muscle; int bone; int axis; int sign; float nm; };

const std::vector<Action>& actions() {
  static const std::vector<Action> table = [] {
    std::vector<Action> t;
    auto both = [&](int m, int bone, int axis, float nm) {
      t.push_back({m, bone, axis, 1, nm});
      t.push_back({m, bone, axis, -1, nm});
    };
    for (int bone : {ABDOMEN, THORAX}) {
      t.push_back({ABDOMINALS, bone, 0, 1, 220});
      t.push_back({ERECTORS, bone, 0, -1, 380});
      t.push_back({OBLIQUE_L, bone, 2, -1, 200});
      t.push_back({OBLIQUE_R, bone, 2, 1, 200});
      both(OBLIQUE_L, bone, 1, 80);
      both(OBLIQUE_R, bone, 1, 80);
    }
    for (int bone : {NECK, HEAD}) {
      t.push_back({NECK_FLEXORS, bone, 0, 1, 30});
      t.push_back({NECK_EXTENSORS, bone, 0, -1, 50});
      for (int axis : {1, 2}) { both(NECK_FLEXORS, bone, axis, 15); both(NECK_EXTENSORS, bone, axis, 15); }
    }
    for (int side = 0; side < 2; side++) {
      int o = side * 7, out = side ? -1 : 1;   // abduction direction about z
      auto M = [&](LimbMuscle m) { return limbMuscle(side, m); };
      for (int axis : {0, 1, 2}) { both(UPPER_BACK, CLAV_L + o, axis, 40); both(PECTORALS, CLAV_L + o, axis, 30); }
      int u = UARM_L + o;
      t.push_back({M(DELTOID), u, 2, out, 70});
      t.push_back({M(DELTOID), u, 0, -1, 40});
      t.push_back({PECTORALS, u, 0, -1, 50});
      t.push_back({PECTORALS, u, 2, -out, 60});
      t.push_back({UPPER_BACK, u, 0, 1, 70});
      t.push_back({UPPER_BACK, u, 2, -out, 40});
      both(M(DELTOID), u, 1, 25);
      t.push_back({M(BICEPS), FARM_L + o, 0, -1, 70});
      t.push_back({M(TRICEPS), FARM_L + o, 0, 1, 60});
      both(M(FOREARM_M), FARM_L + o, 1, 10);
      for (int axis : {0, 1, 2}) both(M(FOREARM_M), HAND_L + o, axis, 12);
      int th = THIGH_L + o;
      t.push_back({M(HIP_FLEXORS), th, 0, -1, 180});
      t.push_back({M(GLUTEALS), th, 0, 1, 240});
      t.push_back({M(HAMSTRINGS), th, 0, 1, 90});
      t.push_back({M(QUADRICEPS), th, 0, -1, 50});
      t.push_back({M(ABDUCTORS), th, 2, out, 190});
      t.push_back({M(ADDUCTORS), th, 2, -out, 160});
      both(M(GLUTEALS), th, 1, 60);
      both(M(ADDUCTORS), th, 1, 40);
      int sh = SHANK_L + o;
      t.push_back({M(QUADRICEPS), sh, 0, -1, 280});
      t.push_back({M(HAMSTRINGS), sh, 0, 1, 130});
      t.push_back({M(CALF), sh, 0, 1, 30});
      for (int axis : {1, 2}) { both(M(QUADRICEPS), sh, axis, 60); both(M(HAMSTRINGS), sh, axis, 60); }
      int ft = FOOT_L + o;
      t.push_back({M(CALF), ft, 0, 1, 190});
      t.push_back({M(TIBIALIS), ft, 0, -1, 70});
      for (int axis : {1, 2}) { both(M(CALF), ft, axis, 50); both(M(TIBIALIS), ft, axis, 40); }
    }
    return t;
  }();
  return table;
}
}  // namespace

void applyStrength(Human& h, const MuscleState& s, float scale) {
  Vec3 pos[BONE_COUNT], neg[BONE_COUNT];
  for (const Action& a : actions()) {
    float hp = s.health[a.muscle];
    (a.sign > 0 ? pos : neg)[a.bone][a.axis] += a.nm * hp * hp * scale;
  }
  for (Joint& j : h.joints->joints) {
    if (j.broken) continue;
    float lig = 1 - .9f * j.ligament;
    j.maxPos = pos[j.childBone] * lig;
    j.maxNeg = neg[j.childBone] * lig;
  }
}

void updateActivation(const Human& h, MuscleState& s, float dt) {
  float want[MUSCLE_COUNT] = {0};
  const Joint* byBone[BONE_COUNT] = {nullptr};
  for (const Joint& j : h.joints->joints)
    if (!j.broken) byBone[j.childBone] = &j;
  for (const Action& a : actions()) {
    const Joint* j = byBone[a.bone];
    if (!j) continue;
    float t = j->torque[a.axis] * a.sign;
    float cap = (a.sign > 0 ? j->maxPos : j->maxNeg)[a.axis];
    if (t > 0 && cap > 1) want[a.muscle] = std::max(want[a.muscle], std::min(t / cap, 1.f));
  }
  float k = std::min(dt / .05f, 1.f);   // activation dynamics, ~50 ms
  for (int m = 0; m < MUSCLE_COUNT; m++) s.activation[m] += (want[m] * s.health[m] - s.activation[m]) * k;
}
}  // namespace irag
