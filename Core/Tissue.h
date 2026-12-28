// Layered deformable body around the skeleton.
//   muscle: tetrahedra with fibre direction and activation   (volumetric)
//   fat:    softer viscoelastic tetrahedra                    (volumetric)
//   skin:   strain-stiffening membrane that can rupture       (surface)
// Elasticity is stable Neo-Hookean XPBD (Macklin & Mueller 2021), solved four
// independent tetrahedra at a time with SIMD.
#pragma once
#include <cstdint>
#include "Materials.h"
#include "Muscles.h"
namespace irag {

struct SoftBody : ConstraintSet {
  struct Tet {
    int i[4];
    int muscle;                     // -1: not contractile
    float vol, mu, lambda, stiffening, retardation;
    Mat3 Qm;                        // inverse rest edge matrix
    Vec3 fibre;                     // rest-space direction
    float damage = 0;
    int batch = 0, lane = 0;
  };
#if defined(__GNUC__)
  typedef float F4 __attribute__((vector_size(16)));
#endif
  struct Batch {                    // structure-of-arrays, one lane per tet
    int v[4][4];
    F4 w[4], qm[9], c[4], alphaD, alphaH, gamma0, stiffening, tauRate, fibreVol, tetIndex, alive;
  };
  struct Spring { int a, b; float rest; bool bend, broken; };
  struct Anchor { int p, bodyA, bodyB; Vec3 la, lb; float wB; bool broken; };
  struct Face { int v[3]; int under[3]; int spring[3]; };   // skin triangle + muscle surface below
  struct SelfPair { int node, body; };

  std::vector<Tet> tets;
  std::vector<Batch> batches;
  std::vector<Spring> springs;
  std::vector<Anchor> anchors;
  std::vector<std::pair<int, int>> dampers;   // node, node below
  std::vector<Face> faces;
  std::vector<int> nodes;                     // world particle ids (contiguous)
  std::vector<uint8_t> layer;                 // 0 bone surface, 1 muscle surface, 2 skin
  std::vector<uint64_t> noSelf;               // per node: bone bodies it may overlap
  std::vector<float> nodeArea;
  std::vector<int> nodeMuscle;               // muscle under a surface node, or -1
  std::vector<Vec3> normals, underNormals;
  std::vector<SelfPair> selfPairs;
  const MuscleState* muscles = nullptr;
  FibreMaterial fibre;
  SkinMaterial skin;
  int firstBody = 0, lastBody = 0;            // bone bodies for self-collision
  int dummy = -1;                             // pads incomplete SIMD batches
  bool simd = true;
  int torn = 0, dead = 0;

  void buildBatches(World&);
  void prepare(World&, float dt) override;
  void solve(World&, float h) override;
  void velocity(World&, float h) override;

  int base() const { return nodes.empty() ? 0 : nodes[0]; }
  bool faceIntact(const Face&, const World&) const;
  bool underIntact(const Face&, const World&) const;
  void updateNormals(const World&);
  void accumulateDamage(World&, float dt);    // overload softens, ruptures, dents
  void damageSphere(World&, Vec3 centre, float radius, float amount);
  void puncture(World&, Vec3 point, float radius);   // cuts skin springs
  void muscleHealth(float* out) const;        // volume-weighted, per muscle
  float volume(const World&) const;

 private:
  void solveTetScalar(World&, const Tet&, float h);
  void solveBatch(World&, const Batch&, float h);
  void setDamage(World&, Tet&, float d);
};

// Meshes the body around the skeleton and moves part of each segment's mass
// (and the matching inertia) from the bone body into the tissue nodes.
SoftBody* buildSoftBody(World&, Human&);
}  // namespace irag
