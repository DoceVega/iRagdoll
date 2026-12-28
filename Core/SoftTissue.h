// Deformable flesh: layered tetrahedral shell around the skeleton.
// Elasticity: stable Neo-Hookean as XPBD constraints (Macklin & Mueller 2021)
// on linear tetrahedra, plus a mass-spring skin membrane and two-way bone anchors.
#pragma once
#include <cstdint>
#include "Anatomy.h"
namespace irag {

struct SoftTissue : ConstraintSet {
  struct Tet { int i[4]; Mat3 Qm; float vol, mu, lambda, damage; };
  struct Spring { int a, b; float rest, compliance; };
  struct Anchor { int p, bodyA, bodyB; Vec3 la, lb; float wB; };
  struct Tri { int a, b, c; };

  std::vector<Tet> tets;
  std::vector<Spring> springs;      // skin membrane
  std::vector<Anchor> anchors;      // deep layer -> bone(s)
  std::vector<std::pair<int, int>> dampers;  // outer node, deep node
  std::vector<Tri> surface;
  std::vector<int> nodes;           // world particle indices owned by this mesh
  std::vector<float> nodeArea;      // skin area per node (0 for inner nodes)
  std::vector<Vec3> normals;        // per node, refreshed by updateNormals()
  float damping = 18.f;             // tissue viscosity (1/s)

  void solve(World&, float h) override;
  void velocity(World&, float h) override;
  void updateNormals(const World&);
  // Softens and plastically deforms overstrained elements.
  void accumulateDamage(World&, float dt);
  void damageSphere(World&, Vec3 centre, float radius, float amount);
  float volume(const World&) const;
};

// Meshes the body around the skeleton and moves part of each segment's mass
// (and the matching inertia) from the bone body into the tissue nodes.
SoftTissue* buildSoftTissue(World&, Human&);
}  // namespace irag
