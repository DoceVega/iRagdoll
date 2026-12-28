// Turns simulation state into a flat triangle stream. No graphics API here.
#pragma once
#include "Simulation.h"
namespace irag {
struct Vertex { float px, py, pz, nx, ny, nz, r, g, b; };

struct FrameMesh {
  std::vector<Vertex> verts;
  // Ranges: [0, shadowStart) static+dynamic, [shadowStart, viewStart) casts a
  // planar shadow (also drawn lit), [viewStart, end) first-person view model.
  int shadowStart = 0, viewStart = 0;
  float viewProj[16];
};

// view: 0 skin, 1 muscle layer, 2 skeleton.
void buildFrame(Simulation&, FrameMesh&, float aspect, int view);
}  // namespace irag
