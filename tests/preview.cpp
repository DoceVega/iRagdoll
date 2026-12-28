// Software rasteriser for the app's triangle stream: lets the look be checked without a GPU.
#include <cstdio>
#include <string>
#include "../Core/MeshBuilder.h"
using namespace irag;

static void render(Simulation& s, bool xray, const std::string& path) {
  const int W = 667, H = 375;
  FrameMesh m;
  buildFrame(s, m, float(W) / H, xray);
  std::vector<float> z(W * H, 1e9f);
  std::vector<unsigned char> img(W * H * 3, 0);
  Vec3 L = normalize({.35f, .85f, .45f});
  const float* M = m.viewProj;
  for (size_t i = 0; i + 2 < m.verts.size(); i += 3) {
    if ((int)i == m.viewStart) std::fill(z.begin(), z.end(), 1e9f);
    struct C { float x, y, z, w; Vec3 n, c; } poly[4], in[3];
    for (int k = 0; k < 3; k++) {
      const Vertex& v = m.verts[i + k];
      auto row = [&](int r) { return M[r] * v.px + M[4 + r] * v.py + M[8 + r] * v.pz + M[12 + r]; };
      in[k] = {row(0), row(1), row(2), row(3), {v.nx, v.ny, v.nz}, {v.r, v.g, v.b}};
    }
    int n = 0;     // clip against the near plane
    for (int k = 0; k < 3; k++) {
      C a = in[k], b = in[(k + 1) % 3];
      if (a.w > .05f) poly[n++] = a;
      if ((a.w > .05f) != (b.w > .05f)) {
        float t = (.05f - a.w) / (b.w - a.w);
        poly[n++] = {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, .05f,
                     lerp(a.n, b.n, t), lerp(a.c, b.c, t)};
      }
    }
    for (int f = 1; f + 1 < n; f++) {
      C v[3] = {poly[0], poly[f], poly[f + 1]};
      float sx[3], sy[3];
      for (int k = 0; k < 3; k++) { sx[k] = (v[k].x / v[k].w * .5f + .5f) * W; sy[k] = (.5f - v[k].y / v[k].w * .5f) * H; }
      float area = (sx[1] - sx[0]) * (sy[2] - sy[0]) - (sx[2] - sx[0]) * (sy[1] - sy[0]);
      if (std::fabs(area) < 1e-6f) continue;
      int x0 = std::max(0, (int)std::min({sx[0], sx[1], sx[2]})), x1 = std::min(W - 1, (int)std::max({sx[0], sx[1], sx[2]}) + 1);
      int y0 = std::max(0, (int)std::min({sy[0], sy[1], sy[2]})), y1 = std::min(H - 1, (int)std::max({sy[0], sy[1], sy[2]}) + 1);
      for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) {
          float px = x + .5f, py = y + .5f;
          float b0 = ((sx[1] - px) * (sy[2] - py) - (sx[2] - px) * (sy[1] - py)) / area;
          float b1 = ((sx[2] - px) * (sy[0] - py) - (sx[0] - px) * (sy[2] - py)) / area;
          float b2 = 1 - b0 - b1;
          if (b0 < 0 || b1 < 0 || b2 < 0) continue;
          float depth = b0 * v[0].z / v[0].w + b1 * v[1].z / v[1].w + b2 * v[2].z / v[2].w;
          if (depth >= z[y * W + x]) continue;
          z[y * W + x] = depth;
          Vec3 nn = normalize(v[0].n * b0 + v[1].n * b1 + v[2].n * b2);
          Vec3 c = (v[0].c * b0 + v[1].c * b1 + v[2].c * b2) * (.45f + .15f * nn.y + .5f * std::max(0.f, dot(nn, L)));
          img[(y * W + x) * 3] = (unsigned char)clampf(c.x * 255, 0, 255);
          img[(y * W + x) * 3 + 1] = (unsigned char)clampf(c.y * 255, 0, 255);
          img[(y * W + x) * 3 + 2] = (unsigned char)clampf(c.z * 255, 0, 255);
        }
    }
  }
  FILE* f = fopen(path.c_str(), "wb");
  fprintf(f, "P6\n%d %d\n255\n", W, H);
  fwrite(img.data(), 1, img.size(), f);
  fclose(f);
}

int main() {
  Simulation s;
  auto run = [&](float t) { for (int i = 0; i < t * 60; i++) s.tick(); };
  run(1); render(s, false, "build/a.ppm"); render(s, true, "build/b.ppm");
  s.npcs[0]->human.tether->active = false;
  s.player.pitch = -.55f;
  run(.6f); render(s, false, "build/c.ppm");
  run(3); render(s, false, "build/d.ppm");
  Simulation t;
  t.player.pos = {0, 0, 1.35f}; t.player.pitch = -.3f;
  auto go = [&](float sec) { for (int i = 0; i < sec * 60; i++) t.tick(); };
  go(1);
  for (float x : {-.02f, .1f, -.1f}) {
    Vec3 d = normalize(Vec3(x, x < 0 ? .75f : 1.25f, 0) - t.player.eye());
    t.player.yaw = std::atan2(d.x, -d.z); t.player.pitch = std::asin(d.y);
    t.inventory.selected().use(t); go(.4f);
  }
  t.player.yaw = 0; t.player.pitch = -.35f; go(.2f);
  render(t, false, "build/a.ppm");
  t.inventory.select(1); t.player.pitch = -.2f; t.inventory.selected().use(t); go(.25f); render(t, false, "build/b.ppm");
  for (auto& n : t.npcs) n->human.tether->active = false;
  t.inventory.select(2); t.player.pitch = -.6f; t.inventory.selected().use(t); go(3.3f); t.player.pitch = -.6f; render(t, false, "build/c.ppm");
  go(2); render(t, false, "build/d.ppm");
}
