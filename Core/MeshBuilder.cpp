#include "MeshBuilder.h"
namespace irag {
namespace {
struct Out {
  std::vector<Vertex>& v;
  void vert(Vec3 p, Vec3 n, Vec3 c) { v.push_back({p.x, p.y, p.z, n.x, n.y, n.z, c.x, c.y, c.z}); }
  void tri(Vec3 a, Vec3 b, Vec3 c, Vec3 n, Vec3 col) { vert(a, n, col); vert(b, n, col); vert(c, n, col); }
  void quad(Vec3 a, Vec3 b, Vec3 c, Vec3 d, Vec3 n, Vec3 col) { tri(a, b, c, n, col); tri(a, c, d, n, col); }
  // Phong tessellation: each triangle becomes 9, curved by its vertex normals.
  void phong(const Vec3 p[3], const Vec3 n[3], const Vec3 c[3]) {
    constexpr int N = 3;
    Vec3 P[N + 1][N + 1], Nn[N + 1][N + 1], C[N + 1][N + 1];
    for (int i = 0; i <= N; i++)
      for (int j = 0; i + j <= N; j++) {
        float b[3] = {1 - float(i + j) / N, float(i) / N, float(j) / N};
        Vec3 flat = p[0] * b[0] + p[1] * b[1] + p[2] * b[2], curved, nn, col;
        for (int k = 0; k < 3; k++) {
          curved += (flat - n[k] * dot(flat - p[k], n[k])) * b[k];
          nn += n[k] * b[k];
          col += c[k] * b[k];
        }
        P[i][j] = lerp(flat, curved, .6f);
        Nn[i][j] = nn;
        C[i][j] = col;
      }
    auto v = [&](int i, int j) { vert(P[i][j], Nn[i][j], C[i][j]); };
    for (int i = 0; i < N; i++)
      for (int j = 0; i + j < N; j++) {
        v(i, j); v(i + 1, j); v(i, j + 1);
        if (i + j + 1 < N) { v(i + 1, j); v(i + 1, j + 1); v(i, j + 1); }
      }
  }
  void box(Vec3 c, Vec3 x, Vec3 y, Vec3 z, Vec3 col) {   // half-extent axes
    Vec3 ax[3] = {x, y, z};
    for (int i = 0; i < 3; i++)
      for (float s : {-1.f, 1.f}) {
        Vec3 n = ax[i] * s, u = ax[(i + 1) % 3], w = ax[(i + 2) % 3];
        quad(c + n - u - w, c + n + u - w, c + n + u + w, c + n - u + w, normalize(n), col);
      }
  }
  void capsule(Vec3 a, Vec3 b, float r, Vec3 col) {
    Vec3 d = len2(b - a) > 1e-10f ? normalize(b - a) : Vec3(0, 1, 0);
    Vec3 u = normalize(cross(d, std::fabs(d.y) < .9f ? Vec3(0, 1, 0) : Vec3(1, 0, 0))), w = cross(d, u);
    const int S = 10, H = 4;
    auto pt = [&](int ring, int s, Vec3& n) {    // ring 0..2H+1: lower cap, upper cap
      bool top = ring > H;
      int k = top ? ring - H - 1 : ring;
      float lat = 3.14159265f / 2 * (top ? float(k) / H : float(k - H) / H);
      float lon = 2 * 3.14159265f * s / S;
      n = (u * std::cos(lon) + w * std::sin(lon)) * std::cos(lat) + d * std::sin(lat);
      return (top ? b : a) + n * r;
    };
    for (int i = 0; i < 2 * H + 1; i++)
      for (int s = 0; s < S; s++) {
        Vec3 n0, n1, n2, n3;
        Vec3 p0 = pt(i, s, n0), p1 = pt(i, s + 1, n1), p2 = pt(i + 1, s + 1, n2), p3 = pt(i + 1, s, n3);
        vert(p0, n0, col); vert(p1, n1, col); vert(p2, n2, col);
        vert(p0, n0, col); vert(p2, n2, col); vert(p3, n3, col);
      }
  }
};

void cameraMatrix(const Player& p, float aspect, float* m) {
  Vec3 f = p.forward(), r = p.right(), u = p.up(), e = p.eye();
  float ty = std::tan(.5f * 62.f * 3.14159265f / 180.f), tx = ty * aspect;
  const float n = .04f, fa = 30.f, q = fa / (fa - n);
  // Column-major, Metal clip space (z in 0..w).
  float c[16] = {r.x / tx, u.x / ty, f.x * q, f.x,
                 r.y / tx, u.y / ty, f.y * q, f.y,
                 r.z / tx, u.z / ty, f.z * q, f.z,
                 -dot(r, e) / tx, -dot(u, e) / ty, -dot(f, e) * q - n * q, -dot(f, e)};
  std::copy(c, c + 16, m);
}
}  // namespace

void buildFrame(Simulation& s, FrameMesh& m, float aspect, int view) {
  m.verts.clear();
  Out o{m.verts};
  World& w = s.world;
  const float R = w.roomHalf, H = 3.4f;
  o.quad({-R, 0, -R}, {R, 0, -R}, {R, 0, R}, {-R, 0, R}, {0, 1, 0}, {.42f, .42f, .43f});
  o.quad({-R, H, -R}, {-R, H, R}, {R, H, R}, {R, H, -R}, {0, -1, 0}, {.60f, .60f, .61f});
  o.quad({-R, 0, -R}, {-R, H, -R}, {R, H, -R}, {R, 0, -R}, {0, 0, 1}, {.55f, .55f, .56f});
  o.quad({-R, 0, R}, {R, 0, R}, {R, H, R}, {-R, H, R}, {0, 0, -1}, {.52f, .52f, .53f});
  o.quad({-R, 0, -R}, {-R, 0, R}, {-R, H, R}, {-R, H, -R}, {1, 0, 0}, {.50f, .50f, .51f});
  o.quad({R, 0, -R}, {R, H, -R}, {R, H, R}, {R, 0, R}, {-1, 0, 0}, {.50f, .50f, .51f});

  const Handgun& gun = static_cast<const Handgun&>(*s.inventory.items[0]);
  if (gun.flash > 0) o.capsule(gun.traceStart, gun.traceEnd, .003f, {1.f, .9f, .5f});

  m.shadowStart = (int)m.verts.size();
  for (auto& np : s.npcs) {
    Npc& n = *np;
    SoftBody& t = *n.tissue;
    // Bones lie inside the flesh: only drawn when they could actually be seen.
    if (view == 2 || t.torn > 0 || t.dead > 0) {
      for (int i = 0; i < BONE_COUNT; i++)
        for (int id : {n.human.body[i], n.damage.bones[i].fragment}) {
          if (id < 0) continue;
          const Body& b = w.bodies[id];
          Vec3 col = lerp({.88f, .85f, .76f}, {.75f, .12f, .10f}, 1 - n.damage.bones[i].integrity);
          for (int k = 0; k < b.shapes; k++) {
            float r = view == 2 ? b.shape[k].r : std::min(b.shape[k].r, n.human.boneRadius[i] * 1.2f);
            o.capsule(b.toWorld(b.shape[k].a), b.toWorld(b.shape[k].b), r, col);
          }
        }
    }
    if (view == 2) continue;
    t.updateNormals(w);
    int base = t.base();
    auto muscleColour = [&](int i) {
      int mu = t.nodeMuscle[i - base];
      float a = mu >= 0 ? n.muscles.activation[mu] : 0;
      return lerp({.52f, .16f, .15f}, {.95f, .30f, .20f}, std::min(a * 2.5f, 1.f));
    };
    for (auto& f : t.faces) {
      if (view == 0 && t.faceIntact(f, w)) {
        Vec3 p[3], nr[3], c[3];
        for (int k = 0; k < 3; k++) {
          const Particle& q = w.particles[f.v[k]];
          p[k] = q.x;
          nr[k] = t.normals[f.v[k] - base];
          // Tissue state shows through skin as bruising.
          c[k] = lerp({.76f, .58f, .48f}, {.40f, .16f, .22f}, std::min(q.damage, 1.f));
        }
        o.phong(p, nr, c);
      } else if (t.underIntact(f, w)) {
        for (int k = 0; k < 3; k++) o.vert(w.particles[f.under[k]].x, t.underNormals[f.under[k] - base], muscleColour(f.under[k]));
      }
    }
  }
  for (size_t i = 1; i < s.inventory.items.size(); i++) {
    int id = static_cast<Throwable&>(*s.inventory.items[i]).body;
    const Body& b = w.bodies[id];
    if (b.enabled) o.capsule(b.x, b.x, b.shape[0].r, i == 1 ? Vec3(.16f, .2f, .28f) : Vec3(.18f, .27f, .14f));
  }

  m.viewStart = (int)m.verts.size();
  const Player& p = s.player;
  Vec3 f = p.forward(), r = p.right(), u = p.up();
  Vec3 hand = p.eye() + f * .42f + r * .17f - u * .15f;
  Item& item = s.inventory.selected();
  if (s.inventory.current == 0) {
    Vec3 g = hand - f * (gun.recoil * .06f) + u * (gun.recoil * .02f);
    Vec3 tilt = normalize(f + u * (gun.recoil * .5f)), up = cross(r, tilt);
    o.box(g, r * .016f, up * .022f, tilt * .10f, {.13f, .13f, .14f});
    o.box(g - up * .055f - tilt * .06f, r * .015f, up * .042f, tilt * .024f, {.09f, .09f, .09f});
    if (gun.flash > 0) o.capsule(g + tilt * .13f, g + tilt * .15f, .025f, {1.f, .85f, .4f});
  } else if (item.available() && !s.grab.active()) {
    const Body& b = w.bodies[static_cast<Throwable&>(item).body];
    Vec3 c = hand + u * .02f;
    o.capsule(c, c, b.shape[0].r * .75f, s.inventory.current == 1 ? Vec3(.16f, .2f, .28f) : Vec3(.18f, .27f, .14f));
  }
  cameraMatrix(p, aspect, m.viewProj);
}
}  // namespace irag
