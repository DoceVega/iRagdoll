#include "SoftTissue.h"
namespace irag {
namespace {
// One elliptical cross-section: centre, semi-axes, bone(s) it is anchored to.
struct Ring { Vec3 c; float rx, rz; int a, b; float wB; };
struct Chain { int sectors; std::vector<Ring> rings; };

std::vector<Chain> bodyChains() {
  std::vector<Chain> out;
  out.push_back({12, {
      {{0, .90f, 0}, .140f, .100f, PELVIS, PELVIS, 0},
      {{0, .97f, 0}, .150f, .105f, PELVIS, PELVIS, 0},
      {{0, 1.04f, 0}, .130f, .095f, PELVIS, ABDOMEN, .6f},
      {{0, 1.11f, 0}, .125f, .095f, ABDOMEN, ABDOMEN, 0},
      {{0, 1.19f, 0}, .135f, .105f, ABDOMEN, THORAX, .5f},
      {{0, 1.27f, 0}, .150f, .115f, THORAX, THORAX, 0},
      {{0, 1.35f, 0}, .160f, .115f, THORAX, THORAX, 0},
      {{0, 1.43f, 0}, .145f, .095f, THORAX, THORAX, 0},
      {{0, 1.50f, 0}, .060f, .058f, THORAX, NECK, .7f},
      {{0, 1.56f, .005f}, .055f, .058f, NECK, HEAD, .4f},
      {{0, 1.62f, .012f}, .075f, .095f, HEAD, HEAD, 0},
      {{0, 1.69f, .008f}, .082f, .100f, HEAD, HEAD, 0},
      {{0, 1.745f, 0}, .055f, .070f, HEAD, HEAD, 0}}});
  for (int side = 0; side < 2; side++) {
    float m = side ? -1.f : 1.f;
    int o = side * 7;
    int U = UARM_L + o, F = FARM_L + o, H = HAND_L + o, T = THIGH_L + o, S = SHANK_L + o, Ft = FOOT_L + o;
    out.push_back({8, {
        {{m * .140f, 1.425f, 0}, .050f, .062f, THORAX, CLAV_L + o, .6f},
        {{m * .192f, 1.40f, 0}, .060f, .060f, CLAV_L + o, U, .7f},
        {{m * .202f, 1.33f, 0}, .050f, .050f, U, U, 0},
        {{m * .214f, 1.23f, 0}, .046f, .046f, U, U, 0},
        {{m * .225f, 1.13f, 0}, .038f, .040f, U, F, .5f},
        {{m * .230f, 1.05f, 0}, .042f, .042f, F, F, 0},
        {{m * .236f, .96f, 0}, .034f, .032f, F, F, 0},
        {{m * .242f, .87f, 0}, .028f, .024f, F, H, .5f},
        {{m * .246f, .80f, 0}, .022f, .042f, H, H, 0},
        {{m * .250f, .72f, 0}, .016f, .032f, H, H, 0}}});
    out.push_back({8, {
        {{m * .095f, .90f, 0}, .085f, .090f, T, T, 0},
        {{m * .097f, .80f, 0}, .080f, .082f, T, T, 0},
        {{m * .098f, .70f, 0}, .070f, .072f, T, T, 0},
        {{m * .099f, .60f, 0}, .060f, .062f, T, T, 0},
        {{m * .100f, .50f, 0}, .052f, .055f, T, S, .5f},
        {{m * .100f, .41f, -.005f}, .056f, .060f, S, S, 0},
        {{m * .100f, .31f, -.005f}, .050f, .052f, S, S, 0},
        {{m * .100f, .21f, 0}, .040f, .042f, S, S, 0},
        {{m * .100f, .12f, 0}, .036f, .040f, S, S, 0}}});
    // Foot runs forwards: rz is its vertical semi-axis.
    out.push_back({8, {
        {{m * .100f, .055f, -.055f}, .034f, .038f, Ft, Ft, 0},
        {{m * .100f, .055f, .015f}, .044f, .040f, Ft, Ft, 0},
        {{m * .100f, .042f, .095f}, .048f, .028f, Ft, Ft, 0},
        {{m * .100f, .032f, .170f}, .042f, .018f, Ft, Ft, 0}}});
  }
  return out;
}

constexpr float kDensity = 1040.f;      // soft tissue kg/m^3
constexpr float kTissueShare = .45f;    // of segment mass
}  // namespace

SoftTissue* buildSoftTissue(World& w, Human& h) {
  auto st = std::make_unique<SoftTissue>();
  SoftTissue* t = st.get();
  t->group = h.group;
  const int base = (int)w.particles.size();
  const Vec3 origin = h.prox[PELVIS] - Vec3(0, .90f, 0);
  const float kLayer[3] = {.45f, .73f, 1.f};   // bone anchor, muscle, fat+skin
  std::vector<float> mass;
  std::vector<std::pair<int, int>> owner;      // node -> (bone, chain)

  auto chains = bodyChains();
  for (size_t ci = 0; ci < chains.size(); ci++) {
    Chain& ch = chains[ci];
    int S = ch.sectors, R = (int)ch.rings.size();
    Vec3 dir = normalize(ch.rings.back().c - ch.rings.front().c);
    bool forward = std::fabs(dir.z) > .8f;
    Vec3 U(1, 0, 0), V = forward ? Vec3(0, 1, 0) : Vec3(0, 0, 1);
    int first = (int)w.particles.size();
    auto idx = [&](int r, int l, int s) { return first + (r * 3 + l) * S + (s % S); };
    for (int r = 0; r < R; r++) {
      const Ring& g = ch.rings[r];
      for (int l = 0; l < 3; l++)
        for (int s = 0; s < S; s++) {
          float a = 2 * 3.14159265f * s / S;
          Vec3 p = origin + g.c + U * (std::cos(a) * g.rx * kLayer[l]) + V * (std::sin(a) * g.rz * kLayer[l]);
          Particle q;
          q.x = q.prev = p;
          q.group = h.group;
          q.body = h.body[g.wB > .5f ? g.b : g.a];
          q.radius = l == 2 ? .014f : .008f;
          int id = w.addParticle(q);
          t->nodes.push_back(id);
          t->nodeArea.push_back(0);
          mass.push_back(0);
          owner.push_back({g.wB > .5f ? g.b : g.a, (int)ci});
          if (l == 0) {
            const Body &A = w.bodies[h.body[g.a]], &B = w.bodies[h.body[g.b]];
            t->anchors.push_back({id, h.body[g.a], h.body[g.b], A.toLocal(p), B.toLocal(p), g.wB});
          } else {
            t->dampers.push_back({id, idx(r, 0, s)});
          }
        }
    }
    // Hexahedra between rings split into 5 tets with alternating parity.
    for (int r = 0; r + 1 < R; r++)
      for (int l = 0; l < 2; l++)
        for (int s = 0; s < S; s++) {
          int v[8];
          for (int k = 0; k < 8; k++) v[k] = idx(r + (k >> 2 & 1), l + (k >> 1 & 1), s + (k & 1));
          static const int even[5][4] = {{0, 1, 2, 4}, {3, 1, 7, 2}, {5, 1, 4, 7}, {6, 2, 7, 4}, {1, 2, 4, 7}};
          static const int odd[5][4] = {{1, 0, 5, 3}, {2, 0, 3, 6}, {4, 0, 6, 5}, {7, 3, 5, 6}, {0, 3, 6, 5}};
          auto& tab = ((r + l + s) & 1) ? odd : even;
          float E = l == 0 ? 60e3f : 30e3f, nu = .45f;   // muscle / fat
          for (auto& tv : tab) {
            SoftTissue::Tet tt;
            for (int k = 0; k < 4; k++) tt.i[k] = v[tv[k]];
            Vec3 x0 = w.particles[tt.i[0]].x;
            Mat3 Dm(w.particles[tt.i[1]].x - x0, w.particles[tt.i[2]].x - x0, w.particles[tt.i[3]].x - x0);
            if (Dm.det() < 0) {
              std::swap(tt.i[1], tt.i[2]);
              std::swap(Dm.c0, Dm.c1);
            }
            tt.vol = Dm.det() / 6;
            if (tt.vol < 1e-9f) continue;
            tt.Qm = Dm.inverse();
            tt.mu = E / (2 * (1 + nu));
            tt.lambda = E * nu / ((1 + nu) * (1 - 2 * nu));
            tt.damage = 0;
            t->tets.push_back(tt);
            for (int k = 0; k < 4; k++) mass[tt.i[k] - base] += tt.vol * kDensity * .25f;
          }
        }
    // Skin surface, caps and membrane springs.
    auto addTri = [&](int a, int b, int c, Vec3 inside) {
      Vec3 A = w.particles[a].x, B = w.particles[b].x, C = w.particles[c].x;
      if (dot(cross(B - A, C - A), (A + B + C) / 3.f - inside) < 0) std::swap(b, c);
      t->surface.push_back({a, b, c});
      float area = length(cross(B - A, C - A)) / 6;
      for (int i : {a, b, c}) t->nodeArea[i - base] += area;
    };
    auto spring = [&](int a, int b) {
      t->springs.push_back({a, b, length(w.particles[a].x - w.particles[b].x), 1 / 500.f});
    };
    for (int r = 0; r < R; r++)
      for (int s = 0; s < S; s++) {
        spring(idx(r, 2, s), idx(r, 2, s + 1));
        if (r + 1 == R) continue;
        spring(idx(r, 2, s), idx(r + 1, 2, s));
        spring(idx(r, 2, s), idx(r + 1, 2, s + 1));
        Vec3 in = origin + (ch.rings[r].c + ch.rings[r + 1].c) * .5f;
        addTri(idx(r, 2, s), idx(r, 2, s + 1), idx(r + 1, 2, s + 1), in);
        addTri(idx(r, 2, s), idx(r + 1, 2, s + 1), idx(r + 1, 2, s), in);
      }
    for (int end = 0; end < 2; end++) {
      int r = end ? R - 1 : 0, nb = end ? R - 2 : 1;
      Vec3 in = origin + ch.rings[nb].c;
      for (int s = 1; s + 1 < S; s++) addTri(idx(r, 2, 0), idx(r, 2, s), idx(r, 2, s + 1), in);
    }
  }

  // Mass redistribution: the segment keeps its de Leva mass and (nearly) inertia.
  float sum[BONE_COUNT] = {0};
  for (size_t i = 0; i < mass.size(); i++) sum[owner[i].first] += mass[i];
  for (size_t i = 0; i < mass.size(); i++) {
    int bone = owner[i].first;
    mass[i] *= std::min(1.f, kTissueShare * h.segMass[bone] / std::max(sum[bone], 1e-6f));
    w.particles[base + i].invMass = 1 / std::max(mass[i], .002f);
  }
  for (int bone = 0; bone < BONE_COUNT; bone++) {
    Body& b = w.bodies[h.body[bone]];
    float m = b.mass();
    Mat3 I = b.I;
    for (size_t i = 0; i < mass.size(); i++) {
      if (owner[i].first != bone) continue;
      Vec3 r = w.particles[base + i].x - b.x;
      float mp = 1 / w.particles[base + i].invMass;
      m -= mp;
      I = I - (Mat3::diag(len2(r)) - Mat3::outer(r, r)) * mp;   // parallel axis
    }
    // Keep the remaining tensor positive definite.
    float tr = b.I.c0.x + b.I.c1.y + b.I.c2.z;
    float minI = tr / 3 * .35f;
    if (I.det() <= 0 || I.c0.x < minI || I.c1.y < minI || I.c2.z < minI) I = b.I * .55f;
    b.setMass(std::max(m, h.segMass[bone] * .5f), I);
  }
  t->normals.assign(t->nodes.size(), {});
  w.constraints.push_back(std::move(st));
  return t;
}

static inline void applyTet(Particle* p[4], Mat3 G, float C, float alphaT) {
  Vec3 g[4] = {-(G.c0 + G.c1 + G.c2), G.c0, G.c1, G.c2};
  float w = alphaT;
  for (int k = 0; k < 4; k++) w += p[k]->invMass * len2(g[k]);
  if (w < 1e-9f) return;
  float l = -C / w;
  for (int k = 0; k < 4; k++) p[k]->x += g[k] * (l * p[k]->invMass);
}

void SoftTissue::solve(World& w, float h) {
  Particle* P = w.particles.data();
  for (auto& t : tets) {
    Particle* p[4] = {P + t.i[0], P + t.i[1], P + t.i[2], P + t.i[3]};
    float soft = 1 - .75f * t.damage;
    Mat3 QmT = t.Qm.transpose();
    auto F = [&] { return Mat3(p[1]->x - p[0]->x, p[2]->x - p[0]->x, p[3]->x - p[0]->x) * t.Qm; };
    // Deviatoric: C = ||F||, compliance 1/(mu V).
    Mat3 f = F();
    float r = std::sqrt(len2(f.c0) + len2(f.c1) + len2(f.c2));
    if (r > 1e-6f) applyTet(p, f * (1 / r) * QmT, r, 1 / (t.mu * soft * t.vol * h * h));
    // Hydrostatic: C = det F - (1 + mu/lambda), compliance 1/(lambda V).
    f = F();
    applyTet(p, f.cofactor() * QmT, f.det() - 1 - t.mu / t.lambda, 1 / (t.lambda * soft * t.vol * h * h));
  }
  for (auto& s : springs) {
    Particle &a = P[s.a], &b = P[s.b];
    Vec3 d = a.x - b.x;
    float l = length(d);
    if (l < 1e-7f) continue;
    float l_ = -(l - s.rest) / (a.invMass + b.invMass + s.compliance / (h * h));
    Vec3 c = d * (l_ / l);
    a.x += c * a.invMass;
    b.x -= c * b.invMass;
  }
  for (auto& an : anchors) {
    Particle& p = P[an.p];
    Body &A = w.bodies[an.bodyA], &B = w.bodies[an.bodyB];
    Vec3 ra = A.q.rotate(an.la), rb = B.q.rotate(an.lb);
    float wb = an.wB, wa = 1 - wb;
    Vec3 d = p.x - ((A.x + ra) * wa + (B.x + rb) * wb);
    float c = length(d);
    if (c < 1e-7f) continue;
    Vec3 n = d / c;
    float wt = p.invMass + wa * wa * A.genInvMass(ra, n) + wb * wb * B.genInvMass(rb, n);
    float l = c / (wt + 1e-6f / (h * h));
    p.x -= n * (l * p.invMass);
    A.applyPositional(n * (l * wa), ra);
    if (wb > 0) B.applyPositional(n * (l * wb), rb);
  }
}

// Momentum-conserving viscosity between each outer node and the deep node below it.
void SoftTissue::velocity(World& w, float h) {
  float k = std::min(damping * h, .5f);
  for (auto& d : dampers) {
    Particle &a = w.particles[d.first], &b = w.particles[d.second];
    Vec3 j = (a.v - b.v) * (k / (a.invMass + b.invMass));
    a.v -= j * a.invMass;
    b.v += j * b.invMass;
  }
}

void SoftTissue::updateNormals(const World& w) {
  std::fill(normals.begin(), normals.end(), Vec3());
  int base = nodes.empty() ? 0 : nodes[0];
  for (auto& t : surface) {
    Vec3 a = w.particles[t.a].x;
    Vec3 n = cross(w.particles[t.b].x - a, w.particles[t.c].x - a);
    normals[t.a - base] += n;
    normals[t.b - base] += n;
    normals[t.c - base] += n;
  }
  for (auto& n : normals) n = normalize(n);
}

void SoftTissue::accumulateDamage(World& w, float dt) {
  for (auto& t : tets) {
    Vec3 x0 = w.particles[t.i[0]].x;
    Mat3 Ds(w.particles[t.i[1]].x - x0, w.particles[t.i[2]].x - x0, w.particles[t.i[3]].x - x0);
    Mat3 F = Ds * t.Qm;
    float I1 = len2(F.c0) + len2(F.c1) + len2(F.c2), J = F.det();
    float over = std::max(std::sqrt(I1 / 3) - 1.8f, 0.f) + std::max(.2f - J, 0.f) * .5f;
    if (over <= 0) continue;
    float d = std::min(over * dt * 4, 1 - t.damage);
    t.damage += d;
    // Plasticity: creep the rest shape toward the current one (permanent dent).
    if (J > .2f && d > 0) {
      Mat3 Dm = t.Qm.inverse();
      float c = std::min(d * .5f, .1f);
      Mat3 nm = Dm * (1 - c) + Ds * c;
      if (nm.det() > t.vol * 3) t.Qm = nm.inverse();
    }
    for (int k = 0; k < 4; k++) {
      float& pd = w.particles[t.i[k]].damage;
      pd = std::max(pd, t.damage);
    }
  }
}

void SoftTissue::damageSphere(World& w, Vec3 c, float radius, float amount) {
  for (auto& t : tets) {
    Vec3 m = (w.particles[t.i[0]].x + w.particles[t.i[1]].x + w.particles[t.i[2]].x + w.particles[t.i[3]].x) * .25f;
    float d = length(m - c);
    if (d > radius) continue;
    float a = amount * (1 - d / radius);
    t.damage = std::min(1.f, t.damage + a);
    for (int k = 0; k < 4; k++) {
      float& pd = w.particles[t.i[k]].damage;
      pd = std::max(pd, t.damage);
    }
  }
}

float SoftTissue::volume(const World& w) const {
  float v = 0;
  for (auto& t : tets) {
    Vec3 x0 = w.particles[t.i[0]].x;
    v += dot(w.particles[t.i[1]].x - x0, cross(w.particles[t.i[2]].x - x0, w.particles[t.i[3]].x - x0)) / 6;
  }
  return v;
}
}  // namespace irag
