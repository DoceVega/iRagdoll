#include "Tissue.h"
#if defined(__ARM_NEON)
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif
namespace irag {
using F4 = SoftBody::F4;

static inline F4 splat(float v) { return F4{v, v, v, v}; }
static inline F4 sqrt4(F4 v) {
#if defined(__ARM_NEON)
  return (F4)vsqrtq_f32((float32x4_t)v);
#elif defined(__SSE2__)
  return (F4)_mm_sqrt_ps((__m128)v);
#else
  return F4{std::sqrt(v[0]), std::sqrt(v[1]), std::sqrt(v[2]), std::sqrt(v[3])};
#endif
}
static inline F4 max4(F4 a, F4 b) { return a > b ? a : b; }

struct V4 { F4 x, y, z; };
static inline V4 operator-(V4 a, V4 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline V4 operator+(V4 a, V4 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline V4 operator*(V4 a, F4 s) { return {a.x * s, a.y * s, a.z * s}; }
static inline F4 dot4(V4 a, V4 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V4 cross4(V4 a, V4 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

// F = Ds * Qm, column j.
static inline V4 column(const V4 e[3], const F4* qm, int j) {
  return e[0] * qm[3 * j] + e[1] * qm[3 * j + 1] + e[2] * qm[3 * j + 2];
}
// G = dC/dF * Qm^T, column k: the gradient with respect to vertex k+1.
static inline V4 grad(const V4 d[3], const F4* qm, int k) {
  return d[0] * qm[k] + d[1] * qm[3 + k] + d[2] * qm[6 + k];
}

// One XPBD projection with Kelvin-Voigt damping for four tetrahedra.
static inline void project(V4 x[4], const V4 x0[4], const F4 w[4], const V4 g[4], F4 C, F4 alpha, F4 gamma, F4 alive) {
  F4 wsum = splat(0), dC = splat(0);
  for (int k = 0; k < 4; k++) {
    wsum += w[k] * dot4(g[k], g[k]);
    dC += dot4(g[k], x[k] - x0[k]);
  }
  F4 l = (-C - gamma * dC) / ((splat(1) + gamma) * wsum + alpha) * alive;
  for (int k = 0; k < 4; k++) x[k] = x[k] + g[k] * (l * w[k]);
}

void SoftBody::solveBatch(World& world, const Batch& b, float h) {
  Particle* P = world.particles.data();
  V4 x[4], x0[4];
  for (int k = 0; k < 4; k++)
    for (int n = 0; n < 4; n++) {
      const Particle& p = P[b.v[k][n]];
      x[k].x[n] = p.x.x; x[k].y[n] = p.x.y; x[k].z[n] = p.x.z;
      x0[k].x[n] = p.prev.x; x0[k].y[n] = p.prev.y; x0[k].z[n] = p.prev.z;
    }
  F4 ih2 = splat(1 / (h * h)), gamma = b.tauRate * splat(1 / h);
  V4 e[3], f[3], d[3], g[4];
  auto edges = [&] {
    for (int k = 0; k < 3; k++) e[k] = x[k + 1] - x[0];
    for (int j = 0; j < 3; j++) f[j] = column(e, b.qm, j);
  };
  auto gradients = [&] {
    for (int k = 0; k < 3; k++) g[k + 1] = grad(d, b.qm, k);
    g[0] = V4{-(g[1].x + g[2].x + g[3].x), -(g[1].y + g[2].y + g[3].y), -(g[1].z + g[2].z + g[3].z)};
  };

  // Deviatoric: C = ||F||, stiffness rising exponentially with stretch.
  edges();
  F4 I1 = dot4(f[0], f[0]) + dot4(f[1], f[1]) + dot4(f[2], f[2]);
  F4 r = max4(sqrt4(I1), splat(1e-6f));
  F4 s = max4(I1 - splat(3), splat(0)) * b.stiffening;
  F4 hard = splat(1) + s + splat(.5f) * s * s;
  for (int j = 0; j < 3; j++) d[j] = f[j] * (splat(1) / r);
  gradients();
  project(x, x0, b.w, g, r, b.alphaD / hard * ih2, gamma, b.alive);

  // Hydrostatic: C = det F - (1 + mu/lambda).
  edges();
  d[0] = cross4(f[1], f[2]);
  d[1] = cross4(f[2], f[0]);
  d[2] = cross4(f[0], f[1]);
  gradients();
  project(x, x0, b.w, g, dot4(f[0], d[0]) - b.gamma0, b.alphaH * ih2, gamma, b.alive);

  // Muscle fibre: C = |F a| - rest stretch, with g_k = n * (Qm a)_k.
  if (b.fibreVol[0] > 0) {
    for (int k = 0; k < 3; k++) e[k] = x[k + 1] - x[0];
    V4 fa = e[0] * b.c[0] + e[1] * b.c[1] + e[2] * b.c[2];
    F4 len = max4(sqrt4(dot4(fa, fa)), splat(1e-6f));
    V4 n = fa * (splat(1) / len);
    g[1] = n * b.c[0];
    g[2] = n * b.c[1];
    g[3] = n * b.c[2];
    g[0] = V4{-(g[1].x + g[2].x + g[3].x), -(g[1].y + g[2].y + g[3].y), -(g[1].z + g[2].z + g[3].z)};
    F4 act;
    for (int i = 0; i < 4; i++) {
      int m = tets[(size_t)b.tetIndex[i]].muscle;
      act[i] = m >= 0 ? muscles->activation[m] : 0;
    }
    F4 E = splat(fibre.passive) + act * splat(fibre.active);
    project(x, x0, b.w, g, len - (splat(1) - act * splat(fibre.shortening)), splat(1) / (E * b.fibreVol) * ih2, gamma, b.alive);
  }

  for (int k = 0; k < 4; k++)
    for (int n = 0; n < 4; n++) P[b.v[k][n]].x = {x[k].x[n], x[k].y[n], x[k].z[n]};
}

// Scalar reference path (same equations), kept for benchmarking the SIMD gain.
void SoftBody::solveTetScalar(World& world, const Tet& t, float h) {
  if (t.damage >= 1) return;
  Particle* P = world.particles.data();
  Particle* p[4] = {P + t.i[0], P + t.i[1], P + t.i[2], P + t.i[3]};
  float soft = 1 - .75f * t.damage, gamma = t.retardation / h;
  Mat3 QT = t.Qm.transpose();
  auto proj = [&](Mat3 G, float C, float alpha) {
    Vec3 g[4] = {-(G.c0 + G.c1 + G.c2), G.c0, G.c1, G.c2};
    float w = 0, dC = 0;
    for (int k = 0; k < 4; k++) {
      w += p[k]->invMass * len2(g[k]);
      dC += dot(g[k], p[k]->x - p[k]->prev);
    }
    float l = (-C - gamma * dC) / ((1 + gamma) * w + alpha / (h * h));
    for (int k = 0; k < 4; k++) p[k]->x += g[k] * (l * p[k]->invMass);
  };
  auto F = [&] { return Mat3(p[1]->x - p[0]->x, p[2]->x - p[0]->x, p[3]->x - p[0]->x) * t.Qm; };
  Mat3 f = F();
  float I1 = len2(f.c0) + len2(f.c1) + len2(f.c2), r = std::sqrt(I1);
  float s = std::max(I1 - 3, 0.f) * t.stiffening;
  if (r > 1e-6f) proj(f * (1 / r) * QT, r, 1 / (t.mu * soft * t.vol * (1 + s + .5f * s * s)));
  f = F();
  proj(f.cofactor() * QT, f.det() - 1 - t.mu / t.lambda, 1 / (t.lambda * soft * t.vol));
  if (t.muscle >= 0) {
    Vec3 c = t.Qm * t.fibre;
    Vec3 fa = (p[1]->x - p[0]->x) * c.x + (p[2]->x - p[0]->x) * c.y + (p[3]->x - p[0]->x) * c.z;
    float len = std::max(length(fa), 1e-6f), a = muscles->activation[t.muscle];
    Vec3 n = fa / len;
    proj(Mat3(n * c.x, n * c.y, n * c.z), len - (1 - a * fibre.shortening),
         1 / ((fibre.passive + a * fibre.active) * soft * t.vol));
  }
}

// Greedy colouring: the four tets of a batch share no particle. Contractile and
// passive tets are batched separately.
void SoftBody::buildBatches(World& world) {
  batches.clear();
  std::vector<std::vector<int>> groups;
  std::vector<int> open;
  for (int t = 0; t < (int)tets.size(); t++) {
    int found = -1;
    for (size_t o = open.size(); o-- > 0 && found < 0;) {
      auto& g = groups[open[o]];
      if ((tets[g[0]].muscle >= 0) != (tets[t].muscle >= 0)) continue;
      bool clash = false;
      for (int u : g)
        for (int a : tets[u].i)
          for (int b : tets[t].i) clash |= a == b;
      if (!clash) found = (int)o;
    }
    if (found < 0) {
      groups.push_back({t});
      open.push_back((int)groups.size() - 1);
      if (open.size() > 96) open.erase(open.begin());
    } else {
      groups[open[found]].push_back(t);
      if (groups[open[found]].size() == 4) open.erase(open.begin() + found);
    }
  }
  batches.resize(groups.size());
  for (size_t bi = 0; bi < groups.size(); bi++) {
    Batch& b = batches[bi];
    bool contractile = tets[groups[bi][0]].muscle >= 0;
    for (int n = 0; n < 4; n++) {
      bool real = n < (int)groups[bi].size();
      int ti = real ? groups[bi][n] : groups[bi][0];
      Tet& t = tets[ti];
      if (real) { t.batch = (int)bi; t.lane = n; }
      Vec3 c = t.Qm * t.fibre;
      for (int k = 0; k < 4; k++) {
        b.v[k][n] = real ? t.i[k] : dummy;
        b.w[k][n] = real ? world.particles[t.i[k]].invMass : 0;
      }
      for (int j = 0; j < 3; j++)
        for (int r = 0; r < 3; r++) b.qm[3 * j + r][n] = (j == 0 ? t.Qm.c0 : j == 1 ? t.Qm.c1 : t.Qm.c2)[r];
      b.c[0][n] = c.x; b.c[1][n] = c.y; b.c[2][n] = c.z; b.c[3][n] = 0;
      b.alphaD[n] = 1 / (t.mu * t.vol);
      b.alphaH[n] = 1 / (t.lambda * t.vol);
      b.gamma0[n] = 1 + t.mu / t.lambda;
      b.stiffening[n] = t.stiffening;
      b.tauRate[n] = t.retardation;
      b.fibreVol[n] = contractile ? t.vol : 0;
      b.tetIndex[n] = (float)ti;
      b.alive[n] = real && t.damage < 1 ? 1.f : 0.f;
    }
  }
}

void SoftBody::solve(World& w, float h) {
  Particle* P = w.particles.data();
  if (simd)
    for (auto& b : batches) solveBatch(w, b, h);
  else
    for (auto& t : tets) solveTetScalar(w, t, h);

  // Skin: compliant at low strain, stiff once the collagen is taut.
  for (auto& s : springs) {
    if (s.broken) continue;
    Particle &a = P[s.a], &b = P[s.b];
    Vec3 d = a.x - b.x;
    float l = length(d);
    if (l < 1e-7f) continue;
    float strain = l / s.rest - 1;
    float k = s.bend ? skin.bend : (strain > skin.knee ? skin.collagen : skin.toe);
    float target = (!s.bend && strain > skin.knee) ? s.rest * (1 + skin.knee * .9f) : s.rest;
    float lam = -(l - target) / (a.invMass + b.invMass + 1 / (k * h * h));
    Vec3 c = d * (lam / l);
    a.x += c * a.invMass;
    b.x -= c * b.invMass;
  }
  // Attachment of the deepest layer to the bones.
  for (auto& an : anchors) {
    if (an.broken) continue;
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
  // Internal collision: skin against non-neighbouring bones and their flesh.
  for (auto& sp : selfPairs) {
    Particle& p = P[sp.node];
    Body& b = w.bodies[sp.body];
    for (int k = 0; k < b.shapes; k++) {
      Vec3 c = closestOnSegment(p.x, b.toWorld(b.shape[k].a), b.toWorld(b.shape[k].b));
      Vec3 d = p.x - c;
      float dist = length(d), pen = b.shape[k].r + b.fleshPad + p.radius - dist;
      if (pen <= 0 || dist < 1e-6f) continue;
      Vec3 n = d / dist, r = c + n * b.shape[k].r - b.x;
      float wt = p.invMass + b.genInvMass(r, n);
      float l = pen / (wt + 4e-6f / (h * h));
      p.x += n * (l * p.invMass);
      b.applyPositional(-n * l, r);
    }
  }
}

// Momentum-conserving viscosity between each node and the node below it.
void SoftBody::velocity(World& w, float h) {
  float k = std::min(14.f * h, .5f);
  for (auto& d : dampers) {
    Particle &a = w.particles[d.first], &b = w.particles[d.second];
    Vec3 j = (a.v - b.v) * (k / (a.invMass + b.invMass));
    a.v -= j * a.invMass;
    b.v += j * b.invMass;
  }
}

void SoftBody::prepare(World& w, float dt) {
  selfPairs.clear();
  struct Ball { Vec3 c; float r; int id; };
  std::vector<Ball> balls;
  for (int i = firstBody; i < (int)w.bodies.size(); i++) {
    const Body& b = w.bodies[i];
    if (b.group != group || i >= 64) continue;
    float reach = 0;
    for (int k = 0; k < b.shapes; k++) reach = std::max(reach, std::max(length(b.shape[k].a), length(b.shape[k].b)) + b.shape[k].r);
    balls.push_back({b.x, reach + b.fleshPad + .03f, i});
  }
  for (size_t n = 0; n < nodes.size(); n++) {
    if (layer[n] != 2) continue;
    const Particle& p = w.particles[nodes[n]];
    for (const Ball& b : balls) {
      if (noSelf[n] >> b.id & 1) continue;
      float r = b.r + length(p.v) * dt;
      if (len2(p.x - b.c) > r * r) continue;
      selfPairs.push_back({nodes[n], b.id});
    }
  }
}

bool SoftBody::faceIntact(const Face& f, const World& w) const {
  for (int s : f.spring) if (s >= 0 && springs[s].broken) return false;
  for (int v : f.v) if (w.particles[v].damage >= .98f) return false;
  return true;
}
bool SoftBody::underIntact(const Face& f, const World& w) const {
  int n = 0;
  for (int v : f.under) n += w.particles[v].damage >= .98f;
  return n < 2;
}

void SoftBody::updateNormals(const World& w) {
  std::fill(normals.begin(), normals.end(), Vec3());
  std::fill(underNormals.begin(), underNormals.end(), Vec3());
  int b0 = base();
  for (auto& f : faces) {
    for (int pass = 0; pass < 2; pass++) {
      const int* v = pass ? f.under : f.v;
      Vec3 a = w.particles[v[0]].x;
      Vec3 n = cross(w.particles[v[1]].x - a, w.particles[v[2]].x - a);
      for (int k = 0; k < 3; k++) (pass ? underNormals : normals)[v[k] - b0] += n;
    }
  }
  for (auto& n : normals) n = normalize(n);
  for (auto& n : underNormals) n = normalize(n);
}

// Continuum damage: stiffness falls with d, the element is removed at d = 1.
void SoftBody::setDamage(World& w, Tet& t, float d) {
  d = std::min(d, 1.f);
  if (d <= t.damage) return;
  bool wasAlive = t.damage < 1;
  t.damage = d;
  Batch& b = batches[t.batch];
  float soft = 1 - .75f * d;
  b.alphaD[t.lane] = 1 / (t.mu * soft * t.vol);
  b.alphaH[t.lane] = 1 / (t.lambda * soft * t.vol);
  if (b.fibreVol[t.lane] > 0) b.fibreVol[t.lane] = t.vol * soft;
  if (d >= 1 && wasAlive) { b.alive[t.lane] = 0; dead++; }
  for (int k = 0; k < 4; k++) {
    float& pd = w.particles[t.i[k]].damage;
    pd = std::max(pd, d);
  }
}

void SoftBody::accumulateDamage(World& w, float dt) {
  for (auto& t : tets) {
    if (t.damage >= 1) continue;
    Vec3 x0 = w.particles[t.i[0]].x;
    Mat3 Ds(w.particles[t.i[1]].x - x0, w.particles[t.i[2]].x - x0, w.particles[t.i[3]].x - x0);
    Mat3 F = Ds * t.Qm;
    float I1 = len2(F.c0) + len2(F.c1) + len2(F.c2), J = F.det();
    // Rupture by gross stretch or crushing; firm tissue (no plastic creep) is tougher.
    float over = std::max(std::sqrt(I1 / 3) - (t.stiffening >= 1 && t.muscle < 0 ? 2.6f : 2.1f), 0.f) + std::max(-.3f - J, 0.f) * .3f;
    if (over <= 0) continue;
    float d = std::min(over * dt * 3, 1 - t.damage);
    setDamage(w, t, t.damage + d);
    // Plasticity: creep the rest shape toward the current one (permanent dent).
    if (J > .2f && t.damage < 1) {
      Mat3 Dm = t.Qm.inverse();
      float c = std::min(d * .5f, .1f);
      Mat3 nm = Dm * (1 - c) + Ds * c;
      if (nm.det() > t.vol * 3) {
        t.Qm = nm.inverse();
        Batch& b = batches[t.batch];
        for (int j = 0; j < 3; j++)
          for (int r = 0; r < 3; r++) b.qm[3 * j + r][t.lane] = (j == 0 ? t.Qm.c0 : j == 1 ? t.Qm.c1 : t.Qm.c2)[r];
      }
    }
  }
  // Skin ruptures and deep attachments tear when stretched past their limit.
  for (auto& s : springs) {
    if (s.broken) continue;
    float strain = length(w.particles[s.a].x - w.particles[s.b].x) / s.rest - 1;
    float limit = skin.rupture * (1 - .6f * std::max(w.particles[s.a].damage, w.particles[s.b].damage));
    if (strain > limit) { s.broken = true; torn++; }
  }
  for (auto& an : anchors) {
    if (an.broken) continue;
    const Body &A = w.bodies[an.bodyA], &B = w.bodies[an.bodyB];
    Vec3 t = A.toWorld(an.la) * (1 - an.wB) + B.toWorld(an.lb) * an.wB;
    if (length(w.particles[an.p].x - t) > .09f) an.broken = true;
  }
}

void SoftBody::damageSphere(World& w, Vec3 c, float radius, float amount) {
  for (auto& t : tets) {
    Vec3 m = (w.particles[t.i[0]].x + w.particles[t.i[1]].x + w.particles[t.i[2]].x + w.particles[t.i[3]].x) * .25f;
    float d2 = len2(m - c);
    if (d2 > radius * radius) continue;
    setDamage(w, t, t.damage + amount * (1 - std::sqrt(d2) / radius));
  }
}

void SoftBody::puncture(World& w, Vec3 point, float radius) {
  for (auto& s : springs) {
    if (s.broken) continue;
    if (len2(closestOnSegment(point, w.particles[s.a].x, w.particles[s.b].x) - point) < radius * radius) {
      s.broken = true;
      torn++;
    }
  }
}

void SoftBody::muscleHealth(float* out) const {
  float sum[MUSCLE_COUNT] = {0}, ok[MUSCLE_COUNT] = {0};
  for (auto& t : tets)
    if (t.muscle >= 0) { sum[t.muscle] += t.vol; ok[t.muscle] += t.vol * (1 - t.damage); }
  for (int m = 0; m < MUSCLE_COUNT; m++) out[m] = sum[m] > 0 ? ok[m] / sum[m] : 1;
}

float SoftBody::volume(const World& w) const {
  float v = 0;
  for (auto& t : tets) {
    Vec3 x0 = w.particles[t.i[0]].x;
    v += dot(w.particles[t.i[1]].x - x0, cross(w.particles[t.i[2]].x - x0, w.particles[t.i[3]].x - x0)) / 6;
  }
  return v;
}
}  // namespace irag
