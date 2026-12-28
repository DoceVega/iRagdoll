// Anatomical mesh generation. Torso, arms and legs form one welded manifold:
// the legs share the torso's lower rim ("trousers" topology) and each arm grows
// out of an armhole in the chest, so skin and both tissue layers are continuous.
#include <array>
#include "Tissue.h"
namespace irag {
namespace {
constexpr float kPi = 3.14159265f;
constexpr int kTorso = 16, kLimbS = 10;

// Elliptical cross-section: centre, skin semi-axes, fat thickness, bone blend.
struct Ring { float y, x, z, rx, rz, fat; int a, b; float wB; };
using Node3 = std::array<int, 3>;            // bone surface, muscle surface, skin
using Loop = std::vector<Node3>;

// Torso, neck and head. +z is the front.
const Ring kTorsoRings[] = {
    {.93f, 0, -.005f, .172f, .112f, .020f, PELVIS, PELVIS, 0},
    {.99f, 0, -.008f, .168f, .112f, .022f, PELVIS, PELVIS, 0},
    {1.06f, 0, 0, .142f, .100f, .022f, PELVIS, ABDOMEN, .6f},
    {1.13f, 0, .004f, .134f, .098f, .020f, ABDOMEN, ABDOMEN, 0},
    {1.20f, 0, .004f, .142f, .106f, .016f, ABDOMEN, THORAX, .5f},
    {1.27f, 0, .005f, .152f, .114f, .012f, THORAX, THORAX, 0},
    {1.34f, 0, .005f, .162f, .116f, .014f, THORAX, THORAX, 0},
    {1.42f, 0, 0, .160f, .100f, .011f, THORAX, THORAX, 0},
    {1.485f, 0, -.004f, .095f, .070f, .008f, THORAX, NECK, .5f},
    {1.53f, 0, 0, .056f, .057f, .007f, NECK, NECK, 0},
    {1.585f, 0, .012f, .062f, .072f, .006f, NECK, HEAD, .7f},
    {1.63f, 0, .016f, .074f, .094f, .006f, HEAD, HEAD, 0},
    {1.695f, 0, .008f, .083f, .101f, .006f, HEAD, HEAD, 0},
    {1.75f, 0, 0, .056f, .070f, .006f, HEAD, HEAD, 0}};

// Muscle relief added to the skin radius: (ring height, angle) lobes.
float relief(float y, float angle, float amp, float cy, float ca, float wy, float wa) {
  float dy = (y - cy) / wy, da = std::remainder(angle - ca, 2 * kPi) / wa;
  return amp * std::exp(-dy * dy - da * da);
}
float torsoRelief(float y, float a) {
  float r = 0;
  for (float c : {kPi * .33f, kPi * .67f}) r += relief(y, a, .016f, 1.33f, c, .06f, .45f);      // pectorals
  for (float c : {kPi * 1.34f, kPi * 1.66f}) r += relief(y, a, .032f, .95f, c, .07f, .42f);     // glutes
  for (float c : {kPi * 1.3f, kPi * 1.7f}) r += relief(y, a, .010f, 1.34f, c, .09f, .5f);       // shoulder blades
  r += relief(y, a, -.008f, 1.3f, kPi * 1.5f, .25f, .18f);                                      // spinal groove
  r += relief(y, a, .010f, 1.63f, kPi * .5f, .02f, .5f);                                        // jaw and nose line
  return r;
}

struct Mesher {
  World& w;
  Human& h;
  SoftBody& s;
  Vec3 origin;
  std::vector<float> mass;
  std::vector<int> bone;

  int node(Vec3 p, int layer, int primaryBone) {
    Particle q;
    q.x = q.prev = p;
    q.group = h.group;
    q.body = h.body[primaryBone];
    q.radius = layer == 2 ? .013f : .008f;
    int id = w.addParticle(q);
    s.nodes.push_back(id);
    s.layer.push_back((uint8_t)layer);
    s.nodeArea.push_back(0);
    s.nodeMuscle.push_back(-1);
    mass.push_back(0);
    bone.push_back(primaryBone);
    return id;
  }
  void anchor(int id, int a, int b, float wB) {
    Vec3 p = w.particles[id].x;
    s.anchors.push_back({id, h.body[a], h.body[b], w.bodies[h.body[a]].toLocal(p), w.bodies[h.body[b]].toLocal(p), wB, false});
  }
  // A node column (bone -> muscle -> skin) along direction `dir` from the ring centre.
  Node3 column(const Ring& g, Vec3 centre, Vec3 dir, float skinR) {
    float fat = g.fat;
    // Both layers keep a minimum thickness: sliver elements are numerically fragile.
    float boneR = skinR * .36f;
    float muscleR = skinR - std::max(fat, (skinR - boneR) * .34f);
    int prim = g.wB > .5f ? g.b : g.a;
    Node3 n = {node(origin + centre + dir * boneR, 0, prim), node(origin + centre + dir * muscleR, 1, prim),
               node(origin + centre + dir * skinR, 2, prim)};
    anchor(n[0], g.a, g.b, g.wB);
    s.dampers.push_back({n[1], n[0]});
    s.dampers.push_back({n[2], n[1]});
    return n;
  }

  void tet(int a, int b, int c, int d, const SolidMaterial& m, int muscle, Vec3 fibreDir) {
    SoftBody::Tet t;
    t.i[0] = a; t.i[1] = b; t.i[2] = c; t.i[3] = d;
    Vec3 x0 = w.particles[a].x;
    Mat3 Dm(w.particles[b].x - x0, w.particles[c].x - x0, w.particles[d].x - x0);
    if (Dm.det() < 0) { std::swap(t.i[1], t.i[2]); std::swap(Dm.c0, Dm.c1); }
    t.vol = Dm.det() / 6;
    if (t.vol < 6e-8f) return;                // degenerate sliver at a weld
    t.Qm = Dm.inverse();
    t.mu = m.young / (2 * (1 + m.poisson));
    t.lambda = m.young * m.poisson / ((1 + m.poisson) * (1 - 2 * m.poisson));
    t.stiffening = m.stiffening;
    t.retardation = m.retardation;
    t.muscle = muscle;
    t.fibre = normalize(fibreDir);
    s.tets.push_back(t);
    if (muscle >= 0)
      for (int k = 0; k < 4; k++)
        if (s.layer[t.i[k] - s.base()] == 1) s.nodeMuscle[t.i[k] - s.base()] = muscle;
    for (int k = 0; k < 4; k++) mass[t.i[k] - s.base()] += t.vol * m.density * .25f;
  }
  // Hexahedron between two column pairs, split into five tets.
  void cell(const Node3& a, const Node3& b, const Node3& c, const Node3& d, int parity, int muscle, Vec3 fibreDir, bool firm) {
    for (int l = 0; l < 2; l++) {
      int v[8] = {a[l], b[l], a[l + 1], b[l + 1], c[l], d[l], c[l + 1], d[l + 1]};
      static const int even[5][4] = {{0, 1, 2, 4}, {3, 1, 7, 2}, {5, 1, 4, 7}, {6, 2, 7, 4}, {1, 2, 4, 7}};
      static const int odd[5][4] = {{1, 0, 5, 3}, {2, 0, 3, 6}, {4, 0, 6, 5}, {7, 3, 5, 6}, {0, 3, 6, 5}};
      auto& tab = ((parity + l) & 1) ? odd : even;
      const SolidMaterial& m = firm ? kFirm : (l == 0 ? kMuscle : kFat);
      for (auto& t : tab) tet(v[t[0]], v[t[1]], v[t[2]], v[t[3]], m, l == 0 && !firm ? muscle : -1, fibreDir);
    }
  }

  int spring(int a, int b, bool bend) {
    s.springs.push_back({a, b, length(w.particles[a].x - w.particles[b].x), bend, false});
    return (int)s.springs.size() - 1;
  }
  int edge(int a, int b) {                    // shared structural skin spring
    for (int i = (int)s.springs.size() - 1; i >= 0; i--) {
      auto& e = s.springs[i];
      if (!e.bend && ((e.a == a && e.b == b) || (e.a == b && e.b == a))) return i;
    }
    return spring(a, b, false);
  }
  void triangle(Node3 a, Node3 b, Node3 c, Vec3 inside) {
    Vec3 A = w.particles[a[2]].x, B = w.particles[b[2]].x, C = w.particles[c[2]].x;
    if (dot(cross(B - A, C - A), (A + B + C) / 3.f - inside) < 0) std::swap(b, c);
    SoftBody::Face f = {{a[2], b[2], c[2]}, {a[1], b[1], c[1]},
                        {edge(a[2], b[2]), edge(b[2], c[2]), edge(c[2], a[2])}};
    s.faces.push_back(f);
    float area = length(cross(B - A, C - A)) / 6;
    for (int i : f.v) s.nodeArea[i - s.base()] += area;
  }
  void skinQuad(const Node3& a, const Node3& b, const Node3& c, const Node3& d, Vec3 inside) {
    triangle(a, b, d, inside);
    triangle(a, d, c, inside);
    spring(b[2], c[2], false);                // shear
  }
  void cap(const Loop& loop, Vec3 inside) {
    for (size_t i = 1; i + 1 < loop.size(); i++) triangle(loop[0], loop[i], loop[i + 1], inside);
  }

  void build();
  void limb(std::vector<Loop>& loops, const std::vector<Ring>& rings, Vec3 U, Vec3 V,
            float bulgeFront, float bulgeBack) {
    for (const Ring& g : rings) {
      Loop l;
      for (int k = 0; k < kLimbS; k++) {
        float a = 2 * kPi * k / kLimbS;
        Vec3 off = U * (std::cos(a) * g.rx) + V * (std::sin(a) * g.rz);
        float len = length(off);
        float extra = std::sin(a) > 0 ? bulgeFront * std::sin(a) : bulgeBack * -std::sin(a);
        l.push_back(column(g, {g.x, g.y, g.z}, off / len, len + extra));
      }
      loops.push_back(l);
    }
  }
};

void Mesher::build() {
  const int R = (int)(sizeof(kTorsoRings) / sizeof(Ring));
  std::vector<Loop> torso(R);
  auto hole = [](int r, int k) {              // interior nodes of the two armholes
    return (r == 5 || r == 6) && (k == 0 || k == 8);
  };
  for (int r = 0; r < R; r++) {
    const Ring& g = kTorsoRings[r];
    for (int k = 0; k < kTorso; k++) {
      if (hole(r, k)) { torso[r].push_back({-1, -1, -1}); continue; }
      float a = 2 * kPi * k / kTorso;
      Vec3 off(std::cos(a) * g.rx, 0, std::sin(a) * g.rz);
      float len = length(off);
      torso[r].push_back(column(g, {0, g.y, g.z}, off / len, len + torsoRelief(g.y, a)));
    }
  }
  const Vec3 up(0, 1, 0);
  for (int r = 0; r + 1 < R; r++) {
    const Ring &g = kTorsoRings[r], &n = kTorsoRings[r + 1];
    int prim = g.wB > .5f ? g.b : g.a;
    Vec3 inside = origin + Vec3(0, (g.y + n.y) * .5f, (g.z + n.z) * .5f);
    for (int k = 0; k < kTorso; k++) {
      int k1 = (k + 1) % kTorso;
      bool armhole = r >= 4 && r <= 6 && (k == 15 || k == 0 || k == 7 || k == 8);
      if (armhole) continue;
      float a = 2 * kPi * (k + .5f) / kTorso, front = std::sin(a), side = std::cos(a);
      int lr = side > 0 ? 0 : 1, muscle = -1;
      Vec3 fibreDir = up;
      if (prim == PELVIS) muscle = limbMuscle(lr, front < 0 ? GLUTEALS : HIP_FLEXORS);
      else if (prim == ABDOMEN) muscle = std::fabs(side) > .7f ? (lr ? OBLIQUE_R : OBLIQUE_L) : front > 0 ? ABDOMINALS : ERECTORS;
      else if (prim == THORAX) {
        if (front > 0) { muscle = g.y > 1.25f ? PECTORALS : ABDOMINALS; if (muscle == PECTORALS) fibreDir = {1, 0, 0}; }
        else muscle = g.y > 1.3f ? UPPER_BACK : ERECTORS;
      } else if (prim == NECK) muscle = front > 0 ? NECK_FLEXORS : NECK_EXTENSORS;
      cell(torso[r][k], torso[r][k1], torso[r + 1][k], torso[r + 1][k1], r + k, muscle, fibreDir, prim == HEAD);
      skinQuad(torso[r][k], torso[r][k1], torso[r + 1][k], torso[r + 1][k1], inside);
    }
  }
  cap(torso[R - 1], origin + Vec3(0, 1.68f, 0));

  for (int side = 0; side < 2; side++) {
    float m = side ? -1.f : 1.f;
    int o = side * 7;
    int U = UARM_L + o, F = FARM_L + o, H = HAND_L + o, T = THIGH_L + o, S = SHANK_L + o, Ft = FOOT_L + o;

    // ---- Arm: first loop is the rim of the armhole.
    static const int rimL[10][2] = {{7, 0}, {7, 1}, {6, 1}, {5, 1}, {4, 1}, {4, 0}, {4, 15}, {5, 15}, {6, 15}, {7, 15}};
    static const int rimR[10][2] = {{4, 8}, {4, 7}, {5, 7}, {6, 7}, {7, 7}, {7, 8}, {7, 9}, {6, 9}, {5, 9}, {4, 9}};
    std::vector<Loop> arm(1);
    for (int k = 0; k < kLimbS; k++) {
      const int* rc = side ? rimR[k] : rimL[k];
      arm[0].push_back(torso[rc[0]][rc[1]]);
    }
    std::vector<Ring> ar = {
        {1.345f, m * .212f, 0, .058f, .060f, .008f, CLAV_L + o, U, .8f},
        {1.27f, m * .229f, 0, .048f, .050f, .008f, U, U, 0},
        {1.20f, m * .245f, 0, .045f, .046f, .007f, U, U, 0},
        {1.13f, m * .262f, 0, .038f, .040f, .006f, U, F, .5f},
        {1.05f, m * .275f, 0, .042f, .043f, .006f, F, F, 0},
        {.96f, m * .290f, 0, .033f, .032f, .005f, F, F, 0},
        {.87f, m * .305f, 0, .027f, .024f, .004f, F, H, .5f},
        {.80f, m * .316f, 0, .022f, .042f, .004f, H, H, 0},
        {.73f, m * .327f, 0, .020f, .032f, .004f, H, H, 0}};
    limb(arm, ar, {1, 0, 0}, {0, 0, 1}, .004f, .003f);
    Vec3 axis(m * .25f, -1, 0);
    for (size_t r = 0; r + 1 < arm.size(); r++) {
      Vec3 inside = origin + (r == 0 ? Vec3(m * .165f, 1.33f, 0) : Vec3((ar[r - 1].x + ar[r].x) * .5f, (ar[r - 1].y + ar[r].y) * .5f, 0));
      for (int k = 0; k < kLimbS; k++) {
        int k1 = (k + 1) % kLimbS;
        float front = std::sin(2 * kPi * (k + .5f) / kLimbS);
        int muscle = r <= 1 ? limbMuscle(side, DELTOID) : r <= 3 ? limbMuscle(side, front > 0 ? BICEPS : TRICEPS)
                     : r <= 6 ? limbMuscle(side, FOREARM_M) : -1;
        cell(arm[r][k], arm[r][k1], arm[r + 1][k], arm[r + 1][k1], (int)r + k, muscle, axis, r >= 7);
        skinQuad(arm[r][k], arm[r][k1], arm[r + 1][k], arm[r + 1][k1], inside);
      }
    }
    cap(arm.back(), origin + Vec3(m * .316f, .80f, 0));

    // ---- Leg: first loop is half the torso's lower rim plus a shared crotch column.
    static Node3 crotch;
    if (side == 0) {
      crotch = {node(origin + Vec3(0, .935f, -.005f), 0, PELVIS), node(origin + Vec3(0, .885f, -.005f), 1, PELVIS),
                node(origin + Vec3(0, .862f, -.005f), 2, PELVIS)};
      anchor(crotch[0], PELVIS, PELVIS, 0);
      s.dampers.push_back({crotch[1], crotch[0]});
      s.dampers.push_back({crotch[2], crotch[1]});
    }
    static const int legL[10] = {0, 1, 2, 3, 4, -1, 12, 13, 14, 15};
    static const int legR[10] = {-1, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    std::vector<Loop> leg(1);
    for (int k = 0; k < kLimbS; k++) {
      int t = side ? legR[k] : legL[k];
      leg[0].push_back(t < 0 ? crotch : torso[0][t]);
    }
    std::vector<Ring> lr = {
        {.83f, m * .098f, 0, .084f, .088f, .014f, T, T, 0},
        {.74f, m * .098f, 0, .074f, .078f, .012f, T, T, 0},
        {.65f, m * .099f, 0, .064f, .068f, .010f, T, T, 0},
        {.56f, m * .100f, 0, .055f, .058f, .008f, T, T, 0},
        {.50f, m * .100f, 0, .050f, .054f, .006f, T, S, .5f},
        {.43f, m * .100f, -.004f, .050f, .056f, .007f, S, S, 0},
        {.34f, m * .100f, -.008f, .050f, .056f, .007f, S, S, 0},
        {.24f, m * .100f, -.004f, .040f, .043f, .006f, S, S, 0},
        {.13f, m * .100f, 0, .033f, .037f, .005f, S, S, 0}};
    limb(leg, lr, {1, 0, 0}, {0, 0, 1}, .002f, .004f);
    for (size_t r = 0; r + 1 < leg.size(); r++) {
      Vec3 inside = origin + Vec3(m * .098f, r == 0 ? .87f : (lr[r - 1].y + lr[r].y) * .5f, 0);
      for (int k = 0; k < kLimbS; k++) {
        int k1 = (k + 1) % kLimbS;
        float a = 2 * kPi * (k + .5f) / kLimbS, front = std::sin(a), outer = std::cos(a) * m;
        LimbMuscle mu;
        if (r <= 4) mu = outer > .75f ? ABDUCTORS : outer < -.75f ? ADDUCTORS
                         : r == 0 ? (front > 0 ? HIP_FLEXORS : GLUTEALS) : (front > 0 ? QUADRICEPS : HAMSTRINGS);
        else mu = front > .2f ? TIBIALIS : CALF;
        cell(leg[r][k], leg[r][k1], leg[r + 1][k], leg[r + 1][k1], (int)r + k, limbMuscle(side, mu), up, false);
        skinQuad(leg[r][k], leg[r][k1], leg[r + 1][k], leg[r + 1][k1], inside);
      }
    }
    cap(leg.back(), origin + Vec3(m * .1f, .2f, 0));

    // ---- Foot: runs forwards; the sole itself is bone geometry.
    std::vector<Ring> fr = {
        {.058f, m * .100f, -.062f, .046f, .036f, .004f, Ft, Ft, 0},
        {.074f, m * .100f, -.005f, .050f, .048f, .004f, Ft, Ft, 0},
        {.050f, m * .100f, .075f, .054f, .030f, .004f, Ft, Ft, 0},
        {.040f, m * .100f, .160f, .048f, .022f, .004f, Ft, Ft, 0}};
    std::vector<Loop> foot;
    limb(foot, fr, {1, 0, 0}, {0, 1, 0}, 0, 0);
    for (size_t r = 0; r + 1 < foot.size(); r++) {
      Vec3 inside = origin + Vec3(m * .1f, (fr[r].y + fr[r + 1].y) * .5f, (fr[r].z + fr[r + 1].z) * .5f);
      for (int k = 0; k < kLimbS; k++) {
        int k1 = (k + 1) % kLimbS;
        cell(foot[r][k], foot[r][k1], foot[r + 1][k], foot[r + 1][k1], (int)r + k, -1, {0, 0, 1}, true);
        skinQuad(foot[r][k], foot[r][k1], foot[r + 1][k], foot[r + 1][k1], inside);
      }
    }
    cap(foot.front(), origin + Vec3(m * .1f, .06f, 0));
    cap(foot.back(), origin + Vec3(m * .1f, .04f, .09f));
    // Ligamentous tie between the ankle rim and the foot.
    for (int k = 0; k < kLimbS; k++) {
      Vec3 p = w.particles[leg.back()[k][2]].x;
      int best = foot[1][0][2];
      for (auto& c : foot[1])
        if (len2(w.particles[c[2]].x - p) < len2(w.particles[best].x - p)) best = c[2];
      spring(leg.back()[k][2], best, false);
    }
  }
  // Bending resistance of the skin: springs across neighbouring triangles.
  std::vector<int> opposite(s.springs.size(), -1);
  size_t edges = s.springs.size();
  for (auto& f : s.faces)
    for (int e = 0; e < 3; e++) {
      int id = f.spring[e], o = f.v[(e + 2) % 3];
      if (id < 0 || id >= (int)edges) continue;
      if (opposite[id] < 0) opposite[id] = o;
      else if (opposite[id] != o) spring(opposite[id], o, true);
    }
}

constexpr float kTissueShare = .55f;        // largest fraction of a segment's mass
}  // namespace

SoftBody* buildSoftBody(World& w, Human& h) {
  auto st = std::make_unique<SoftBody>();
  SoftBody* t = st.get();
  t->group = h.group;
  const int base = (int)w.particles.size();
  Mesher m{w, h, *t, h.prox[PELVIS] - Vec3(0, .90f, 0), {}, {}};
  m.build();

  // Mass redistribution: the segment keeps its de Leva mass and (nearly) inertia.
  float sum[BONE_COUNT] = {0};
  for (size_t i = 0; i < m.mass.size(); i++) sum[m.bone[i]] += m.mass[i];
  for (size_t i = 0; i < m.mass.size(); i++) {
    int bone = m.bone[i];
    m.mass[i] *= std::min(1.f, kTissueShare * h.segMass[bone] / std::max(sum[bone], 1e-6f));
    w.particles[base + i].invMass = 1 / std::max(m.mass[i], .004f);
  }
  for (int bone = 0; bone < BONE_COUNT; bone++) {
    Body& b = w.bodies[h.body[bone]];
    float mass = b.mass();
    Mat3 I = b.I;
    for (size_t i = 0; i < m.mass.size(); i++) {
      if (m.bone[i] != bone) continue;
      Vec3 r = w.particles[base + i].x - b.x;
      float mp = 1 / w.particles[base + i].invMass;
      mass -= mp;
      I = I - (Mat3::diag(len2(r)) - Mat3::outer(r, r)) * mp;   // parallel axis
    }
    float minI = (b.I.c0.x + b.I.c1.y + b.I.c2.z) / 3 * .35f;
    if (I.det() <= 0 || I.c0.x < minI || I.c1.y < minI || I.c2.z < minI) I = b.I * .55f;
    b.setMass(std::max(mass, h.segMass[bone] * .45f), I);
  }
  // Rest-pose neighbours never self-collide.
  t->firstBody = h.body[0];
  t->noSelf.assign(t->nodes.size(), 0);
  for (size_t n = 0; n < t->nodes.size(); n++) {
    Vec3 p = w.particles[t->nodes[n]].x;
    for (int i = t->firstBody; i < (int)w.bodies.size() && i < 64; i++) {
      const Body& b = w.bodies[i];
      for (int k = 0; k < b.shapes; k++) {
        Vec3 c = closestOnSegment(p, b.toWorld(b.shape[k].a), b.toWorld(b.shape[k].b));
        if (length(p - c) < b.shape[k].r + b.fleshPad + .055f) t->noSelf[n] |= 1ull << i;
      }
    }
  }
  Particle dummy;
  dummy.group = h.group;
  dummy.x = dummy.prev = {0, 1, 0};
  dummy.radius = 0;
  t->dummy = w.addParticle(dummy);
  t->normals.assign(t->nodes.size(), {});
  t->underNormals.assign(t->nodes.size(), {});
  t->buildBatches(w);
  w.constraints.push_back(std::move(st));
  return t;
}
}  // namespace irag
