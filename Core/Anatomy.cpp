#include "Anatomy.h"
namespace irag {

const char* const kBoneNames[BONE_COUNT] = {
    "pelvis", "lumbar spine", "ribcage", "cervical spine", "skull",
    "L clavicle", "L humerus", "L forearm", "L hand", "L femur", "L tibia", "L foot",
    "R clavicle", "R humerus", "R forearm", "R hand", "R femur", "R tibia", "R foot"};

namespace {
// Mass fraction, COM position along the bone and radii of gyration (fraction of
// length) from de Leva 1996 (male). Clavicle/neck are carved from trunk/head.
struct Seg { Vec3 p, d; float massPct, com, rgT, rgL, core, flesh, bone; };
const Seg kAxial[5] = {
    {{0, .90f, 0}, {0, 1.02f, 0}, 11.17f, .5f, .90f, .90f, .085f, .105f, .060f},
    {{0, 1.02f, 0}, {0, 1.18f, 0}, 16.33f, .5f, .75f, .75f, .085f, .100f, .025f},
    {{0, 1.18f, 0}, {0, 1.47f, 0}, 14.96f, .55f, .45f, .45f, .095f, .120f, .070f},
    {{0, 1.47f, 0}, {0, 1.58f, 0}, 1.20f, .5f, .40f, .30f, .040f, .048f, .018f},
    {{0, 1.58f, .01f}, {0, 1.72f, .01f}, 5.74f, .45f, .60f, .55f, .075f, .085f, .070f}};
// Left side; mirrored for the right.
const Seg kLimb[7] = {
    {{.03f, 1.43f, .02f}, {.18f, 1.43f, 0}, .5f, .5f, .29f, .1f, .025f, .030f, .008f},
    {{.19f, 1.42f, 0}, {.225f, 1.13f, 0}, 2.71f, .577f, .277f, .158f, .032f, .045f, .013f},
    {{.225f, 1.13f, 0}, {.242f, .87f, 0}, 1.62f, .457f, .270f, .121f, .026f, .035f, .012f},
    {{.242f, .87f, 0}, {.25f, .72f, 0}, .61f, .60f, .40f, .28f, .022f, .026f, .012f},
    {{.095f, .92f, 0}, {.10f, .50f, 0}, 14.16f, .41f, .329f, .149f, .050f, .072f, .017f},
    {{.10f, .50f, 0}, {.10f, .09f, 0}, 4.33f, .446f, .252f, .103f, .035f, .048f, .016f},
    {{.10f, .07f, -.03f}, {.10f, .035f, .15f}, 1.37f, .44f, .251f, .124f, .033f, .040f, .018f}};

float rad(float d) { return d * 3.14159265f / 180.f; }
}  // namespace

Human buildSkeleton(World& w, Vec3 origin, float totalMass) {
  Human h;
  h.group = w.addGroup();
  for (int i = 0; i < BONE_COUNT; i++) {
    bool right = i >= CLAV_R;
    Seg s = i < 5 ? kAxial[i] : kLimb[(i - 5) % 7];
    if (right) { s.p.x = -s.p.x; s.d.x = -s.d.x; }
    Vec3 p = s.p + origin, d = s.d + origin;
    float L = length(d - p), m = s.massPct * .01f * totalMass;
    Vec3 axis = (d - p) / L;
    float It = m * (s.rgT * L) * (s.rgT * L), Il = m * (s.rgL * L) * (s.rgL * L);
    // Floor the inertia at that of a solid cylinder of the core radius.
    It = std::max(It, m * s.core * s.core * .5f);
    Il = std::max(Il, m * s.core * s.core * .5f);
    Body b;
    b.x = b.xPrev = p + axis * (L * s.com);
    b.setMass(m, Mat3::diag(It) + Mat3::outer(axis, axis) * (Il - It));
    b.radius = s.core;
    b.fleshRadius = s.flesh;
    float inset = std::min(s.core * .7f, L * .35f);
    b.a = p + axis * inset - b.x;
    b.b = d - axis * inset - b.x;
    if (i == PELVIS) { b.a = Vec3(-.06f, 0, 0); b.b = Vec3(.06f, 0, 0); }
    if (i == THORAX) { b.a = {0, -.06f, 0}; b.b = {0, .07f, 0}; }
    b.group = h.group;
    h.body[i] = w.addBody(b);
    h.prox[i] = p;
    h.dist[i] = d;
    h.segMass[i] = m;
    h.boneRadius[i] = s.bone;
  }

  auto js = std::make_unique<JointSet>();
  js->group = h.group;
  auto add = [&](int pb, int cb, Vec3 at, Vec3 lo, Vec3 hi, float k, float tmax, float damp) {
    Joint j;
    j.parent = h.body[pb];
    j.child = h.body[cb];
    j.rp = at - w.bodies[j.parent].x;
    j.rc = at - w.bodies[j.child].x;
    j.lo = {rad(lo.x), rad(lo.y), rad(lo.z)};
    j.hi = {rad(hi.x), rad(hi.y), rad(hi.z)};
    j.toneK = k;
    j.toneMax = tmax;
    j.damping = damp;
    js->joints.push_back(j);
  };
  // Positive X rotation swings a hanging limb backwards (and bends the spine forwards).
  add(PELVIS, ABDOMEN, h.prox[ABDOMEN], {-15, -10, -20}, {40, 10, 20}, 90, 45, 6);
  add(ABDOMEN, THORAX, h.prox[THORAX], {-10, -30, -20}, {30, 30, 20}, 90, 45, 6);
  add(THORAX, NECK, h.prox[NECK], {-30, -40, -30}, {30, 40, 30}, 18, 9, 1.2f);
  add(NECK, HEAD, h.prox[HEAD], {-25, -40, -15}, {25, 40, 15}, 12, 7, .8f);
  for (int side = 0; side < 2; side++) {
    int o = side * 7;
    float m = side ? -1.f : 1.f;
    auto ab = [&](float lo, float hi) { return side ? Vec3(-hi, 0, -lo) : Vec3(lo, 0, hi); };
    auto lim = [&](float x0, float x1, float tw, float z0, float z1, Vec3& lo, Vec3& hi) {
      Vec3 z = ab(z0, z1);
      lo = {x0, -tw, z.x};
      hi = {x1, tw, z.z};
      (void)m;
    };
    Vec3 lo, hi;
    lim(-10, 10, 10, -10, 25, lo, hi);
    add(THORAX, CLAV_L + o, h.prox[CLAV_L + o], lo, hi, 120, 45, 4);
    lim(-150, 50, 70, -15, 150, lo, hi);
    add(CLAV_L + o, UARM_L + o, h.prox[UARM_L + o], lo, hi, 8, 6, 1.5f);
    add(UARM_L + o, FARM_L + o, h.prox[FARM_L + o], {-145, -80, 0}, {0, 80, 0}, 5, 4, .8f);
    lim(-70, 70, 10, -30, 20, lo, hi);
    add(FARM_L + o, HAND_L + o, h.prox[HAND_L + o], lo, hi, 2, 1.5f, .3f);
    lim(-115, 20, 40, -25, 45, lo, hi);
    add(PELVIS, THIGH_L + o, h.prox[THIGH_L + o], lo, hi, 30, 22, 5);
    add(THIGH_L + o, SHANK_L + o, h.prox[SHANK_L + o], {0, -5, 0}, {145, 5, 0}, 22, 16, 3);
    lim(-20, 45, 10, -20, 20, lo, hi);
    add(SHANK_L + o, FOOT_L + o, h.prox[SHANK_L + o] + (h.dist[SHANK_L + o] - h.prox[SHANK_L + o]), lo, hi, 25, 14, 2);
  }
  h.joints = js.get();
  w.constraints.push_back(std::move(js));

  auto t = std::make_unique<Tether>();
  t->group = h.group;
  t->body = h.body[THORAX];
  Vec3 at = h.dist[THORAX];
  t->local = at - w.bodies[t->body].x;
  t->anchor = at + Vec3(0, 1.4f, 0);
  t->length = 1.4f - .004f;
  h.tether = t.get();
  w.constraints.push_back(std::move(t));
  return h;
}

// XPBD angular correction: rotates child by -err relative to parent.
static float angular(Body& a, Body& b, Vec3 err, float alpha, float h, float maxLambda) {
  float c = length(err);
  if (c < 1e-6f) return 0;
  Vec3 n = err / c;
  float w = dot(n, a.applyInvI(n)) + dot(n, b.applyInvI(n));
  float l = std::min(c / (w + alpha / (h * h)), maxLambda);
  a.q.addRotation(a.applyInvI(n * l));
  b.q.addRotation(b.applyInvI(n * -l));
  return l;
}

void JointSet::solve(World& w, float h) {
  for (auto& j : joints) {
    Body &a = w.bodies[j.parent], &b = w.bodies[j.child];

    // Swing-twist decomposition of the relative rotation about the bone (Y) axis.
    Quat rel = a.q.conj() * b.q;
    Quat tw(0, rel.y, 0, rel.w);
    float n = std::sqrt(tw.y * tw.y + tw.w * tw.w);
    if (n < 1e-6f) tw = Quat();
    else { tw.y /= n; tw.w /= n; }
    Vec3 swing = (rel * tw.conj()).rotVec();
    float twist = tw.rotVec().y;

    float lax = j.ligament * .7f;
    Vec3 lo = j.lo - Vec3(lax, lax, lax), hi = j.hi + Vec3(lax, lax, lax);
    Vec3 cs(clampf(swing.x, lo.x, hi.x), 0, clampf(swing.z, lo.z, hi.z));
    // Elliptical cone for ball joints, so combined flexion+abduction is limited.
    float ex = cs.x >= 0 ? hi.x : -lo.x, ez = cs.z >= 0 ? hi.z : -lo.z;
    if (ex > .15f && ez > .15f) {
      float e = (cs.x / ex) * (cs.x / ex) + (cs.z / ez) * (cs.z / ez);
      if (e > 1) cs *= 1 / std::sqrt(e);
    }
    float ct = clampf(twist, lo.y, hi.y);
    Quat target = Quat::fromRotVec(cs) * Quat::fromRotVec({0, ct, 0});
    Vec3 err = a.q.rotate((rel * target.conj()).rotVec());
    float v = length(err);
    j.violation = std::max(j.violation, v);
    angular(a, b, err, 2e-5f, h, 1e9f);

    // Muscle tone toward the rest pose, torque-limited: lambda <= tau*h^2.
    float k = j.toneK * j.health * (1 - j.ligament);
    if (k > 0) {
      Vec3 drive = a.q.rotate((a.q.conj() * b.q).rotVec());
      angular(a, b, drive, 1 / k, h, j.toneMax * j.health * h * h);
    }

    // Point-to-point attachment.
    Vec3 ra = a.q.rotate(j.rp), rb = b.q.rotate(j.rc);
    Vec3 d = (b.x + rb) - (a.x + ra);
    float c = length(d);
    if (c > 1e-6f) {
      Vec3 dn = d / c;
      float wt = a.genInvMass(ra, dn) + b.genInvMass(rb, dn);
      float alpha = j.ligament > .8f ? 3e-6f : 0;   // subluxation
      float l = c / (wt + alpha / (h * h));
      a.applyPositional(dn * l, ra);
      b.applyPositional(dn * -l, rb);
    }
  }
}

void JointSet::velocity(World& w, float h) {
  for (auto& j : joints) {
    Body &a = w.bodies[j.parent], &b = w.bodies[j.child];
    Vec3 dw = b.w - a.w;
    float m = length(dw);
    if (m < 1e-6f) continue;
    Vec3 n = dw / m;
    float wt = dot(n, a.applyInvI(n)) + dot(n, b.applyInvI(n));
    Vec3 L = n * (m * std::min(j.damping * h * wt, 1.f) / wt);
    a.w += a.applyInvI(L);
    b.w -= b.applyInvI(L);
  }
}

void Tether::solve(World& w, float h) {
  if (!active) return;
  Body& b = w.bodies[body];
  Vec3 r = b.q.rotate(local), d = b.x + r - anchor;
  float l = irag::length(d);
  if (l <= length) return;
  Vec3 n = d / l;
  float wt = b.genInvMass(r, n);
  b.applyPositional(n * (-(l - length) / (wt + 2e-5f / (h * h))), r);
  b.v *= .9995f;
}
}  // namespace irag
