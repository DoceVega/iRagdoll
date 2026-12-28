#include "Anatomy.h"
namespace irag {

const char* const kBoneNames[BONE_COUNT] = {
    "pelvis", "lumbar spine", "ribcage", "cervical spine", "skull",
    "L clavicle", "L humerus", "L forearm", "L hand", "L femur", "L tibia", "L foot",
    "R clavicle", "R humerus", "R forearm", "R hand", "R femur", "R tibia", "R foot"};

namespace {
// Mass fraction, COM position along the bone and radii of gyration (fraction of
// length) from de Leva 1996 (male). Clavicle/neck are carved from trunk/head.
struct Seg { Vec3 p, d; float massPct, com, rgT, rgL, core, pad, bone; };
const Seg kAxial[5] = {
    {{0, .90f, 0}, {0, 1.02f, 0}, 11.17f, .5f, .90f, .90f, .070f, .030f, .060f},
    {{0, 1.02f, 0}, {0, 1.18f, 0}, 16.33f, .5f, .75f, .75f, .070f, .022f, .025f},
    {{0, 1.18f, 0}, {0, 1.47f, 0}, 14.96f, .55f, .45f, .45f, .055f, .030f, .070f},
    {{0, 1.47f, 0}, {0, 1.58f, 0}, 1.20f, .5f, .40f, .30f, .035f, .010f, .018f},
    {{0, 1.58f, .01f}, {0, 1.72f, .01f}, 5.74f, .45f, .60f, .55f, .072f, .012f, .070f}};
// Left side; mirrored for the right. Arms rest slightly abducted.
const Seg kLimb[7] = {
    {{.03f, 1.43f, .02f}, {.18f, 1.43f, 0}, .5f, .5f, .29f, .1f, .018f, .008f, .008f},
    {{.19f, 1.41f, 0}, {.262f, 1.13f, 0}, 2.71f, .577f, .277f, .158f, .024f, .018f, .013f},
    {{.262f, 1.13f, 0}, {.305f, .87f, 0}, 1.62f, .457f, .270f, .121f, .021f, .013f, .012f},
    {{.305f, .87f, 0}, {.328f, .72f, 0}, .61f, .60f, .40f, .28f, .017f, .006f, .012f},
    {{.095f, .92f, 0}, {.10f, .50f, 0}, 14.16f, .41f, .329f, .149f, .040f, .030f, .017f},
    {{.10f, .50f, 0}, {.10f, .09f, 0}, 4.33f, .446f, .252f, .103f, .030f, .018f, .016f},
    {{.10f, .09f, 0}, {.10f, .03f, .15f}, 1.37f, .44f, .251f, .124f, .025f, .008f, .018f}};

float rad(float d) { return d * 3.14159265f / 180.f; }
}  // namespace

Human buildSkeleton(World& w, Vec3 origin, float totalMass) {
  Human h;
  h.group = w.addGroup();
  for (int i = 0; i < BONE_COUNT; i++) {
    bool right = i >= CLAV_R;
    int kind = i < 5 ? -1 : (i - 5) % 7;
    Seg s = i < 5 ? kAxial[i] : kLimb[kind];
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
    b.fleshPad = s.pad;
    b.group = h.group;
    auto shape = [&](Vec3 a, Vec3 c, float r) { b.addShape(a + origin - b.x, c + origin - b.x, r); };
    float inset = std::min(s.core * .9f, L * .3f);
    if (i == PELVIS) {                        // sacrum bar and two iliac wings
      shape({-.085f, .93f, 0}, {.085f, .93f, 0}, .055f);
      shape({-.10f, .93f, 0}, {-.11f, 1.00f, -.02f}, .035f);
      shape({.10f, .93f, 0}, {.11f, 1.00f, -.02f}, .035f);
    } else if (i == THORAX) {                 // rib cage and thoracic spine
      shape({-.075f, 1.23f, 0}, {-.085f, 1.37f, 0}, .050f);
      shape({.075f, 1.23f, 0}, {.085f, 1.37f, 0}, .050f);
      shape({0, 1.25f, .045f}, {0, 1.38f, .040f}, .050f);
      shape({0, 1.22f, -.045f}, {0, 1.43f, -.040f}, .045f);
    } else if (i == HEAD) {                   // cranium and jaw
      shape({0, 1.67f, .008f}, {0, 1.67f, .008f}, .078f);
      shape({0, 1.615f, .035f}, {0, 1.615f, .035f}, .045f);
    } else if (kind == 6) {                   // foot: two arches, flat sole at y=0
      float x = right ? -.10f : .10f;
      shape({x - .030f, .022f, -.050f}, {x - .038f, .022f, .135f}, .022f);
      shape({x + .030f, .022f, -.050f}, {x + .038f, .022f, .135f}, .022f);
    } else {
      b.addShape(p + axis * inset - b.x, d - axis * inset - b.x, s.core);
    }
    if (kind == 6) { b.friction = .9f; b.restitution = 0; }
    h.body[i] = w.addBody(b);
    h.prox[i] = p;
    h.dist[i] = d;
    h.segMass[i] = m;
    h.boneRadius[i] = s.bone;
  }

  auto js = std::make_unique<JointSet>();
  js->group = h.group;
  auto add = [&](int pb, int cb, Vec3 lo, Vec3 hi, float damp) {
    Joint j;
    j.parent = h.body[pb];
    j.child = h.body[cb];
    j.childBone = cb;
    j.rp = h.prox[cb] - w.bodies[j.parent].x;
    j.rc = h.prox[cb] - w.bodies[j.child].x;
    j.lo = {rad(lo.x), rad(lo.y), rad(lo.z)};
    j.hi = {rad(hi.x), rad(hi.y), rad(hi.z)};
    j.damping = damp;
    js->joints.push_back(j);
  };
  // Positive X rotation swings a hanging limb backwards (and bends the spine forwards).
  add(PELVIS, ABDOMEN, {-15, -10, -20}, {40, 10, 20}, 6);
  add(ABDOMEN, THORAX, {-10, -30, -20}, {30, 30, 20}, 6);
  add(THORAX, NECK, {-30, -40, -30}, {30, 40, 30}, 1.2f);
  add(NECK, HEAD, {-25, -40, -15}, {25, 40, 15}, .8f);
  for (int side = 0; side < 2; side++) {
    int o = side * 7;
    auto lim = [&](int pb, int cb, float x0, float x1, float tw, float z0, float z1, float damp) {
      // Abduction is +z on the left and -z on the right.
      add(pb, cb, {x0, -tw, side ? -z1 : z0}, {x1, tw, side ? -z0 : z1}, damp);
    };
    lim(THORAX, CLAV_L + o, -10, 10, 10, -10, 25, 4);
    lim(CLAV_L + o, UARM_L + o, -150, 50, 70, -20, 140, 1.5f);
    lim(UARM_L + o, FARM_L + o, -145, 0, 80, -1, 1, .8f);
    lim(FARM_L + o, HAND_L + o, -70, 70, 10, -30, 20, .3f);
    lim(PELVIS, THIGH_L + o, -115, 20, 40, -25, 45, 3);
    lim(THIGH_L + o, SHANK_L + o, 0, 145, 5, -1, 1, 2);
    lim(SHANK_L + o, FOOT_L + o, -30, 45, 10, -20, 20, 1.5f);
  }
  h.joints = js.get();
  w.constraints.push_back(std::move(js));
  return h;
}

// XPBD angular correction: rotates child by -err relative to parent.
static float angular(Body& a, Body& b, Vec3 n, float c, float alpha, float h, float maxLambda, bool holdB = false) {
  float w = dot(n, a.applyInvI(n)) + (holdB ? 0 : dot(n, b.applyInvI(n)));
  float l = std::min(c / (w + alpha / (h * h)), maxLambda);
  a.q.addRotation(a.applyInvI(n * l));
  if (!holdB) b.q.addRotation(b.applyInvI(n * -l));
  return l;
}

static void attach(World& w, Joint& j, float h) {
  Body &a = w.bodies[j.parent], &b = w.bodies[j.child];
  Vec3 ra = a.q.rotate(j.rp), rb = b.q.rotate(j.rc);
  Vec3 d = (b.x + rb) - (a.x + ra);
  float c = length(d);
  if (c < 1e-6f) return;
  Vec3 n = d / c;
  float wt = a.genInvMass(ra, n) + b.genInvMass(rb, n);
  // Subluxation; or a fracture, whose fragments can slide and override instead
  // of carrying axial load.
  float alpha = j.broken ? 2.5e-4f : j.ligament > .8f ? 3e-6f : 0;
  float l = c / (wt + alpha / (h * h));
  a.applyPositional(n * l, ra);
  b.applyPositional(n * -l, rb);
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
    if (v > 1e-6f) angular(a, b, err / v, v, 2e-5f, h, 1e9f);

    // Motor: implicit spring toward the target, lambda <= tau_max * h^2.
    if (j.stiffness > 0) {
      Vec3 e = ((a.q.conj() * b.q) * Quat::fromRotVec(j.target).conj()).rotVec();
      for (int k = 0; k < 3; k++) {
        float c = e[k], limit = c > 0 ? j.maxNeg[k] : j.maxPos[k];
        float t = 0;
        if (std::fabs(c) > 1e-6f && limit > 0) {
          Vec3 axis;
          axis[k] = 1;
          float l = angular(a, b, a.q.rotate(axis) * (c > 0 ? 1.f : -1.f), std::fabs(c), 1 / j.stiffness, h, limit * h * h, j.planted && k == 0);
          t = (c > 0 ? -l : l) / (h * h);
        }
        j.torque[k] += (t - j.torque[k]) * .02f;
      }
    } else j.torque = {};
    attach(w, j, h);
  }
  // Second sweep from the extremities inwards keeps long loaded chains tight.
  for (size_t i = joints.size(); i-- > 0;) attach(w, joints[i], h);
}

void JointSet::velocity(World& w, float h) {
  for (auto& j : joints) {
    Body &a = w.bodies[j.parent], &b = w.bodies[j.child];
    Vec3 dw = b.w - a.w;
    float m = length(dw);
    if (m < 1e-6f) continue;
    Vec3 n = dw / m;
    float wt = dot(n, a.applyInvI(n)) + dot(n, b.applyInvI(n));
    Vec3 L = n * (m * std::min((j.damping + j.motorDamping) * h * wt, 1.f) / wt);
    a.w += a.applyInvI(L);
    b.w -= b.applyInvI(L);
  }
}
}  // namespace irag
