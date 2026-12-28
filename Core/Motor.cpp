#include "Motor.h"
namespace irag {

void Motor::update(World& w, Human& h, const std::vector<int>& nodes, MuscleState& ms, float dt) {
  // Centre of mass over bones (including fracture fragments) and tissue.
  Vec3 mx, mv;
  float m = 0;
  for (const Body& b : w.bodies)
    if (b.group == h.group) { float k = b.mass(); mx += b.x * k; mv += b.v * k; m += k; }
  for (int id : nodes) {
    const Particle& p = w.particles[id];
    if (p.invMass <= 0) continue;
    float k = 1 / p.invMass;
    mx += p.x * k; mv += p.v * k; m += k;
  }
  com = mx / m;
  comVel = mv / m;
  for (int s = 0; s < 2; s++) {
    float f = w.bodies[h.body[FOOT_L + s * 7]].floorImpulse / dt;
    load[s] += (f - load[s]) * .15f;
  }

  const Body& pelvis = w.bodies[h.body[PELVIS]];
  const Body& chest = w.bodies[h.body[THORAX]];
  if (!enabled) state = Off;
  else if (state == Off) state = Standing;
  if (state == Standing && (pelvis.x.y < .66f || chest.q.rotate({0, 1, 0}).y < .55f)) state = Fallen;

  // Support centre between the ankles, expressed in the stance heading.
  const Body &fl = w.bodies[h.body[FOOT_L]], &fr = w.bodies[h.body[FOOT_R]];
  Vec3 fwd = fl.q.rotate({0, 0, 1}) + fr.q.rotate({0, 0, 1});
  fwd.y = 0;
  fwd = normalize(fwd);
  Vec3 side(fwd.z, 0, -fwd.x);      // +x of the body
  Vec3 al = fl.toWorld(h.prox[FOOT_L] - (h.prox[FOOT_L] + (h.dist[FOOT_L] - h.prox[FOOT_L]) * .44f));
  Vec3 ar = fr.toWorld(h.prox[FOOT_R] - (h.prox[FOOT_R] + (h.dist[FOOT_R] - h.prox[FOOT_R]) * .44f));
  Vec3 support = (al + ar) * .5f + fwd * .035f;
  float omega = std::sqrt(9.81f / std::max(com.y, .3f));
  capture = com + comVel * (1 / omega);
  Vec3 e = capture - support;
  float ex = dot(e, side), ez = dot(e, fwd);
  error = std::sqrt(ex * ex + ez * ez);

  if (state == Off) {
    for (Joint& j : h.joints->joints) { j.stiffness = 0; j.motorDamping = 0; }
  } else {
    bool up = state == Standing;
    applyStrength(h, ms, up ? 1.f : .05f);
    // Ankle strategy: shift the centre of pressure; hip strategy when that is not enough.
    float ax = clampf(1.5f * ez, -.15f, .15f), az = clampf(-1.5f * ex, -.15f, .15f);
    auto beyond = [](float v, float d) { return v > d ? v - d : (v < -d ? v + d : 0.f); };
    float vx = dot(comVel, side) / omega, vz = dot(comVel, fwd) / omega;   // dynamic part only
    float hx = clampf(-3.f * beyond(vz, .03f), -.45f, .2f), hz = clampf(1.5f * beyond(vx, .03f), -.2f, .2f);
    for (Joint& j : h.joints->joints) {
      if (j.broken) continue;
      int b = j.childBone, limb = b < 5 ? -1 : (b - 5) % 7;
      j.target = {};
      float k = 40;
      if (b == ABDOMEN || b == THORAX) k = 900;
      else if (b == NECK) k = 70;
      else if (b == HEAD) k = 45;
      else if (limb == 0) k = 400;
      else if (limb == 1) k = 60;
      else if (limb == 2) k = 30;
      else if (limb == 3) k = 6;
      else if (limb == 4) { k = 1400; if (up) j.target = {hx, 0, hz - az}; }
      else if (limb == 5) k = 1400;
      else if (limb == 6) { k = 900; if (up) j.target = {ax, 0, az}; }
      if (!up) k *= .08f;
      j.planted = false;
      if (limb == 6) {
        // A loaded foot is held by the floor. That is only valid while the ankle
        // torque keeps the centre of pressure inside the sole, so cap it there.
        float f = load[b >= CLAV_R];
        j.planted = up && f > 60;
        j.maxPos.x = std::min(j.maxPos.x, f * .11f);
        j.maxNeg.x = std::min(j.maxNeg.x, f * .06f);
      }
      j.stiffness = k * (1 - .9f * j.ligament);
      j.motorDamping = k * (limb == 6 ? .09f : .06f);
    }
  }
  // A balancing body is never put to sleep: standing must stay an active process.
  w.groups[h.group].canSleep = state != Standing;
  updateActivation(h, ms, dt);
}
}  // namespace irag
