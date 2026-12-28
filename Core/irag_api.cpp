#include "irag_api.h"
#include <cstdio>
#include "MeshBuilder.h"
using namespace irag;

struct IRag {
  std::unique_ptr<Simulation> sim = std::make_unique<Simulation>();
  FrameMesh mesh;
  int view = 0;
  std::string hud;
  std::vector<std::pair<std::string, float>> log;
};

extern "C" {
IRag* irag_create(void) { return new IRag; }
void irag_destroy(IRag* a) { delete a; }

void irag_advance(IRag* a, float dt) {
  Simulation& s = *a->sim;
  for (auto& l : a->log) l.second -= dt;
  s.advance(std::min(dt, .1f));
  for (const Event& e : s.events.items) {
    std::string t;
    if (e.type == Event::Fracture) t = std::string("Fracture: ") + kBoneNames[e.bone];
    if (e.type == Event::Ligament && e.bone >= 0) t = std::string("Ligament damage: ") + kBoneNames[e.bone];
    if (!t.empty()) a->log.push_back({t, 4});
  }
  s.events.items.clear();
  while (!a->log.empty() && (a->log.front().second <= 0 || a->log.size() > 4)) a->log.erase(a->log.begin());
}

void irag_move(IRag* a, float x, float z) { a->sim->player.moveX = x; a->sim->player.moveZ = z; }
void irag_look(IRag* a, float y, float p) { a->sim->player.look(y, p); }
void irag_use(IRag* a) {
  Simulation& s = *a->sim;
  if (s.grab.active()) s.grab.release();
  else s.inventory.selected().use(s);
}

// Release, else pick up the loose item in view, else take hold of the body.
void irag_grab(IRag* a) {
  Simulation& s = *a->sim;
  if (s.grab.active()) { s.grab.release(); return; }
  Vec3 o = s.player.eye(), d = s.player.forward();
  for (size_t i = 0; i < s.inventory.items.size(); i++) {
    Item& it = *s.inventory.items[i];
    int id = it.pickupBody();
    if (id < 0) continue;
    Vec3 to = s.world.bodies[id].x - o;
    float t = dot(to, d);
    if (t > 0 && t < 2.6f && length(to - d * t) < .35f) {
      it.pickUp(s);
      s.inventory.select((int)i);
      return;
    }
  }
  RayHit h = raycastBodies(s.world, o, d, 3.f);
  // Prefer the skin node under the crosshair; fall back to the bone.
  int best = -1;
  float bt = 3.f;
  for (auto& n : s.npcs)
    for (int id : n->tissue->nodes) {
      Vec3 to = s.world.particles[id].x - o;
      float t = dot(to, d);
      if (t > 0 && t < bt && length(to - d * t) < .05f) { bt = t; best = id; }
    }
  if (best >= 0) {
    s.grab.body = s.world.particles[best].body;
    s.grab.particle = best;
    s.grab.local = s.world.bodies[s.grab.body].toLocal(s.world.particles[best].x);
    s.grab.distance = std::max(bt, .5f);
  } else if (h.body >= 0) {
    s.grab.body = h.body;
    s.grab.particle = -1;
    s.grab.local = s.world.bodies[h.body].toLocal(h.point);
    s.grab.distance = std::max(h.t, .5f);
  }
}

void irag_select(IRag* a, int i) { a->sim->inventory.select(i); }
void irag_reset(IRag* a) {
  auto next = std::make_unique<Simulation>();
  next->player = a->sim->player;
  next->substeps = a->sim->substeps;
  next->inventory.current = a->sim->inventory.current;
  a->sim = std::move(next);
  a->log.clear();
}
void irag_toggle_motor(IRag* a) { a->sim->setMotor(!a->sim->npcs[0]->motor.enabled); }
void irag_cycle_view(IRag* a) { a->view = (a->view + 1) % 3; }
int irag_motor_on(const IRag* a) { return a->sim->npcs[0]->motor.enabled; }

IRagFrame irag_frame(IRag* a, float aspect) {
  buildFrame(*a->sim, a->mesh, aspect, a->view);
  IRagFrame f;
  f.vertices = &a->mesh.verts[0].px;
  f.vertexCount = (int)a->mesh.verts.size();
  f.shadowStart = a->mesh.shadowStart;
  f.viewStart = a->mesh.viewStart;
  std::copy(a->mesh.viewProj, a->mesh.viewProj + 16, f.viewProj);
  return f;
}
int irag_slot(const IRag* a) { return a->sim->inventory.current; }
int irag_holding(const IRag* a) { return a->sim->grab.active(); }
const char* irag_hud(IRag* a) {
  Simulation& s = *a->sim;
  char line[192];
  const Npc& n = *s.npcs[0];
  const char* state[] = {"standing", "fallen", "motor off"};
  float total = n.motor.load[0] + n.motor.load[1];
  int left = total > 1 ? int(100 * n.motor.load[0] / total + .5f) : 0;
  snprintf(line, sizeof line, "physics %.1f ms | %d substeps%s\n%s | feet L %d%% R %d%% | %.0f N", s.stepMs, s.substeps,
           s.world.groups[n.human.group].asleep ? " | asleep" : "", state[n.motor.state], left,
           total > 1 ? 100 - left : 0, total);
  a->hud = line;
  for (auto& l : a->log) a->hud += "\n" + l.first;
  return a->hud.c_str();
}
}
