// Composition root: world, humans, player, items, inventory.
#pragma once
#include <memory>
#include "Damage.h"
#include "Motor.h"
#include "Items.h"
#include "Player.h"
namespace irag {

struct Npc {
  Human human;
  SoftBody* tissue = nullptr;
  MuscleState muscles;
  Motor motor;
  DamageSystem damage;
};

struct Simulation {
  World world;
  EventQueue events;
  std::vector<std::unique_ptr<Npc>> npcs;
  Player player;
  Inventory inventory;
  Grab grab;
  GrabConstraint* grabConstraint = nullptr;
  int qualityHold = 0;
  int substeps = 8;
  bool adaptive = true;
  float accumulator = 0, stepMs = 0;
  static constexpr float kStep = 1.f / 60.f;

  Simulation();
  Npc& spawnNpc(Vec3 at);
  void setMotor(bool on);
  // Real frame time in; runs fixed 60 Hz steps.
  void advance(float frameDt);
  void tick();                       // exactly one fixed step
  void explode(Vec3 at, float tntKg);
};
}  // namespace irag
