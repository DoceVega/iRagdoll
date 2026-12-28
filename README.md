# iRagdoll 0.1

First-person human physics test room for iPhone. One simulated human, no AI.

## Install (Windows, no Mac needed)
1. GitHub → **Actions** → latest **iOS** run → download **iRagdoll-unsigned-ipa**, unzip.
2. Sideload `iRagdoll.ipa` with [Sideloadly](https://sideloadly.io) or AltStore and your Apple ID.
3. On the iPhone: Settings → General → VPN & Device Management → trust your Apple ID. On iOS 16+ also enable Developer Mode (Privacy & Security).

A free Apple ID signature lasts 7 days; re-sideload after that. Requires iOS 16+.

On a Mac: `brew install xcodegen && xcodegen generate`, open the project, choose a team, run.
Physics only, any OS with a C++17 compiler: `make test`.

## Controls (landscape)
Left half: move. Right half: look. **USE** fire / throw. **GRAB** drag the body or pick up the ball (tap again to release).
**GUN / BALL / FRAG** switch item. **DROP** releases the harness. **RESET** restores the body. **BONES** shows the skeleton.

## Layout
| Path | Module |
|---|---|
| `Core/World` | XPBD solver, collision, friction, sleeping. No knowledge of anatomy |
| `Core/Anatomy` | Skeleton, anthropometry, joint limits, muscle tone, harness |
| `Core/SoftTissue` | Tetrahedral flesh, skin membrane, bone anchors |
| `Core/Damage` | Loads, fracture, ligament, muscle and tissue damage |
| `Core/Items` | Item interface, handgun, throwables, inventory, grab |
| `Core/Player`, `Core/Events` | Controller, event queue |
| `Core/MeshBuilder` | State to triangles (no graphics API) |
| `Core/irag_api` | C interface used by the app |
| `App/` | Swift, Metal, touch input |

Multiple humans: `Simulation::spawnNpc`. New item: subclass `Item`. New constraint: subclass `ConstraintSet`.

## Physics
- **Integration:** XPBD, semi-implicit prediction, fixed 60 Hz step split into 6–10 substeps (adaptive), one Gauss-Seidel pass each (Müller et al. 2020; Macklin et al. 2019). Implicit gyroscopic term.
- **Skeleton:** 19 rigid bones, full 3×3 inertia tensors, segment mass and radii of gyration from de Leva 1996 (75 kg male). Swing-twist joint limits with elliptical cones; torque-limited muscle tone.
- **Soft tissue:** ~1,570 nodes, ~4,640 linear tetrahedra, stable Neo-Hookean constraints (Macklin & Müller 2021). Muscle layer E = 60 kPa, fat layer 30 kPa, ν = 0.45, mass-spring skin, viscous damping. Deep nodes anchored two-way to bones. Tissue mass and inertia are subtracted from the bones, so the total stays 75 kg.
- **Contacts:** capsules and nodes, Coulomb friction, restitution.
- **Handgun:** 8 g at 360 m/s, drag dv/dx = −kv in tissue, momentum handed to tissue and bone, bone energy can fracture it.
- **Explosive:** 0.5 kg TNT equivalent, Kinney–Graham impulse against exposed skin area.
- **Damage:** low-passed contact force against bone tolerances. Humerus, forearm, femur and tibia split into two bodies with a loose joint. Joints forced past range gain laxity. Overstrained tetrahedra soften and keep a dent. All of it reduces muscle drive.

## Approximations and limits
- Material values, fracture loads and damage rates are order-of-magnitude figures, tuned for stability. Not a biomechanical or medical model.
- No organs, blood, individual muscles, tendons or tissue tearing. A wound weakens elements; it does not cut geometry.
- Hands and feet are single bones. Forearm is one bone. Spine is three segments. No ribs or fingers.
- Flesh is separate tubes per limb and torso; they do not weld at hips and shoulders and can overlap.
- Self-collision uses capsules between non-adjacent segments, not skin against skin.
- Bullet flight is instantaneous (no drop or travel time). No ricochet or fragmentation.
- Blast has no occlusion, fragments or reflections off walls.
- Fracture of spine, skull, ribs and pelvis is recorded and impairs, but does not split geometry.
- Humans would collide with each other bone-to-bone only.
- No explicit SIMD or multithreading: the solver is single-threaded Gauss-Seidel.

## Performance
60 Hz physics and rendering; physics runs on the main thread. `make test` on a 2-core x86 Linux VM (not an iPhone):

| Case | ms per step |
|---|---|
| 6 / 8 / 10 substeps, body awake | 3.8 / 5.0 / 6.1 |
| 8 substeps, broadphase off | 5.5 |
| Body asleep | 0.12 |

Tetrahedral elasticity is the main cost. The app's top-left readout shows real device timing.
