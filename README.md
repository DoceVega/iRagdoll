# iRagdoll 0.2

First-person human physics test room for iPhone. One physically balancing human, no AI.

## Install (Windows, no Mac needed)
1. GitHub → **Actions** → latest **iOS** run → download **iRagdoll-unsigned-ipa**, unzip.
2. Sideload `iRagdoll.ipa` with [Sideloadly](https://sideloadly.io) or AltStore and your Apple ID.
3. On the iPhone: Settings → General → VPN & Device Management → trust your Apple ID. On iOS 16+ also enable Developer Mode (Privacy & Security).

A free Apple ID signature lasts 7 days; re-sideload after that. Requires iOS 16+.

On a Mac: `brew install xcodegen && xcodegen generate`, open the project, choose a team, run.
Physics only, any OS with a C++17 compiler: `make test`.

## Controls (landscape)
Left half: move. Right half: look. **USE** fire / throw. **GRAB** drag the body or pick up the ball (tap again to release).
**GUN / BALL / FRAG** switch item. **MOTOR** turns the body's motor system off (passive ragdoll) or on again. **LAYERS** cycles skin / muscle / skeleton. **RESET** restores the body.

## Layout
| Path | Module |
|---|---|
| `Core/World` | XPBD solver, collision, friction, sleeping |
| `Core/Anatomy` | Skeleton, anthropometry, joint limits, joint servos |
| `Core/Muscles` | Muscle groups, joint torque capacity, activation |
| `Core/Motor` | Standing and balance control |
| `Core/Tissue`, `Core/BodyMesher`, `Core/Materials.h` | FEM muscle and fat, skin, anchors, tearing |
| `Core/Damage` | Fracture, ligament, muscle and tissue damage |
| `Core/Items`, `Core/Player`, `Core/Events` | Items, controller, events |
| `Core/MeshBuilder`, `Core/irag_api` | Render triangles, C interface |
| `App/` | Swift, Metal, touch input |

## What is simulated
- **Solver:** XPBD, fixed 60 Hz step, 6-8 substeps.
- **Skeleton:** 19 rigid bones with compound capsule shapes, full inertia tensors, swing-twist limits.
- **Muscle and fat:** ~6,160 tetrahedra, stable Neo-Hookean (Macklin & Muller 2021), strain stiffening, Kelvin-Voigt damping, a contractile fibre term in muscle, 4-wide SIMD.
- **Skin:** its own node layer with strain-stiffening and bending springs that rupture.
- **Motor:** torque-limited joint servos. Limits come from muscle groups, scaled by muscle health. Ankle and hip strategies driven by the capture point xi = com + v / sqrt(g / z). It never positions the body directly.
- **Damage:** elements soften, die or keep a dent; skin punctures and tears; bones fracture; torn muscle lowers joint torque.

## Approximations and limits
- A loaded foot is held flat in the fore-aft plane ("planted"), which hides ankle softness of the solver.
- No stepping and no getting up. Pushes above about 15-20 N*s knock it down.
- Joint torque comes from servos with muscle-derived limits; the volumetric fibres contribute little to motion.
- Muscles are volumetric regions, not separate bellies or tendons. No organs or blood.
- Feet are separate flesh tubes tied to the shins by springs.
- Self-collision is skin against bone capsules, not skin against skin.
- Instantaneous bullet. Blast has no occlusion or fragments.
- Material and fracture values are order-of-magnitude. Not a biomechanical or medical model.
- Single-threaded, no GPU compute.

## Performance
Not measured on an iPhone. `make test` on an x86 Linux VM, body awake:

| Substeps | ms per physics step |
|---|---|
| 6 / 8 / 10 | 3.1 / 4.1 / 5.1 |
| 8, SIMD off | 8.9 |

The top-left readout shows fps, thermal state and physics time on the device.
