# RBQ Robot (MJCF Model)

> **⚠️ Requires [MuJoCo](https://mujoco.readthedocs.io/) version 4.0.0 or later.**

## 📄 Overview

This repository provides a simplified MJCF (MuJoCo XML) model of the [RBQ](https://rainbowrobotics.github.io/RBQ/), a 12-degree-of-freedom (DoF) quadruped robot developed by **Rainbow Robotics**.

<p align="center">
  <img src="rbq.png" width="400">
</p>

The model is designed for use in simulation environments such as [MuJoCo](https://mujoco.readthedocs.io/) and is suitable for control algorithm development, reinforcement learning, and robotics research.

## 📁 Contents

- `configs/enviroment.xml`: playground for RBQ robot  
- `configs/rbq.xml`:  configs RBQ robot model  
- `configs/rbq_enviroment.xml`: Main MJCF file for the RBQ robot model  
- `meshes/`: Directory containing mesh and texture files  

## 📜 License

This project is licensed under the [Apache-2.0 License](LICENSE).  
You are free to use, modify, and distribute it under the terms of this license.

## 📚 Citation

If you use this model in your research or publication, please consider citing Rainbow Robotics.  
Citation details will be added once an official publication is available.

## Wheel module mass

Calf + wheel weigh 3.0966 kg per leg (calf 1.887058 + wheel 1.209504, robot 51.02 kg), the same as `CALF_MASS_WHEEL` in
`src/rcl/resource/robot/rbq10.ini`. Until 2026-12-24 the calf was 1.685861, 0.2 kg per leg short; the calf inertia was scaled with the mass,
its centre of mass is unchanged. Four files carry these numbers — change them together: `rbq/rbq_wheel.xml` here and in
`rbq_simulator/rbq_mujoco/resources/model/`, `resources/urdf/rbq10_wheel.urdf`, `rbq_simulator/rbq_gazebo/resources/models/rbq10_wheel/rbq.urdf`.

## Shown robot

What you see is `resources/meshes/rbq/*.obj` + `*_skin.png` (2027-01-02): a light version, about 36,000 triangles (45,000 with
wheels), of the robot's CAD, outside surfaces only. Small parts, colours and soft shading are baked into the pictures, so a
mesh and its picture always change together. Right legs use `thigh_right.obj`, the mirror of `thigh.obj`.
The same files are copied to `rbq_simulator/rbq_gazebo` and `rbq_simulator/rbq_mujoco`.

- The `.stl` files here are the shape before that and stay: the collision pieces are made from them, and `resources/urdf` shows them.
- The hips have no collider, so the overlap check measures the shown hip: `hip2`·`hip3` end at z −0.057 like before
  (the real power box reaches 3.5 mm lower).
- The belly depth cameras sit behind the bumpers. Faces that would show up in their view are cut out of `trunk.obj`
  (62 triangles) — check `BT0`–`BT3` when replacing it.

## Collision shapes

The trunk, thighs and calves (and the arms' links, and the sim payloads `--payload rcws|rcgs|ptz|cctv`) collide as
**convex pieces of their own mesh** (the `.stl` next to the shown `.obj`, see "Shown robot") — `resources/meshes/<dir>/collision/<mesh>_<k>.obj`, one `class="rigid"` geom
per piece with the visual geom's pos/euler. MuJoCo collides each mesh as its convex hull, so every piece is convex.
The feet stay spheres (`FR`·`FL`·`RR`·`RL`, wheels: cylinders), the RB1/RBA-1 fingers stay boxes (grasping, and
ManiControl's `kEeBeyondTip` is measured from them), the LiDAR housings stay the box/cylinder `src/Mujoco/main.cpp` adds.
The hips have no collider, like the box model (4 contacts in 127 scenario runs; the thigh's motor piece covers their side).
Contact properties: see "Contact materials" below.

Until 2026-11-25 these were boxes and cylinders: two 2 × 3 cm boxes per calf with a 20 mm notch between them and
nothing in the 35 mm above the foot — a stair nosing caught in the notch held a front foot off the step for 0.95 s and
tipped the robot (stairs-switchback).

Rebuild: `python3 scripts/collision_meshes.py [<mesh> ...]` (trimesh + scipy, pip-installed with `--target` into
`~/.cache/rbq-collision-py` when missing). Each piece is the hull of the `.stl` mesh inside one hand-cut box (`PARTS`,
metres in the mesh's frame); the script also rewrites the piece lines of every model that uses the mesh (`MODELS`:
`rbq/rbq.xml`, `rbq/rbq20.xml`, `rbq/rbq_wheel.xml`, `rbq10_with_rb1.xml`, `rbq10_with_rba_1.xml` and the public sim's
`rbq/{rbq,rbq_wheel}.xml`). The payload pieces are found by file name at load time. Not done: `rbq10_with_lims_ex.xml`
(does not load — `material 'trunk_material' not found`) and `rbq/rbq_lims.xml` (nothing loads it).

Few pieces, accurate where the part touches the world, coarse elsewhere — every collision geom near the ground costs
physics time (see "Cost"). Where it touches, from the contact points of 127 scenario replays (11-25): calf 68 % at the
ankle and 27 % on the knee top, thigh 90 % at the knee end, trunk 98 % on the belly (z < −0.04; the end loops and top
handles 1–2 %). A piece must not stick out of the real shape where it is coarse either: a hull bridging a dent is a
contact the robot does not make. Measured on the outlines in the side, front and top views (holes filled — a stair edge
is a long line, so the side and front outlines are what it can hit), mm, contact zone / elsewhere:

| Part | pieces box model → 11-25 → now | sticks out (contact / elsewhere) box model · 11-25 · now | uncovered (contact / elsewhere) box model · 11-25 · now |
|---|---|---|---|
| trunk | 1 → 15 → 15 | 8.0/5.5 · 14.0/15.0 · 6.4/14.2 | 25.5/46.1 · 15.5/11.5 · 6.7/11.3 |
| thigh | 2 → 4 → 2 | 9.3/6.8 · 3.5/5.0 · 5.5/15.0 | 96.5/34.5 · 0.5/1.5 · 1.0/2.1 |
| calf (with the foot sphere) | 2 → 4 → 3 | 6.6/5.1 · 5.9/6.0 · 6.7/7.5 | 25.1/13.9 · 7.8/8.7 · 9.4/7.8 |
| hip | 0 → 4 → 0 | — · −/7.5–8.0 · — | (no collider) |
| wheel calf | 2 → 4 → 3 | — · −/9.0 · −/9.8 | — · −/3.4 · −/4.9 |
| payloads rcws·rcgs·ptz·cctv | 2·3·2·2 boxes → 16·16·16·10 → 6·5·4·4 | — · 12.5·20.5·16.5·8.5 · 12.7·24.8·17.5·9.5 | |
| RB1 arm (links, palm, hand camera) | 67 → 15 | 2–11 → 2–14 | |
| RBA-1 arm | 84 → 17 | 6–13 → 7–21 (`LINK2`: a fork with a boss — 9 pieces) | |

The calf's 9.4 mm uncovered is the rubber foot's top corner outside the foot sphere; the pieces start at the sphere's
top (z −0.305), so no band is left between leg and foot. The trunk's middle piece starts at z −0.055 (the frames at its ends
reach −0.059 and hung it 7 mm low), the four skids (z −0.086, the lowest points) and the two pads of each bumper are
pieces of their own, and the end loops and the top handles are cut where a hull would reach a neighbouring block and
draw a triangle.

`trunk_arm_<k>` (arm robots `rbq10_with_rb1`/`rba_1`): no handles, everything cut to z 0.058 — the stowed arm lies there
(its visual too); at 0.065–0.07 the stowed elbow rested on the trunk at the contact margin.

Self-collision is checked over the poses of the sim scenarios' replays (stand, sit, lying start, walking, stairs, arm
motions) and random joint poses: no pair is new (the rear calves touch in two frames of a switchback fall, as before).
The stowed-arm pairs stay excluded with the reason in the model (`RB1_Elbow_Yaw`/`RB1_Base_Yaw`–`RB1_Wrist_Yaw`,
`RB1_Base_Yaw`–`RB1_Wrist_Pitch`, `HC0_body`–`RB1_Base_Yaw`, `RBA_1_ASY`–`RBA_1_AWP`/`AWR`); the stowed RB1 arm is
contact-free (with the box model it sat 18.5 mm into the trunk box). The rcgs no longer overlaps the front thighs while
standing (the box model's payload boxes did, by 4 mm). A collider in a body without `<inertial>` adds mass from its
volume: `HC0_body`'s piece has `density="0"` (it added 107 g).

Cost — keep an eye on it: the sim scenarios run Mujoco and every daemon in a 4-CPU slot, and Mujoco has to step 1000 times a
second there. What costs (measured on each model's own scenario replays — replaying one model's states with another
model's shapes starts the new shapes 8–18 mm inside the steps and overstates them):
- a leg body with any collider near the tread pays for walking the stair body's tree of ~100–200 boxes every step, about
  7 µs per calf — whether it has 1 or 3 pieces. Removing one calf piece saves 0–3 µs, removing all of them 29 µs. So the
  pieces near the ground are few, and the calf pieces start at the foot sphere's top, not 5 mm lower in the foot's wide
  rim (that 5 mm cost 5–9 µs a step).
- contacts cost more than shapes: each contact adds a few µs to the solver, and overlapping pieces touching the same
  edge make two. Boxes are as fast as a mesh piece to test but make 4 contacts a pair (two box pieces on the calf shank:
  +10–30 µs); a capsule tests in 0.44 µs against 1.19 for a 16-vertex mesh but sticks out 8–11 mm on the calf shank
  (a rounded rectangle) and 21–52 mm on the thigh. Vertices per piece (16 vs 32) made no difference.
Step time on each model's own server-9 replays (timed on one core of a dev PC, µs mean / p95): stairs-switchback box model
119/165, 11-25 pieces 147/205, now 129/182; stairs-grating-down 85/122, 124/196, 112/175. Grating-down starts lying on the
grating landing: the robot now rests on its four skids (about 1.3 contacts each) where the box model's trunk hull, 25 mm
inside the belly, touched once. Physics stays at 999–1001 Hz in the 4-CPU slot (server-9, 12 stairs runs). Measured knobs,
on the same states: one piece for the two skids of each end −10 µs on both (it bridges the 27 mm between them, front view);
calf pieces from z −0.27 like the box model −19/−3 µs (brings back the band above the foot).
Mujoco's overlap check (`OverlapThread`) takes collision-geom depths from the physics step's own contacts.

## Contact materials

A contact takes its parameters from the geom with the higher `priority` (equal: friction max, condim max, solref mixed);
an explicit `<pair>` uses its own values. The environment's floor, stairs and obstacles are priority 2, so until 2026-11-25
the robot's own values (friction 0, condim 1 — meant as "frictionless shell") were never used against them:

| Contact | before 11-25 (applied) | now | where it comes from now |
|---|---|---|---|
| foot ↔ floor | condim 3, friction 1.0 (the pair default), solref 0.005 | condim 3, **0.8**, solref 0.005 | the floor `<pair>`, now `friction="0.8 …"` like the foot class |
| foot ↔ stairs / obstacles | condim 3, friction 0.8, solref 0.005 (the stairs') | same numbers | class `foot`: priority 4, condim 3, 0.8, solref 0.005 |
| trunk / hips / thighs / calves / arm links / payloads ↔ floor | condim 3, friction 1.0 (the floor's) | condim 3, **0.45**, solref 0.005 | class `rigid`: priority 3 |
| same ↔ stairs | condim 3, friction 0.8 (the stairs') | condim 3, **0.45**, solref 0.005 | class `rigid` |
| robot ↔ robot (self) | condim 1, frictionless | condim 3, 0.45 | class `rigid` |

- **Tuning knob: class `rigid` `friction="0.45"`** (every robot model, and the payload/LiDAR colliders `src/Mujoco/main.cpp` adds
  take this class). Metal/plastic on steel, kinetic, dry: aluminium–mild steel 0.47, steel–steel 0.42, nylon–steel 0.4
  (Engineering ToolBox, "Friction and Friction Coefficients for some Common Materials"). Against concrete there is no table
  value — 0.45 there is an estimate.
- Foot: hard tyre rubber, sliding 0.8 (rubber on dry concrete 0.6–0.85, same table). Its torsional/rolling 0.8 0.8 were never
  applied (pairs and stairs are condim 3) and stay unused with condim 3. Every foot `<pair>` (floor, gratings, obstacles) carries
  the same 0.8 since 2026-11-28 — until then the pairs left friction at the default 1.0, so the same foot slid at 0.8 on stairs
  and 1.0 on the floor. They are in `.github/sim-fleet/flat.xml`·`dock.xml`·`shelf.xml` (the sim image's input hash: changing them rebuilds
  every host's sim image), `.github/sim-scenarios/stairs.py`, `env/*.xml` and the arm models' own `<contact>`; a new map copies
  the attribute. The wheel model's wheels are named like the feet (`FR`…), so these pairs give them 0.8 too.
- Not changed: the wheels (`wheel_collision`: condim 6 with rolling 0.8 — a wheel's rolling friction needs its own measurement), the RB1/RBA-1
  finger boxes (grasp contacts keep the object's values; the lever door has its own pairs), the environment.

## URDF → MJCF derivation steps

1. Converted the DAE [mesh files] to OBJ format using [Blender](https://www.blender.org/).
   - When exporting, ensure "up axis" is `+Z`, and "forward axis" is `+Y`.
2. Processed `.obj` files with [`obj2mjcf`](https://github.com/kevinzakka/obj2mjcf).
3. Added `<mujoco> <compiler discardvisual="false" strippath="false" fusestatic="false"/> </mujoco>` to the URDF's
   `<robot>` clause in order to preserve visual geometries.
4. Loaded the URDF into MuJoCo and saved a corresponding MJCF.
5. Added a `<freejoint/>` to the base.
6. Manually edited the MJCF to extract common properties into the `<default>` section.
7. Softened the contacts of the feet to approximate the effect of rubber and
   increased `impratio` to reduce slippage.
8. Added `scene.xml` which includes the robot, with a textured groundplane, skybox, and haze.

