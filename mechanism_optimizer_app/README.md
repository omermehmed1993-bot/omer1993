# Mechanism point optimizer

A browser tool for robot mechanism design. You describe a mechanism by its 3D
points, bodies, joints, rods, actuators and loads. The tool moves it through a
range of motion, reports the actuator forces and joint reactions at every
position, and then moves chosen points inside bounds to improve a force.

Points can be typed in or picked on a CAD shape: STEP, STL and OBJ files are
read in the page, shown on the parts they belong to and used for the mass,
centre of mass and inertia of a part. The mechanism can be written out as a
MuJoCo (MJCF) or URDF file for a simulation with contact.

## Run it

```bash
npm install
```

```bash
npm run dev
```

Other commands:

| Command | Does |
| --- | --- |
| `npm test` | runs the tests |
| `npm run build` | type-checks and writes `dist/index.html` (the whole tool in one file) and `dist/occt/` (the STEP reader) |
| `npm run preview` | serves `dist/` on a local address |

`dist/index.html` opens straight from disk. Reading STEP files is the one
thing that needs the page to be served (`npm run dev` or `npm run preview`),
because the STEP reader is a separate 7.6 MB file that the page fetches the
first time a STEP file is opened. STL and OBJ files are read without it. A
copy of the page that is hosted as the single file alone reads STL and OBJ
only and says so when a STEP file is chosen.

## How a model is described

Units are mm, N and kg. Z points up.

| Item | Meaning |
| --- | --- |
| Point | a named 3D position in the pose the mechanism is drawn in |
| Body | a rigid part; Ground is the fixed one. Mass and a centre-of-mass point are optional, and so are a bar radius, outline points and its own bars for the clearance check |
| Joint | hinge, ball, slider, slide-and-turn or rigid, between two bodies at a point. A hinge or slider can be a motor |
| Rod | a fixed-length member that only pushes or pulls along its length. An optional radius puts it in the clearance check |
| Linear actuator | the same, but its length can change and its force is reported |
| Load | a force on a body at a point. Body weight is added from mass and gravity |
| Friction | optional, on a joint, rod or actuator: a friction coefficient and the radius of the pin, ball or end bearing it acts at (a slider needs no radius) |
| Travel stop | optional: lowest and highest angle or travel of a hinge or slider (from the drawn pose), shortest and longest length of an actuator |

The range of motion is set by choosing one hinge angle, slider travel or
actuator extension and a start and end value, measured from the drawn pose. If
the chosen joint is not a motor, the actuator that has to move with it is found
automatically and supplies the effort; other actuators and motors hold their
position.

The range can be given a duration in seconds, at constant speed or starting
and ending at rest. Without one the motion is taken as slow.

## What it computes

- **Freedoms of motion**, from the rank of the constraint equations, so
  mechanisms with repeated constraints (for example two hinges on one axis) are
  counted correctly.
- **Position** at every step, by solving the joint constraints in 3D.
- **Force balance** at every step: actuator and motor effort, rod forces,
  joint reaction forces and moments. Without a duration these are the forces
  of slow motion or of holding each position.
- **Forces of acceleration**: with a duration, every part with mass adds the
  force and moment needed to accelerate it (from its mass, centre of mass and
  inertia), so efforts and reactions are those of the motion as run. Time,
  speed and power of the moving actuator or motor are reported as well.
- **Joint friction**: from each joint's reaction force, its friction
  coefficient and its pin radius, what friction costs the moving actuator or
  motor is worked out at every position and shown as a band around its force.
- **Optimization**: chosen point coordinates are moved inside their ranges to
  minimize or maximize a summary of any computed quantity (largest magnitude,
  average, range, value at the start or end, and others), subject to limits on
  other quantities such as an actuator's stroke ratio.
- **Sensitivity**: how much the goal changes per mm for every point coordinate.
- **How far a result can be trusted**: after a run, the search can be repeated
  from four other sets of random starts. The report says how many of the five
  searches reached the best goal and how many ended at the same design, and
  lists every distinct design a search closed in on with how far it is behind
  the best; any of them can be taken over.
- **Manufacturing tolerance**: with every point coordinate off by up to a
  given amount, 200 builds are tried (half with every coordinate at one end of
  its tolerance, half spread inside it). Reported are the goal as drawn, the
  worst build, the value 19 of 20 builds stay within, how many builds still
  move and meet every limit, and the coordinates the goal depends on most.
- **Travel stops**: positions where a joint or actuator is beyond its stop are
  marked and counted (the motion is not cut short there), and the optimizer
  accepts no design that passes one.
- **Clearance between parts**: every part, rod and actuator that has a radius
  is taken as round bars of that radius, and the smallest gap between every two
  of them is found at every position (negative when they overlap). The pair,
  the position and the two nearest points are reported and drawn, and the
  smallest clearance can be a goal or a limit of the optimization.
- **Repeated constraints**: the joints, rods and actuators whose forces are not
  unique are named and cannot be chosen as a goal or limit; where changing a
  hinge to a ball or slide-and-turn joint removes the repeat without changing
  the motion, that change is offered.

## CAD shapes

The **CAD shapes** tab of the model editor reads STEP (`.step`, `.stp`), STL
and OBJ files. Nothing is uploaded: the files are read in the browser.

- **Reading**: each solid of a STEP file, or each STL or OBJ file, becomes one
  shape. A shape moves with one part; by default a new part is made and named
  after it. STL and OBJ files carry no unit, so the unit is asked for (mm, cm,
  m or inch); STEP files state their own. The file's coordinates are taken as
  the drawn pose, so export the parts from the assembly in their assembled
  position.
- **Points from a shape**: with "Pick a face in the 3D view" on, a click on a
  shape names what is under it: a round face (hole or pin) with its diameter,
  length, axis and centre, a flat face with its middle, or a ball with its
  centre. One button adds a point there; for a round face another adds the
  point and a hinge about its axis. The point clicked and the nearest corner
  are offered as well. A STEP file says which triangles belong to which face,
  so its faces are exact. An STL or OBJ file holds triangles only: there a
  round face is recognised from flat strips of one width (eight or more around
  a full circle), and a fillet or the round end of a slot is told apart from
  the flat faces it runs into.
- **Mass from the shapes**: a closed shape has a volume, so a density (steel,
  aluminium, titanium, plastics, or a typed value) gives its mass, centre of
  mass and all six inertia values. "Use this mass" writes them to the part and
  moves its centre-of-mass point there (a new point is made when a joint, rod
  or load also uses the old one); several shapes on one part are added up
  about their common centre. A file with several solids is added up whichever
  way each is wound, and a closed surface inside another counts as a cavity.
  A shape with open edges encloses no volume and is left out, with the number
  of open edges shown. The button reads "In use" only while mass, centre and
  inertia of the part are exactly what its shapes give.
- **Storage**: the shapes are kept in the browser's own storage next to the
  model and come back on reload. They are not part of the model file. A shape
  whose part is deleted stays, standing still, until it is given another part.

## Export

**Export…** in the top bar writes the mechanism as

| Format | Use |
| --- | --- |
| MuJoCo (MJCF) | simulation with contact, gravity and motors in MuJoCo |
| URDF | ROS, MoveIt and other robot tools |
| Model file (JSON) | this tool's own description, to keep or pass on; "Open a model file" reads it back (up to 2 000 points, 500 parts, joints, rods and loads each, and 720 steps) |

Lengths are written in metres. Parts become bodies with their mass, centre of
mass and inertia, hinges and sliders become joints, and closed chains, rods and
ball joints become equality constraints and tendons in MJCF. URDF can only
describe a tree, so a mechanism with a closed chain is cut and the cut joints
are listed in the notes under the text, as is every other thing the format
cannot say. A part without a mass gets a small stand-in mass so the file loads
(a thousandth of the lightest part that has one, or 1 g when none has); give
the parts real masses (from the shapes or typed) before running it over time.
Parts with a bar radius are written as round bars that collide with each
other; the CAD shapes themselves are not written. Joint friction and the
duration of the motion are not exported.

## Layout of the code

| Path | Contents |
| --- | --- |
| `src/core/types.ts` | model and result types |
| `src/core/solver.ts` | constraints, position solve, force balance, sweep |
| `src/core/optimize.ts` | goal and limit evaluation, the optimizer, sensitivities |
| `src/core/dynamics.ts` | motion over time, mass properties, inertial loads, friction losses |
| `src/core/confidence.ts` | repeated searches with the list of distinct optima, tolerance study |
| `src/core/clearance.ts` | bars of each part, distance between bars, smallest clearance over the motion |
| `src/core/mesh.ts` | STL and OBJ reading, volume, centre and inertia of a closed shape, the feature under a picked triangle |
| `src/core/step.ts` | STEP reading through `occt-import-js` |
| `src/core/export.ts` | MuJoCo (MJCF) and URDF writers |
| `src/core/presets.ts` | six example mechanisms |
| `src/ui/` | React interface: model tables, 3D view, chart, panels |
| `src/ui/ShapesPanel.tsx`, `src/ui/shapes.ts`, `src/ui/shapeStore.ts`, `src/ui/importShapes.ts` | the CAD shapes tab, mass from shapes, storage in the browser, file reading |
| `src/ui/ExportDialog.tsx` | the export and open dialog |
| `scripts/copy-step-reader.mjs` | copies the STEP reader from `node_modules` to `public/occt/` |
| `tools/check_export.py` | loads exported files in MuJoCo and compares them with the solver |
| `tests/core.test.ts` | solver tests |
| `tests/complex.test.ts` | many-part mechanisms against physical laws and closed forms |
| `tests/random.test.ts` | 120 generated mechanisms against the same laws |
| `tests/regressions.test.ts` | one test per defect found in review |
| `tests/step1.test.ts` | dead-centre starts, non-unique forces, travel stops |
| `tests/clearance.test.ts` | clearance between parts against hand calculations |
| `tests/step3.test.ts` | repeated searches and the tolerance study against known answers |
| `tests/dynamics.test.ts`, `tests/step4.test.ts` | inertial forces and joint friction against textbook formulas |
| `tests/mesh.test.ts`, `tests/step-import.test.ts`, `tests/shapes-ui.test.ts`, `tests/step5.test.ts` | shape reading, mass properties and picked features against solids with known answers |
| `tests/export.test.ts` | the MJCF and URDF writers |
| `tests/models.ts`, `tests/invariants.ts` | test mechanisms and the independent checks |

The core has no browser dependencies and can be used from a script:

```ts
import { armPreset, runSweep, optimizeSync } from './src/core';

const model = armPreset();
const sweep = runSweep(model);
const best = optimizeSync(model).best;
```

## How the solver is checked

`npm test` runs the suites below. None compares the solver with its own earlier
output; every check is against an independent calculation or a physical law.

`tests/core.test.ts` covers the building blocks:

- the actuator force of the arm example against moment divided by lever arm;
- for every example, the work done by actuators between neighbouring positions
  against the work taken by the loads;
- the constraint derivatives against finite differences;
- a four-bar built from four hinges against the same four-bar built with a rod;
- the optimizer reaching the same answer from different starting designs.

`tests/complex.test.ts` runs 16 mechanisms with many parts (a six-joint serial
arm, a platform on six actuators, an excavator arm with three cylinders, scissor
lifts with up to 23 parts, a spatial four-bar, slider-cranks and the examples)
and checks for each one, at every position:

- every joint and rod is still assembled (pin points coincide, axes stay
  aligned, rods keep their length) to one part in a million of the model size;
- every part is in force and moment balance under the reported joint, rod and
  actuator forces, its weight and the loads, computed from the output alone;
- the work done by the moving actuator equals the work taken by the loads;
- the answers do not change when the whole mechanism is moved and turned in
  space, when the lists are reordered, when the model is scaled, or when the
  two parts of every joint are swapped.

It also compares against closed-form answers: motor torques of the serial arm
(moment of everything outboard about each axis), actuator forces of the
platform (an independent 6 x 6 solve), and the height and ram force of the
scissor lift.

`tests/random.test.ts` generates 120 mechanisms from seeds: trees of three to
eight parts joined by hinges, slides, welds, turn-and-slide and ball joints,
held by motors and actuators, some with an extra rod closing a loop or one
actuator too many. Each must pass the same assembly, balance and work checks,
and where an actuator runs out of stroke inside the range, the positions
reached must form one stretch around the drawn position. (During development
the reported end of travel of ten single-joint cases was compared with the
analytic stroke limit; the regression suite keeps one such case.)

`tests/regressions.test.ts` pins down every defect found by an independent
code review and an independent browser test (ranges entered backwards, a motor
and an actuator on one hinge, an actuator in line with its hinge, duplicate
ids, almost-parallel axes, optimizer limits of zero, starting designs outside
the allowed ranges).

`tests/step1.test.ts` covers mechanisms drawn at a dead centre (a slider-crank
at top dead centre against the crank-angle formula and force times slider speed
per crank angle, both ways out, an actuator drawn fully stretched or fully
folded), repeated constraints (every value not named as non-unique must be the
same after moving and reordering the model; the offered joint changes must
leave motion and efforts unchanged), travel stops (counts and excess against a
direct count, and the optimizer's result re-checked independently), and the
defects an independent review found in this part.

`tests/clearance.test.ts` checks the distance between two bars against a brute
force search, then whole mechanisms against hand calculations: an arm swinging
past a post, an arm folding onto itself (a closed form in the fold angle), a
part with a bracket, a tube sliding in a tube, an actuator on a bracket, and
the optimizer moving a point until a clearance limit is exactly met. It also
holds one test for each defect an independent review found in this part (the
result must not depend on the order of the points or on how the model is
placed, and must not jump when a point moves a little).

`tests/step3.test.ts` uses a ball on an arm between two bars, where the two
best positions and their clearances are known in closed form: with the bars
equally far away both positions must be listed as equally good, with one bar
further away the nearer side must be listed as a local best with the right
percentage behind. For the tolerance study a lever is used whose torque is
force times arm: the worst build, the spread, the share of builds over a limit
(a quarter of the corner builds and an eighth of the evenly spread ones) and
the ranking of the coordinates all follow by hand.

`tests/step4.test.ts` checks the forces of acceleration against formulas: a
bar turning at constant speed (the hinge carries m w² r, the motor nothing), a
bar speeding up from rest (torque = (I + m r²) × angular acceleration), a mass
on a slide (force = mass × acceleration, power = force × speed), a two-link arm
against the textbook equations of motion, a slider-crank at constant crank
speed against the piston acceleration formula, and the arm example run in one
second, where the work put in by the actuator must equal the height gained at
the end and height plus kinetic energy half way. Friction is checked on a motor
arm (coefficient × pin radius × load), a block pushed up a slope
(W sin a ± μ W cos a) and the arm example (friction torque over the actuator's
lever arm). `tests/dynamics.test.ts` covers the building blocks.

The shape reading is checked on solids with known answers: boxes, cylinders,
spheres and hollow parts for volume, centre and inertia (text and binary STL,
OBJ with quads and several objects, shifted and rotated copies), and a STEP
file of a plate with two holes and a pin, made in a CAD kernel, where the
volume, the centre and both holes (position, diameter, length, axis) must come
out as drawn. `tests/shapes-ui.test.ts` follows the path the page takes: mass
from a density, two shapes on one part by the parallel-axis rule, an open
surface giving no mass, and a hinge placed on a picked hole.
`tests/step5.test.ts` holds the cases an independent test got wrong answers
for: two flat faces 20 degrees apart and a face with a chamfer on each side
(flat, not round), pins cut into 8 to 16 flats, a fillet between flat faces,
the ends of a slot, a notched polygon in an OBJ file, and files holding
solids wound opposite ways, a cavity, and a solid inside a cavity.

The export is checked in MuJoCo itself. `tools/check_export.py` loads the MJCF
of every example and test mechanism, moves it through the same positions as the
solver and compares the place of every point (they agree to about 5e-8 mm) and
the actuator forces that hold it still (to about 5e-11 of the load). It needs
Python with `mujoco`; set `EXPORT_DIR` when running the tests to write the
files it reads.

### Conventions worth knowing

- The range of motion is walked from the drawn position outwards in both
  directions. A position counts as reached only if it can be reached by
  continuous motion from the drawn position; beyond an end of travel the
  positions in that direction are marked unreachable, the others are kept.

- A joint's reaction force and moment are what the joint applies to its second
  part, with the moment taken about the joint point on that part. For a sliding
  joint the two parts' joint points separate as it slides, so swapping the
  parts changes the reported moment (the physics is the same).
- Joint angles are continuous over a range: a full turn reads 360, not 0.
- A mechanism drawn at a dead centre of the moved quantity (crank and rod in
  line, an actuator in line with its hinge) can leave that position in two
  ways. One is shown and named; "Fold the other way" shows the other. The moved
  quantity can then only go one way, positions on the other side are marked
  unreachable. If the loads cannot be held at the drawn position itself (an
  actuator in line with its hinge), no forces are given for it.
- Shape for the clearance check. A part with a radius is, by default, one
  round bar from the middle of its points to each of them (two points: one
  bar; one point: a ball). That is a guess. If the part is given its own bars
  between pairs of points, those replace the guess. A rod or actuator is one
  bar between its ends. Ground is not checked; weld a part to Ground for a
  fixed obstacle.
- Parts that are joined touch at the joint by design. Whatever lies within
  three times their two radii added together of a joint they share is left
  out of their comparison: a ball around the point for a hinge, ball joint,
  weld or rod end, and the whole line for a slide. Two bars on one pin are
  therefore reported once they fold to within about 19 degrees of each other.
  Which parts share a joint follows from what the joints connect, not from
  where they are drawn: parts on one pin share it (also through a third part
  on that pin), parts welded together count as one for the joints on either,
  and a slide joins only its own two parts. Two pivots that merely lie at one
  place in the drawn position are two pivots. Ground is the exception to the
  welds: a part welded to Ground does not share the joints that other parts
  have with Ground, unless it is welded at that very point.
  If two parts overlap in every position, the shapes are the likely cause, not
  the motion, and the message says so.
- Speeds and accelerations come from the positions just before and after each
  step (two pairs, so the leading error cancels); the formulas in the tests
  are met to about one part in a million. At the very end of travel, where
  the mechanism cannot move further, they cannot be formed and the tool says
  so.
- A part's inertia, where it is not entered, is estimated by spreading its
  mass along its bars (its own, or one from its middle to each point). Enter
  the values from CAD when they matter. Entered values are about the world X,
  Y and Z directions through the centre of mass, in the drawn position: the
  three moments, and for a part that lies at an angle to those directions
  also the three products, as the entries of the inertia matrix
  (Ixy = −∫xy dm; some CAD systems list ∫xy dm, the opposite sign). Leaving
  the products out of such a part gives wrong forces of acceleration.
- Next to an end of travel or a dead centre the parts move like the square
  root of the remaining distance. The positions used for speeds and
  accelerations are then taken closer together until the result stops
  changing; where that cannot be reached the position is named as rough.
- Friction is an estimate on top of the force balance, not part of it: the
  joint forces are those without friction, and the loss they cause is put on
  the one actuator or motor that does the moving. Friction acts against the
  motion, so it adds to the effort one way and takes from it the other way;
  "with joint friction" is the larger of the two. Reaction forces are not
  changed by it. A slide rubs by how far it moves along its own line. Where
  the reactions of the joints are one of several possible answers (repeated
  constraints), so is the friction worked out from them, and it is marked
  the same way.
- Where the loads are not held (a part is free to move under load), no forces
  are given for that position; angles and lengths still are.
- If the moving actuator forces another actuator to change length (they act on
  the same freedom), the other one is let go and the tool says so; if a
  different actuator could have been let go instead, it names both. If two
  actuators or motors hold the same freedom, the way the load is shared between
  them is not unique and the tool says so. An actuator that the joints alone
  hold fixed (its line passes through the hinge it should turn) is called out:
  its force cannot be determined.

## Known limits

- The motion is prescribed: the tool works out the forces a given motion
  needs (inverse dynamics). It does not predict how the mechanism moves under
  given forces, and there is no vibration, backlash or flexing of parts.
- Rods and actuators have no mass of their own; put their mass on the parts
  they join if it matters.
- Friction is dry (Coulomb) friction at joints and end bearings, worked out to
  first order. It suits coefficients up to about 0.2. It leaves out the edge
  loads of a joint that also carries a moment, seals and viscous drag, and it
  is only given when a single actuator or motor does the moving.
- The clearance check sees round bars, not the real shape of a part, also when
  a CAD shape is loaded for it. It finds a link folding onto its neighbour or
  an actuator running into an arm; it does not replace an interference check
  in CAD. Plates, housings and covers have to be approximated by bars, and
  parts do not push each other away when they touch (there is no contact
  force). For contact, export to MuJoCo.
- CAD shapes are read as triangles. Diameters and centres of round faces are
  exact for STEP files (the corners of the triangles lie on the true face).
  Volumes of round parts come out slightly small, because flats cut across
  the curve: 0.02 % for a tube, 0.04 % for a ring, 0.07 % for a ball stud and
  0.08 % for a cone, measured against the CAD kernel. A flat-sided part is
  exact. Colours and mates in a STEP file are not used: joints are still
  defined here. A part used several times in an assembly comes with the name
  of the part each time, numbered, not with the names of its copies.
- In an STL or OBJ file faces have to be guessed from triangles. A round face
  cut into fewer than eight flats is read as flat faces, and eight or more
  equal flats are always read as round (an octagonal bar and a coarse round
  one are the same triangles). A blend that is not a plain round fillet is
  reported as "curved face" without a centre. Check the diameter the tool
  reports, or use STEP. The length given for a round face is its extent along
  the axis, which is longer than the centre line when the hole meets a
  slanted face.
- Picking a face needs a mouse or a finger; there is no keyboard way to do it.
  Points can always be typed in.
- Shapes stay in the browser they were loaded in. The model file and the
  exported MJCF and URDF files do not contain them. The page keeps one model
  per browser: opened in two tabs, the tab that was edited last is the one
  that is there after a reload.
- The exported files are checked in MuJoCo for positions and holding forces.
  Contact in the simulator is between the round bars of the parts, not their
  CAD shapes. Friction and the duration of the motion are not exported, and a
  simulation over time has not been compared with the forces of acceleration
  worked out here. The notes in the export dialog say what was left out.
- Travel stops apply to hinges, sliders and actuators; ball and slide-and-turn
  joints have none.
- One quantity is moved through its range at a time.
- When constraints repeat each other, actuator forces are still exact, but the
  split of reaction forces between the joints involved is one of several
  possible answers. The tool says when this applies.
- Near a locked (dead-centre) position forces grow without limit and the
  mechanism can continue on either of two assemblies; watch the 3D view when
  forces spike. A dead centre met in the middle of the range ends the travel
  in that direction. A position that is locked for good (no small movement
  frees it) is refused with a message.
- Hinges in a closed chain need exactly parallel axes (or ball joints) to
  move. Axes that differ in a late digit are pointed out, not corrected.
- The optimizer is a global sampling followed by local searches. It does not
  prove that a result is the global best. On the examples with few moved
  coordinates every repeated search ends at the same design; on the excavator
  and the spatial four-bar the searches end at different designs up to about
  10 % apart. Use the repeat check and take the best design it lists.
- The tolerance study moves every point independently and by the same amount.
  It does not know which points are machined in one setup, and it samples 200
  builds, so a rare worst case can be missed. The first-order figures next to
  it show what the sensitivities alone predict; they hold only while the goal
  changes in proportion to each error.
