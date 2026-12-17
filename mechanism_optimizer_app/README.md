# Mechanism point optimizer

A browser tool for robot mechanism design. You describe a mechanism by its 3D
points, bodies, joints, rods, actuators and loads. The tool moves it through a
range of motion, reports the actuator forces and joint reactions at every
position, and then moves chosen points inside bounds to improve a force.

This is a first prototype. It has no CAD import or export yet: points are typed
in.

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
| `npm test` | runs the solver tests |
| `npm run build` | type-checks and writes one self-contained `dist/index.html` |

## How a model is described

Units are mm, N and kg. Z points up.

| Item | Meaning |
| --- | --- |
| Point | a named 3D position in the pose the mechanism is drawn in |
| Body | a rigid part; Ground is the fixed one. Mass and a centre-of-mass point are optional |
| Joint | hinge, ball, slider, slide-and-turn or rigid, between two bodies at a point. A hinge or slider can be a motor |
| Rod | a fixed-length member that only pushes or pulls along its length |
| Linear actuator | the same, but its length can change and its force is reported |
| Load | a force on a body at a point. Body weight is added from mass and gravity |
| Travel stop | optional: lowest and highest angle or travel of a hinge or slider (from the drawn pose), shortest and longest length of an actuator |

The range of motion is set by choosing one hinge angle, slider travel or
actuator extension and a start and end value, measured from the drawn pose. If
the chosen joint is not a motor, the actuator that has to move with it is found
automatically and supplies the effort; other actuators and motors hold their
position.

## What it computes

- **Freedoms of motion**, from the rank of the constraint equations, so
  mechanisms with repeated constraints (for example two hinges on one axis) are
  counted correctly.
- **Position** at every step, by solving the joint constraints in 3D.
- **Static force balance** at every step: actuator and motor effort, rod forces,
  joint reaction forces and moments. Inertia is not included, so the results
  are for slow motion or holding a pose.
- **Optimization**: chosen point coordinates are moved inside their ranges to
  minimize or maximize a summary of any computed quantity (largest magnitude,
  average, range, value at the start or end, and others), subject to limits on
  other quantities such as an actuator's stroke ratio.
- **Sensitivity**: how much the goal changes per mm for every point coordinate.
- **Travel stops**: positions where a joint or actuator is beyond its stop are
  marked and counted (the motion is not cut short there), and the optimizer
  accepts no design that passes one.
- **Repeated constraints**: the joints, rods and actuators whose forces are not
  unique are named and cannot be chosen as a goal or limit; where changing a
  hinge to a ball or slide-and-turn joint removes the repeat without changing
  the motion, that change is offered.

## Layout of the code

| Path | Contents |
| --- | --- |
| `src/core/types.ts` | model and result types |
| `src/core/solver.ts` | constraints, position solve, force balance, sweep |
| `src/core/optimize.ts` | goal and limit evaluation, the optimizer, sensitivities |
| `src/core/presets.ts` | six example mechanisms |
| `src/ui/` | React interface: model tables, 3D view, chart, panels |
| `tests/core.test.ts` | solver tests |
| `tests/complex.test.ts` | many-part mechanisms against physical laws and closed forms |
| `tests/random.test.ts` | 120 generated mechanisms against the same laws |
| `tests/regressions.test.ts` | one test per defect found in review |
| `tests/step1.test.ts` | dead-centre starts, non-unique forces, travel stops |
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

- Forces are static. There is no inertia, friction or contact.
- Parts are known only by their points, mass and centre of mass. Nothing checks
  whether two parts would collide.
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
- The optimizer is a global sampling followed by local searches. It is
  repeatable and was consistent on the examples, but it does not prove that a
  result is the global best.
