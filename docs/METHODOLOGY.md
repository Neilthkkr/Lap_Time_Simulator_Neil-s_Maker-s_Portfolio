# How This Lap Time Simulator Works

*A complete walkthrough of the physics, math, and solving logic behind `laptimesim` — written so a high
school student (comfortable with algebra and a little trigonometry) can follow every step, and precise
enough that it matches the code exactly, function by function.*

---

## Contents

1. [The Big Picture](#1-the-big-picture)
2. [The Track: Turning a Line on a Map into Numbers](#2-the-track-turning-a-line-on-a-map-into-numbers)
3. [Tires: How Much Grip Do You Actually Have?](#3-tires-how-much-grip-do-you-actually-have)
4. [Aerodynamics: Downforce, Drag, and the Active Rear Wing](#4-aerodynamics-downforce-drag-and-the-active-rear-wing)
5. [The Forward-Backward Solver: How a Lap Actually Gets Calculated](#5-the-forward-backward-solver-how-a-lap-actually-gets-calculated)
6. [The Powertrain: Turning Fuel and Electricity into Motion](#6-the-powertrain-turning-fuel-and-electricity-into-motion)
7. [Energy Management: The Battery's Story Around the Lap](#7-energy-management-the-batterys-story-around-the-lap)
8. [The 2026 Power Unit: What Changed and Why](#8-the-2026-power-unit-what-changed-and-why)
9. [Checking the Model Is Actually Right](#9-checking-the-model-is-actually-right)
10. [Glossary](#10-glossary)
11. [The Presentation Tab: Watching a Lap (and an Active Wing) Animate](#11-the-presentation-tab-watching-a-lap-and-an-active-wing-animate)

---

## 1. The Big Picture

A **lap time simulator** answers one question: *if a car and driver were both driving as fast as
physically possible, how long would one lap take, and how fast would the car be going at every point
around the track?*

It does **not** simulate a driver's hands and feet, tire smoke, or suspension bouncing. Instead it asks,
at every single point around the track: *what is the fastest speed the car could possibly be going right
here, without losing control or running out of tire grip?* String those answers together and you get a
full speed trace for the lap — and integrating time over that speed trace gives you the lap time.

This is called a **quasi-steady-state** simulation. "Quasi-steady" means: at each point, we pretend the
car is momentarily in a stable, unchanging state (so ordinary force-balance equations apply), even though
in reality the car is constantly accelerating, braking, and turning. Real Formula 1 teams use exactly this
kind of tool during car design, long before a physical car exists, because it's fast to run (a lap
computes in well under a second) and it isolates *pure vehicle capability* from driver skill.

The simulator is built from four cooperating objects, each with one clear job:

```
 Track                Car                  Driver                Lap
 -----                ---                  ------                ---
 the racing line,     the vehicle's        the strategy layer    the solver: combines
 curvature, distance  physics: tires,      (when to use          Track + Car + Driver
 markers, speed       aero, engine,        electric boost,       into one speed trace
 limits, DRS zones    gearbox, energy      throttle behavior)    and lap time
```

> **In the code:** [`laptimesim/src/track.py`](../laptimesim/src/track.py) → `Track`,
> [`laptimesim/src/car.py`](../laptimesim/src/car.py) → `Car` (plus `CarHybrid`, `CarHybrid2026`,
> `CarElectric`), [`laptimesim/src/driver.py`](../laptimesim/src/driver.py) → `Driver`,
> [`laptimesim/src/lap.py`](../laptimesim/src/lap.py) → `Lap`. `main_laptimesim.py` builds all four and
> calls `Lap.simulate_lap()`.

Every section below follows the order these objects are actually used: first the track is turned into
numbers, then the car's physical limits (tires, aero, engine) are defined, then the solver walks around
the track finding the fastest possible speed everywhere, and finally the energy system is layered on top.

---

## 2. The Track: Turning a Line on a Map into Numbers

A track file starts as nothing more than a list of (x, y) coordinates tracing the racing line — the path
a car actually follows through a lap, hugging the inside of corners and using the full width of the road
on exit.

### 2.1 From points to a smooth curve

A raw list of points is jagged. The simulator fits a smooth **spline** — a curve built from connected
cubic polynomial segments — through the raceline points, then walks along that spline at equal, fixed
distances (by default every 5 metres) to produce a new, evenly spaced set of points. This matters because
the solver takes one calculation "step" per point, and evenly spaced points mean every step covers the
same distance, `stepsize`, no matter how curvy or straight the track is there.

> **In the code:** `Track.__prep_raceline()`, using the external `trajectory_planning_helpers` library's
> `calc_splines` and `interp_splines` functions.

Every point also gets a running **distance from the start line**, stored in the array `dists_cl` (the
`_cl` suffix means "closed lap" — it includes both the start and the point back at the finish, so it has
one more entry than every other array). If a track is 5000 m long and points are spaced 5 m apart, this
array looks like `[0, 5, 10, 15, ..., 4995, 5000]`.

### 2.2 Curvature: how sharp is this corner, exactly?

The single most important number describing a corner is its **curvature**, written `κ` (Greek letter
*kappa*) and measured in radians per metre. It is the reciprocal of the corner's radius:

```
κ = 1 / R
```

A gentle, sweeping corner has a large radius `R` and therefore a *small* curvature. A tight hairpin has a
small radius and a *large* curvature. A perfectly straight section has infinite radius, so `κ = 0`. The
simulator computes curvature at every point directly from the spline's geometry (curvature is a standard
property of any smooth curve — it comes from how fast the curve's direction is turning per metre
travelled) and lightly smooths it with a moving-average filter so that tiny wiggles in the raw raceline
data don't produce unrealistic curvature spikes.

> **In the code:** `Track.__prep_raceline()` computes `self.kappa` via
> `trajectory_planning_helpers.calc_head_curv_an`, then optionally smooths it with `conv_filt`.

Curvature is the bridge between geometry and physics: a car travelling at speed `v` around a corner of
curvature `κ` needs a sideways (**centripetal**) acceleration of

```
a_y = v² · κ
```

This one equation is *why* curvature matters so much — every corner-speed calculation in the whole
simulator starts here. It comes directly from circular motion: an object moving at speed `v` around a
circle of radius `R` needs a centre-seeking acceleration of `v²/R`, and since `κ = 1/R`, that's `v²·κ`.

### 2.3 Zones: DRS, pit lane, sectors

The track file also marks special zones by distance: sector boundaries (for splitting the lap time into
S1/S2/S3), a pit lane speed limit zone, and (for pre-2026 cars) DRS activation/deactivation points. These
are stored as **indices** into the point arrays (`zone_inds`), found by locating whichever point's
distance is closest to the zone's boundary distance.

> **In the code:** `Track.__get_zone_bounds()`, `Track.__set_drs()`.

---

## 3. Tires: How Much Grip Do You Actually Have?

Everything a car does — accelerate, brake, turn — happens through four small contact patches of rubber
touching the road. The tire model answers: *at this exact moment, with this much weight on this wheel,
how much force can that tire actually produce?*

### 3.1 Weight isn't shared equally

A car's weight is not spread evenly across all four tires all the time. Three things shift it around:

- **Static distribution** — determined by where the engine, driver, and battery physically sit. A
  mid-engined car with more weight over the rear will naturally load the rear tires more, even standing
  still.
- **Load transfer under acceleration/braking** — when a car accelerates, weight shifts backward onto the
  rear tires (this is why cars "squat" under power and "dive" under braking, front to rear).
- **Load transfer while cornering** — weight shifts sideways onto the outside tires (this is why a car
  leans and why racing drivers can feel the outside tires working harder mid-corner).
- **Downforce** — aerodynamic force pushing down on the car, described fully in Section 4, which adds
  extra load on top of the car's actual weight and grows with the *square* of speed.

Each of the four wheel loads `F_z` (front-left, front-right, rear-left, rear-right) is calculated as:

```
F_z = (static share of weight)
      ± (longitudinal transfer term) × a_x
      ± (lateral transfer term)      × a_y
      + (aero downforce term)        × v²
```

with the sign of each transfer term flipped between left/right or front/rear wheels to reflect which way
weight is currently moving.

> **In the code:** `Car.__init__()` precomputes the constant parts of this formula (`f_z_calc_stat`), and
> `Car.tire_force_pots()` assembles the full per-wheel load `f_z_fl`, `f_z_fr`, `f_z_rl`, `f_z_rr` at
> every solver step.

### 3.2 Grip isn't a fixed number either

The simplest possible friction model says the maximum horizontal force a tire can produce is
`F = μ · F_z` — a single constant `μ` ("mu," the coefficient of friction) times the load on the tire. Real
tires are more subtle: as load increases, the *coefficient itself* gradually drops (a heavily loaded tire
doesn't grip proportionally as well as a lightly loaded one — the rubber can't distribute the extra load
perfectly). The simulator captures this with a **load-sensitive** friction coefficient:

```
μ_x(F_z) = mux + dmux_dfz × (F_z − F_z0)
F_x_potential = μ_track × μ_x(F_z) × F_z
```

(and the identical pattern for the sideways direction, using `muy` and `dmuy_dfz`). Here `F_z0` is a
reference (nominal) load the tire data was measured at, `mux`/`muy` are the friction coefficients *at*
that reference load, and `dmux_dfz`/`dmuy_dfz` are small **negative** numbers — so as `F_z` climbs above
`F_z0`, the bracket shrinks, pulling the effective friction coefficient down. The overall available force
still *increases* with load (because `F_z` itself is climbing faster than the coefficient is falling) —
just not in a straight line. `μ_track` is a separate multiplier representing how grippy the asphalt itself
is (1.0 = full dry grip, lower for a wet or "green" track).

> **In the code:** `Car.tire_force_pots()`, using `pars_tires["f"/"r"]["mux"/"muy"/"dmux_dfz"/"dmuy_dfz"/"fz_0"]`.

### 3.3 The friction ellipse — you can't have it all at once

A tire's grip is a **shared budget**. Force spent turning the car is force *not available* for
accelerating or braking, and vice versa. Picture the potential braking/accelerating force on one axis and
the potential cornering force on the other axis: the combination of forces a tire can produce traces out
an ellipse (a circle, in the simplest case), not a square. The simulator models this directly:

```
F_x_possible = F_x_potential × ( 1 − (F_y / F_y_potential)^n )^(1/n)
```

Read this as: "start with the maximum straight-line force the tire could produce if it weren't cornering
at all (`F_x_potential`), then shrink it based on how much of the tire's sideways grip budget (`F_y /
F_y_potential`) is already being spent on cornering." When `F_y` is zero (driving in a straight line), the
bracket is 1 and you get full braking/accelerating force. When `F_y` reaches `F_y_potential` (cornering at
the absolute limit), the bracket hits zero — there is *nothing* left for acceleration or braking. The
exponent `n` (`tire_model_exp` in the vehicle file, typically between 1 and 2) controls the exact shape of
the ellipse.

> **In the code:** `Car.calc_f_x_pot()`. Front/rear axle potentials are combined according to the car's
> drivetrain layout (`RWD`/`FWD`/`AWD`), and `limit_braking_weak_side` optionally uses the *weaker* side's
> grip for both wheels on an axle during braking, since a limited-slip differential can balance power
> delivery during acceleration but a brake pedal can't discriminate between an inside and outside wheel.

---

## 4. Aerodynamics: Downforce, Drag, and the Active Rear Wing

### 4.1 The two forces air produces

Air flowing over and under a moving car produces two forces, both proportional to the **square** of
speed — which is why aerodynamics barely matters at 30 km/h but dominates at 300 km/h:

```
Downforce:  F_z = 0.5 × C_L × A × ρ × v²
Drag:       F_x = 0.5 × C_D × A × ρ × v²
```

`C_L` and `C_D` are dimensionless shape coefficients (how "slippery" or how much downforce-generating the
body/wings are), `A` is a reference area, `ρ` ("rho") is air density, and `v` is speed. In this codebase,
`C_L × A` and `C_D × A` are always stored multiplied together as single numbers (`c_z_a_f`, `c_z_a_r`,
`c_w_a_body`), since the simulator never needs the area on its own.

Downforce pushes the tires harder into the road, which — as Section 3.1 showed — directly increases how
much grip they can produce. This is *why* a race car can corner at speeds that would be impossible on
plain tire grip alone. Drag is pure cost: it's a backward-pushing force the engine has to overcome to
maintain speed, which is why top speed on a straight is ultimately a battle between engine power and drag.

> **In the code:** `Car.air_res()` (drag), and the aero term inside `Car.tire_force_pots()` (downforce, as
> part of the wheel-load formula from Section 3.1).

### 4.2 Two actuated surfaces, coordinated together (2026 cars), or one fixed + one actuated (pre-2026)

For pre-2026 vehicles, this simulator models the **front wing as fixed** (one constant coefficient,
`c_z_a_f`) and the **rear wing as the only actuated surface**. For 2026-spec vehicles (`CarHybrid2026`),
the front wing is actuated too, but only ever in lockstep with the rear wing as a single coordinated
**X-Mode (Straight Mode, low drag) / Z-Mode (Corner Mode, high downforce)** switch — matching the real
FIA 2026 regulation, which has no independent front-wing control. There is no in-between state for the
front wing: it's either the X-mode pair or the Z-mode pair (`Car.get_frontwing_aero(mode)`), both
user-supplied representative values (`frontwing_aero` in the vehicle `.ini`) rather than tested CFD sweep
data, since the front wing isn't this project's focus (see the wing-map caveat below for the rear wing).

The rear wing has finer resolution: its AoA can change to any *tested* angle, and every rear-wing aero
number is looked up from an **AoA map**: a small table, usually built from CFD (computational fluid
dynamics) sweep data, listing `cz_a_r` (rear downforce coefficient) and `cw_a_r` (rear drag coefficient)
at a handful of tested wing angles.

```
aoa_deg,cz_a_r,cw_a_r
0.0,0.720,0.156
5.0,0.955,0.217
10.0,1.190,0.278
...
```

For 2026 cars, the rear wing's AoA also determines the coordinated front wing's mode: sitting at the map's
lowest tested angle (wing fully retracted) means X-mode; anything above that — including an
optimizer-chosen intermediate angle — means Z-mode (`Track.frontwing_mode`, derived automatically
alongside `Track.rearwing_aoa`, see `Track.set_aoa_schedule()`/`set_aoa_uniform()`).

Total drag is then `c_w_a_body + cw_a_f(mode) + cw_a_r(AoA)`, and total downforce is
`cz_a_f(mode) + cz_a_r(AoA)`, where `cz_a_f(mode)`/`cw_a_f(mode)` are the fixed `c_z_a_f`/0 for pre-2026
cars (front wing never changes) or the X/Z pair for 2026 cars. **A known simplification**: `c_w_a_body` is
documented as "body/floor/front wing" drag from the pre-2026 era, when the front wing had no separate
drag term of its own — now that 2026 cars have an explicit `cw_a_f(mode)`, there's no reliable way to know
how much of the old `c_w_a_body` number was already implicitly front-wing drag, so it's added on top
rather than subtracted from, at the cost of a small, acknowledged risk of double-counting front-wing drag
for 2026 vehicles.

**Important design choice — no interpolation.** Early versions of this simulator linearly interpolated
between rows of the AoA map to answer for *any* angle, even ones that were never actually tested. That was
deliberately removed: a wing's behaviour between two tested angles (especially anywhere near aerodynamic
stall) isn't guaranteed to fall neatly on a straight line between the two nearest data points, so
*guessing* it can silently produce wrong numbers. The simulator now requires an **exact match** to a
tested AoA row (within tiny floating-point tolerance) and raises a clear error — listing every angle that
*is* available — if you ask for anything else. This means every number the simulator ever reports for the
rear wing came directly from real tested data, never from a guess.

> **In the code:** `laptimesim/src/aero_map.py` → `load_aero_map()` (reads the CSV) and
> `lookup_aero_map()` (the exact-match lookup, raising `ValueError` on any non-tested angle).

### 4.3 An "active" wing: AoA that changes around the lap

Because the rear wing's angle is looked up fresh at every single point around the track (via a per-point
array, `Track.rearwing_aoa`), it can be different in every corner and every straight — exactly like a real
actuated wing that repositions itself as the car moves around the circuit. Two ways this array gets filled
in:

- **`Track.set_aoa_uniform(aoa)`** — one constant angle for the whole lap (used to test "what if the wing
  just stayed at 10° the entire lap?").
- **`Track.set_aoa_schedule(segments, aoa_by_segment)`** — a different, fixed angle for each *segment* of
  the track (see 4.4), producing a genuine corner-by-corner active-aero schedule.

### 4.4 Finding the best angle automatically: segmentation and coordinate descent

To find the *best* wing angle for each part of the track without a human manually drawing corner
boundaries, the simulator reuses data it already has: the curvature array `κ` from Section 2.2.

**Step 1 — segment the track automatically.** Walk along every point; label it `"corner"` if
`|κ|` exceeds a threshold, otherwise `"straight"`. Merge consecutive same-label points into one segment,
and fold any segment shorter than a minimum length (50 m by default, to avoid noise) into its neighbour.
The result is a short, ordered list like *Straight (0–330 m) → Corner (330–450 m) → Straight (450–1000 m)
→ ...* — nothing invented, just grouped curvature data.

> **In the code:** `laptimesim/src/segments.py` → `identify_segments()`.

**Step 2 — establish two honest starting points.** Two whole-lap-honest baselines are simulated for
comparison: a **binary (two-position) schedule** — the wing's lowest tested AoA on every straight, highest
in every corner — and the **best single constant AoA** for the entire lap. Both are single,
uniform-context simulations, so both numbers are trustworthy on their own. For 2026 cars, the binary
schedule *is* the real "Standard X/Z Mode" — the same corner/straight segmentation directly drives the
regulation's X-Mode/Z-Mode switch for every normal lap run (`main_laptimesim.build_lap_objects()`), not
just a sweep-tool comparison point.

> **In the code:** `segments.build_binary_schedule()`; the best-constant-AoA loop lives directly in
> `run_aero_sweep()`.

**Step 3 — refine by coordinate descent, verifying every change on the real lap.** Starting from
whichever of the two baselines above is already faster, the refinement visits each segment in turn and
tries every candidate AoA for *that segment only*, holding every other segment fixed at its current
value — and, critically, measures each trial by re-simulating the **entire, real lap**, never an isolated
per-segment estimate. A change is kept only if it genuinely lowers the true total lap time; otherwise the
segment's angle is left as it was. This repeats for a small number of passes (2 by default) so that a
segment revisited later can react to its neighbours having since changed.

An earlier version of this feature instead measured each segment's time *in isolation* — the whole lap
held at that segment's own candidate angle — and just picked whichever isolated measurement was fastest
per segment. That turned out to be unsound: a segment's isolated best angle is measured with the *rest of
the lap* also at that same angle, not with its actual neighbours in the final assembled schedule, and
because entry speed carries over between segments (and braking for a corner often starts inside the
preceding straight), segments are not actually independent. Angles that looked like local wins in
isolation could — and did — add up to a slower real lap once assembled. Verifying every change on the
real, complete lap (as the coordinate-descent approach does) closes that gap: since a change is only ever
kept when it measurably helps the real lap, and the process starts from an already-honest baseline, the
final result is mathematically guaranteed to be at least as fast as both baselines from Step 2 — never
slower.

> **In the code:** `segments.refine_schedule_coordinate_descent()`.

**Cost of that guarantee.** Because every trial requires a full lap re-simulation rather than reading it
off a small pre-computed table, this step runs roughly `segments × tested angles × passes` full-lap
simulations — for a typical circuit and a 5-angle map with 2 passes, on the order of a few hundred
simulations rather than a handful. Each lap solves in well under a second, so a full sweep takes on the
order of minutes rather than seconds — a deliberate trade of speed for a correctness guarantee that could
not otherwise be made.

> **In the code:** `main_aero_sweep.py` → `run_aero_sweep()` orchestrates all of the steps above.

### 4.5 Reading the trade-off: aero balance and L/D

Two derived numbers make the wing's effect easier to interpret at a glance:

```
Aero balance (front %) = cz_a_f(mode) / (cz_a_f(mode) + cz_a_r(AoA))  ×  100
L/D                     = (cz_a_f(mode) + cz_a_r(AoA)) / (c_w_a_body + cw_a_f(mode) + cw_a_r(AoA))
```

Since the front wing never changes, **aero balance** directly shows how the rear wing's setting shifts the
car's front-to-rear grip balance: a low-AoA setting (less rear downforce) pushes the balance *toward the
front* — front tires now carry a bigger relative share of the car's total downforce, generally biasing the
car toward understeer (the front end feels like it wants to run wide first). A high-AoA setting shifts
balance toward the rear, biasing toward oversteer (more relative rear grip, easier rotation, but the front
may feel light). **L/D** (lift-over-drag, using "lift" loosely to mean downforce here) is a simple
efficiency score — how much downforce you're getting per unit of drag cost; a higher number means a more
aerodynamically efficient setting.

> **In the code:** `segments._segment_aero_row()` computes both, for the final AoA chosen per segment.

---

## 5. The Forward-Backward Solver: How a Lap Actually Gets Calculated

This is the heart of the whole simulator: the algorithm that walks around the track, point by point, and
decides the fastest possible speed at every one. It's called the **Forward-Backward-Plus (FB+)** method.

### 5.1 The core idea

At any point on the track, a car's speed is limited by one of two things:

1. **How much grip is left over for cornering, right now, at this speed.** If this is the limit, the
   fastest speed here is a genuine **corner-speed limit** — the car literally cannot go around this bend
   any faster without sliding off.
2. **How much braking is needed *before* an upcoming corner-speed limit, working backward from it.** A car
   doesn't teleport down to a slower speed; it has to decelerate over some distance, and that deceleration
   is itself limited by tire grip. So the speed profile *leading into* a slow corner is shaped by braking
   physics, not by the corner's own limit.

The solver therefore makes two passes that constantly interact:

- **Forward pass:** starting from wherever the car currently is, accelerate as hard as the engine, tires,
  and any speed limits allow, one small step (`stepsize`, ~5 m) at a time.
- **Backward pass:** whenever the forward pass runs into a point it *cannot* physically reach at the speed
  it arrives at (because the corner ahead has a lower speed limit than the car is currently carrying), the
  solver stops going forward and instead works *backward* from that limiting point, figuring out how far
  back braking needed to have started.

The two passes keep handing off to each other all the way around the lap until every point has a speed
that satisfies both constraints simultaneously.

> **In the code:** `Lap.simulate_lap()` calls the private method `Lap.__fbplus()`, which contains this
> entire two-pass loop.

### 5.2 Finding the cornering speed limit: binary search

Before the forward pass can even begin, the solver needs to know: *at this corner's curvature, what's the
theoretical maximum speed, assuming the car is neither accelerating nor braking (a_x = 0), just balancing
on the edge of grip?*

There's no simple formula for this, because the tire's grip depends on load (Section 3.1), load depends on
downforce, and downforce depends on speed — the very thing being solved for. The equations are coupled.
Instead of solving them algebraically, the simulator uses **binary search**: try a candidate speed, check
whether the tires *could* sustain that much cornering force at that speed (with enough grip left over just
to coast against drag and rolling resistance), and then narrow the search:

- If the candidate speed is achievable → it's a *lower bound*; try a higher speed next.
- If it's not achievable → it's an *upper bound*; try a lower speed next.

Each check halves the remaining range of possible speeds, so instead of checking hundreds of candidate
speeds one by one, the answer converges in only about 9–10 checks (since 2¹⁰ ≈ 1000, roughly matching the
546-speed search grid used here) — dramatically faster than a brute-force scan, at essentially the same
accuracy.

> **In the code:** `Car.v_max_cornering()`. The same binary-search pattern (try a candidate, narrow the
> range) reappears in `Car.calc_max_ax()`, used to find the maximum longitudinal acceleration available
> at a given cornering load.

### 5.3 The forward pass: simple kinematics, one step at a time

Once the solver knows it's safe to accelerate at point `i` (the cornering check from 5.2 passes, and the
car isn't already at a track speed limit), it:

1. Finds the maximum possible acceleration `a_x` the tires and remaining grip budget allow
   (`calc_max_ax`), and separately, how much acceleration the powertrain can actually *deliver*
   (limited by engine + electric motor torque and drag, described in Section 6).
2. Takes the smaller (more limiting) of the two.
3. Steps the velocity forward using straight-line kinematics for constant acceleration over a small
   distance `Δs` (the step size):

```
v[i+1]² = v[i]² + 2 · a_x · Δs
```

This is the same equation you'd meet in an introductory physics class (`v² = v₀² + 2as`) — it's exact for
truly constant acceleration, and since each step only covers a few metres, treating acceleration as
constant *within* one step is an accurate approximation.

> **In the code:** `Lap.__fbplus()`, "CASE 1" branch (search for `# CASE 1` in `lap.py`).

### 5.4 The backward pass: braking into a corner

When the forward pass reaches a point where the car is going too fast for the upcoming corner (or a track
speed limit), the solver switches to working backward. It sets the speed *at* the limiting point to the
correct cornering-limited speed (from Section 5.2), then repeatedly asks: *what speed must the car have
had one step earlier, to be able to slow down to the speed I already know at this step, using maximum
braking?*

The tricky part: braking force depends on tire load, tire load depends on deceleration (load transfers
forward under braking) *and* on speed (downforce), and deceleration depends on how much tire force is
available — again, coupled equations with no clean formula. So the solver **iterates**: guess a speed for
the earlier point, use it to compute the achievable deceleration, use that to compute a new candidate speed
for the earlier point, and repeat. Because a plain guess → refine → guess loop can bounce around
indecisively, the solver **averages every guess made so far** each time, rather than just trusting the
newest one — a classic damping trick that makes the iteration settle down smoothly instead of oscillating.
It stops once consecutive guesses differ by less than a small tolerance, `tol`.

```
guess again → average all guesses so far → check change < tol? → done : repeat
```

This backward stepping continues, point by point, until it reaches a point where the *already-known*
forward-pass speed turns out to be lower than what braking would have required anyway — meaning the
forward pass had already planned to be slow enough there on its own, so the two passes agree and merge
back together. The solver then resumes the forward pass from that point.

> **In the code:** `Lap.__fbplus()`, "CASE 2" branch, particularly the inner `while True:` convergence
> loop.

### 5.5 Putting it together

Across one full lap, the solver alternates between these two modes dozens of times — accelerating out of
every corner, hitting a cornering or speed-limit ceiling, braking backward into the next one, and
repeating — until every single point around the closed lap has a self-consistent speed. Integrating time
across that finished speed profile (`t[i+1] = t[i] + 2·Δs / (v[i] + v[i+1])`, the distance divided by the
*average* of the speeds at each end of the step) gives the sector times and the final lap time.

---

## 6. The Powertrain: Turning Fuel and Electricity into Motion

### 6.1 The engine's power curve

A real engine's maximum power isn't constant — it rises to a peak somewhere in the middle of the rev range
and falls off at both very low and very high revs. Rather than storing a huge table of measured power
values, the simulator fits a smooth cubic curve through **four known facts** about the engine:

- power at the bottom of the usable rev range (`n_begin`) equals `pow_max − pow_diff`
- power at the very top of the usable range (`n_end`) also equals `pow_max − pow_diff`
- power *peaks* at `n_max`, reaching `pow_max`
- the slope of the power curve is exactly zero at that peak (a peak is, by definition, where the curve
  stops rising and starts falling)

Four facts uniquely determine a cubic polynomial (`a·n³ + b·n² + c·n + d`), so the simulator sets up those
four conditions as a small system of linear equations and solves for `a, b, c, d` directly (using
`numpy.linalg.solve`) — a one-time calculation done when the car is first loaded.

> **In the code:** `CarHybrid.__init__()` builds the matrix and solves it (`z_pow_engine`);
> `CarHybrid.__power_engine()` evaluates the resulting cubic at any rev speed.

### 6.2 Choosing a gear

Torque and power both depend on engine speed (revs), which itself depends on road speed *and* which gear
is selected — a gearbox is really just a set of fixed ratios trading road speed for engine speed. At every
point, the solver works out what engine revs each available gear would produce at the current road speed,
and picks the **highest gear** whose revs are still below that gear's shift point — mirroring how a real
driver upshifts just before hitting the rev limiter, in whichever gear keeps revs (and therefore engine
wear/noise) as low as possible while still being able to produce enough torque.

> **In the code:** `Car.find_gear()`.

### 6.3 Splitting torque between engine and electric motor

When more force is needed than the engine alone can provide, the electric motor fills the gap — but only
if three conditions are all true: there's energy left in the battery (`es > 0`), the driver's strategy
currently allows boosting at this point (`em_boost_use`, decided ahead of time by the `Driver` class — see
Section 7), and the car is above a minimum speed for using the motor. The logic always tries the engine
first, then tops up with the motor only for whatever's left over:

```
if required torque ≤ engine's max torque:
    engine alone supplies it
elif required torque ≤ engine max + motor max  AND  boosting is currently allowed:
    engine maxed out, motor supplies exactly the remainder
else:
    both maxed out (car can't quite reach the requested torque)
```

> **In the code:** `CarHybrid.calc_torque_distr()`.

---

## 7. Energy Management: The Battery's Story Around the Lap

### 7.1 Tracking the battery like a bank balance

The car's battery charge is tracked as a single running number, `es` (energy storage, in joules),
starting from `initial_energy` at the beginning of the lap. Every simulation step either **withdraws**
from it (electric motor drive) or **deposits** into it (recuperation), exactly like a bank balance:

```
es[i+1] = es[i] + (energy recuperated this step) − (energy drawn to drive the motor this step)
```

Energy drawn to power the motor accounts for the motor's own efficiency loss — driving the wheels with,
say, 100,000 joules of *mechanical* work actually costs *more* than 100,000 joules pulled from the
battery, because some energy is lost as heat in the motor's windings:

```
electrical power drawn = (2π · revs · motor torque) / motor efficiency
```

> **In the code:** `Car.power_demand_e_motor_drive()`, and the `es_cl` bookkeeping inside
> `Lap.__fbplus()`.

### 7.2 Two ways to recuperate energy

**Braking regeneration (all cars with a motor).** Whenever the car is slowing down under braking, some of
that braking force can come from the electric motor acting as a generator instead of the friction brakes —
capturing kinetic energy that would otherwise just become heat in the brake discs:

```
energy recuperated this step = η_recup × |braking force| × step distance
```

capped at a maximum amount per lap (`e_rec_max`) that depends on the car's powertrain generation (see
Section 8).

> **In the code:** the `Case 2` (braking) branch of `Lap.__fbplus()`, using
> `pars_engine["eta_e_motor_re"]`.

**Exhaust-driven recuperation (pre-2026 F1 hybrids only).** Cars with an "electric turbocharger" — the
real-world **MGU-H** — can also recover energy directly from the engine's exhaust gas *while the engine is
producing power*, independent of braking entirely:

```
energy recuperated this step = η_MGU-H × (engine revs × engine torque × 2π) × step time
```

This formula is proportional to the engine's own mechanical power output, reflecting that more exhaust
energy is available to harvest the harder the engine is working.

> **In the code:** `Car.recuperation_mguh()` — see Section 8 for why this now lives on the vehicle class
> rather than being hardcoded into the solver, and why 2026-spec cars override it to always return zero.

### 7.3 Deciding *when* to spend the battery

The `Driver` class decides, before the lap is even solved, which points around the track are allowed to
use electric boost (`em_boost_use`), following one of several named strategies:

- **FCFB ("First Come, First Boost")** — boost is allowed everywhere; whether it's actually *used* just
  depends on whether the engine alone falls short of the requested torque at that instant.
- **LBP ("Longest [time] to Brake Point")** — greedily spends the battery first at whichever points are
  furthest (in time) from the next braking zone, on the logic that boosting early in a straight has the
  most time to convert into extra speed before the next corner forces a slowdown anyway.
- **LS ("Lowest Speed")** — greedily spends the battery first at the *slowest* points on track (e.g. corner
  exits), where an extra push in absolute terms makes the biggest relative difference to acceleration.

> **In the code:** `Driver.calc_em_boost_use()`, dispatching to `__strategy_lbp()` / `__strategy_ls()`.

### 7.4 Seeing it on screen

The GUI's **Energy Deployment** tab plots exactly this bookkeeping around the lap: the battery's running
charge (`es`) against distance, a filled red/green trace showing net deployment vs. recuperation power
at each point (`Δes / Δt`, the slope of the charge curve), and the same signal painted directly onto a
map of the track, so it's visible at a glance which corners and straights are drawing the battery down
and which are topping it back up.

> **In the code:** `gui_laptimesim.py` → `LapTimeSimGUI._show_energy_results()`.

---

## 8. The 2026 Power Unit: What Changed and Why

Formula 1's 2026 technical regulations rewrite the hybrid system significantly. The simulator models this
as a **new vehicle class** rather than new numbers in an existing one, so that older cars, electric cars,
and future regulation eras can all keep working side by side without any of them needing to know about
the others.

| | Pre-2026 (`CarHybrid`) | 2026-spec (`CarHybrid2026`) |
|---|---|---|
| MGU-K (electric motor) power | up to 120 kW | up to **350 kW** |
| Exhaust recuperation (MGU-H) | present (`recuperation_mguh` uses a real formula) | **removed entirely** (`recuperation_mguh` always returns 0) |
| ICE power | ~550–735 kW modeled | ~**400 kW** (rough 50/50 ICE-electric split, vs. ~80/20 before) |
| Minimum weight | not enforced by the class | **768 kg**, enforced |
| Fuel flow | not enforced by the class | **70 kg/h**, enforced |
| DRS | present (`drs_factor` reduces drag in DRS zones) | **removed** — `build_lap_objects()` force-disables it regardless of track config. Replaced by an automatic, coordinated front+rear X-Mode/Z-Mode system: the rear wing gets the full continuous AoA schedule from Section 4.3/4.4 (arbitrarily many states, tuned by the AoA sweep), while the front wing switches between exactly two representative states in lockstep (`Track.frontwing_mode`, `Car.get_frontwing_aero()`) — matching the real regulation's two-state, front+rear-coordinated Straight Mode/Corner Mode |
| Front wing | fixed, one coefficient (`c_z_a_f`) | actuated in lockstep with the rear wing (X-mode/Z-mode), using representative (not CFD-measured) coefficients — see Section 4.2 |

`CarHybrid2026` is a Python subclass of `CarHybrid` — it inherits essentially all of the underlying
physics (Section 6's power curve fitting, torque-splitting logic, and Section 7's energy bookkeeping are
*identical code*, since none of that actually changes under the new rules). Only two things are
overridden:

1. **`recuperation_mguh()`** always returns `0.0`, regardless of any leftover configuration value, because
   the mechanism it represents no longer physically exists on a 2026 car.
2. **A validation step**, run once when the vehicle is loaded, checks the vehicle file's numbers against
   the real regulation limits (350 kW motor cap, 768 kg minimum weight, 70 kg/h fuel flow) and raises a
   clear error immediately if any are violated — so a misconfigured vehicle file fails loudly at load time
   rather than quietly producing an illegal, too-fast lap time.

> **In the code:** [`laptimesim/src/car_hybrid_2026.py`](../laptimesim/src/car_hybrid_2026.py).

This is also why Section 7.2's exhaust-recuperation formula was moved *out* of the generic `Lap` solver
and *into* the `Car` class hierarchy as `recuperation_mguh()` — before this change, `lap.py` directly
checked `if series == 'F1'` and read `eta_etc_re` from the engine parameters itself, which meant the
general-purpose solver secretly knew about one specific regulation era's hardware. Now the solver just
asks the car object "how much do you recuperate from this?" and every powertrain generation answers for
itself.

---

## 9. Checking the Model Is Actually Right

A physics model is only useful if it's trustworthy. Three separate checks are used throughout this
codebase:

**Regression testing** — `test_laptimesim.py` runs a complete lap on a reference track and vehicle, then
compares the resulting speed trace, point by point, against a saved reference result
(`.github/testobjects/testobj_laptimesim_Shanghai.pkl`) using `numpy.allclose` (equal within a tiny
floating-point tolerance). Any change to the solver, tire model, aero model, or energy code must still
reproduce this exact reference result — this is what proves a refactor (like moving the MGU-H formula in
Section 8) didn't silently change any car's actual behaviour.

**Physical plausibility checks** — after any new feature (like the AoA sweep in Section 4.4), its output is
checked against basic physical intuition before trusting it: do tight corners actually prefer *higher*
downforce (more AoA)? Do long straights actually prefer *lower* drag (less AoA)? Does the assembled
active-aero schedule *never* perform worse than the single best fixed wing angle (since a schedule that
can freely choose the best angle per segment should, at worst, tie a fixed compromise angle, never lose to
it)? All of these were explicitly verified against real sweep output while building the feature.

**Validation against real-world regulation numbers** — the 2026 power unit model (Section 8) doesn't just
use plausible-looking numbers; its class enforces the *actual* published FIA limits, so a car built from
this class structurally cannot represent an illegal power unit.

---

## 10. Glossary

| Symbol / term | Meaning |
|---|---|
| `v` | Speed, in metres per second |
| `a_x`, `a_y` | Longitudinal (forward/back) and lateral (sideways) acceleration, m/s² |
| `κ` (kappa) | Curvature of the track at a point, 1/metres (large = sharp corner) |
| `F_z` | Normal (vertical) load on a tire — how hard it's being pressed into the road, in newtons |
| `F_x`, `F_y` | Longitudinal and lateral force a tire produces, in newtons |
| `μ` (mu) | Coefficient of friction — how much horizontal force a tire can produce per newton of vertical load |
| `C_L`, `C_D` | Aerodynamic downforce and drag coefficients (dimensionless shape factors) |
| `ρ` (rho) | Air density, kg/m³ |
| AoA | Angle of Attack — the rear wing's angle relative to the oncoming airflow |
| `cz_a_r`, `cw_a_r` | Rear wing's downforce/drag coefficients, already multiplied by wing area |
| MGU-K | Motor Generator Unit – Kinetic: the main electric motor/generator, connected to the drivetrain |
| MGU-H | Motor Generator Unit – Heat: an exhaust-driven electric generator, removed for 2026 |
| ERS | Energy Recovery System — the combined battery + MGU-K (+ MGU-H, pre-2026) hybrid system |
| `es` | Energy storage — the battery's current charge, in joules |
| DRS | Drag Reduction System — a movable rear-wing flap that cuts drag on straights (pre-2026 only) |
| FB+ | Forward-Backward-Plus — the two-pass algorithm used to solve for the lap's speed profile |
| Quasi-steady-state | A simulation approach that treats the car as momentarily balanced at every point, rather than modeling continuous dynamic motion |

---

## 11. The Presentation Tab: Watching a Lap (and an Active Wing) Animate

Every earlier section describes numbers the solver produces; this section describes a GUI feature built
purely to *watch* those numbers happen — the **Presentation** tab, a fourth results tab alongside Lap
Results, AoA Sweep, and Energy Deployment.

### 11.1 Why playback, not a live solve

Section 5 explained that the Forward-Backward-Plus solver computes an entire lap's speed profile in one
pass, working forward and backward across the *whole* track before any single point's speed is final —
it cannot causally produce "the next instant" the way a real-time physics engine would, since a point's
speed can depend on braking requirements from corners still to come. So "real time" here means: run the
full lap solve first (exactly as every other tab already does), then **animate a play-back** of the
finished, precomputed per-point arrays at real lap-time pace — with play, pause, scrub, and speed
(0.25×–4×) controls. Once the lap finishes, every trace and marker freezes in place so a viewer can
compare the finished picture at leisure, and scrubbing backward still works afterward.

> **In the code:** `gui_laptimesim.py` → `LapTimeSimGUI._show_presentation_results()` builds the static
> traces once; `_pres_tick()` (an `after()`-based loop, the same idiom `_poll_queue()` already uses)
> advances a playback clock roughly 30 times a second.

### 11.2 What it shows

A track map with an animated dot showing car position, next to three synchronized traces plotted against
distance: speed, longitudinal G, and lateral G (the same `a_y = v²·κ` from Section 2.2, plus
`a_x = Δv/Δt` for longitudinal). Every trace is drawn twice — the **Active AoA** schedule (the same
per-segment coordinate-descent result from Section 4.4, solid) against the **Standard (X/Z-mode)** wing
(the binary schedule from Section 4.4's Step 2, dashed) — with the region between them shaded wherever the
active schedule is faster, so the active wing's advantage is visible at a glance rather than left to a
single scalar lap-time delta.

Getting both traces required one small addition to `main_aero_sweep.run_aero_sweep()`: it already
simulated the Binary schedule as an honest comparison lap, but previously discarded its per-point
speed/time arrays immediately after reading off the scalar lap time (`lap.reset_lap()`). It now retains
copies (`vel_cl_binary`, `t_cl_binary`) specifically so a second, independent lap's full trace can be
plotted alongside the schedule's own.

> **In the code:** `main_aero_sweep.py` → `run_aero_sweep()`; `gui_laptimesim.py` →
> `_show_presentation_results()`.

### 11.3 Animating the wing without ever inventing an angle

A side panel shows the rear wing itself, at whatever AoA the active schedule holds at the animated dot's
current position, sourced from real 3D-render screenshots (one per *tested* AoA value — the same values
from the wing's AoA map, Section 4.2). Section 4.2's "no interpolation" rule — never guessing a wing's
behaviour at an angle that was never actually tested — applies here too: the schedule itself only ever
holds one of the tested values (never something in between), so there is never a genuine in-between angle
to render.

What *is* interpolated is display timing, which is a fundamentally different thing from guessing physics:
`_update_presentation_frame()` uses `numpy.interp()` to find where the dot/traces should sit at an
arbitrary playback timestamp between two already-known, already-solved points — smooth animation, not a
new physical claim. The wing's AoA lookup deliberately does *not* use this kind of interpolation; instead
it's read as a step function (`numpy.searchsorted`) that jumps exactly when the schedule itself jumps.

Since a schedule change is an instant jump between two tested angles, switching the displayed image
instantly would look like a jump-cut. Instead, `_update_presentation_wing()` runs a short (0.3 s)
cross-fade — a temporal blend between the previous and new image — purely a visual smoothing of an
instant discrete event, never implying a physical in-between wing position.

Real screenshots rarely arrive framed identically (different zoom, crop, or camera distance between
shots), which would otherwise make the wing visibly grow or shrink as the cross-fade runs. Each render is
therefore auto-cropped to its content (assuming a plain, near-white background) and rescaled to a
consistent on-screen footprint before display, so every tested angle's render occupies the same scale
regardless of how its source screenshot was originally framed.

> **In the code:** [`wing_renders.py`](../wing_renders.py) → `load_wing_image()` (loads + normalizes a
> real render, or procedurally draws a placeholder wing if no screenshot exists yet for that angle),
> `_autocrop_to_content()` / `_normalize_wing_image()` (the framing fix); `gui_laptimesim.py` →
> `_update_presentation_wing()` (the cross-fade), `_on_pres_wing_label_resize()` (the wing render also
> live-rescales to fill however much of the tab the wing pane is actually given).

---

*This document describes the simulator as of the rear-wing active-aero, 2026 power-unit, and Presentation
tab work. Every formula above is traceable to a specific function in the codebase — search for the "In the
code" notes throughout to find the exact source.*
