# Six-axis base dynamics feedforward — derivation and design

**Status: derived and specified, not implemented.** What exists today is the
translation-only feedforward audited in
[the stage 1 and 2 record](README.md#14-computeinertialtorque---inputs-formula-signs-frames).
This document is what a rotational one has to compute, which terms matter at
the amplitudes this project uses, how it avoids double-counting the
compensations already in the loop, and one latent bug the six-axis model
introduced that it must fix. See "Not implemented" at the end.

## 1  Conventions

**Frames.** `B` is `base_link`, the arm's root and the frame the controller's
`root_name` names. It is attached to the moving base, so it is non-inertial.
Everything below is expressed in `B` unless said otherwise. `W` is `world`.

**Reference point.** The origin of `B`, which is where
`/base_pose_ground_truth` and `BaseMotionState` evaluate linear motion, and
which is **not** the gimbal pivot — the six-axis model keeps
`associate_joint` so the two stay distinct, and that distinction is exactly
what makes the linear acceleration at `B`'s origin differ from the pivot's
under tilt.

**Base motion.** `a_O` the linear acceleration of `B`'s origin, `ω` its
angular velocity, `α` its angular acceleration. Sources, with their kind:

| symbol | from | kind |
|---|---|---|
| `R_WB` | `BaseMotionState.pose.orientation` | measurement (Gazebo pose, clean) |
| `ω` | `BaseMotionState.twist.angular` | estimate, fitted from the pose |
| `α` | `/gantry/target_angular_acceleration` | **analytic**, the commanded waveform |
| `a_O` | `/gantry/base_linear_acceleration` | analytic, through the velocity-loop model |

`α` is taken from the analytic topic rather than from
`BaseMotionState.acceleration.angular` because the measured one is 1.7x the
commanded peak at best, with 4.5 % of its power above the band — usable for
validation, not for multiplying by an inertia matrix. See
[six_dof.md](six_dof.md#base-acceleration-estimate). This matches what the
translation path already does.

**Gravity.** `g_W = (0, 0, −9.81)`. In `B` it is `g_B = R_WB^T g_W`, and
**that is the part the current code gets wrong under rotation** — see §5.

**Signs.** A base accelerating at `+a` loads every link exactly as a gravity
field of `−a` would. That is why the existing code calls `JntToGravity` with
`apparent_gravity = −e_axis` to get the torque per unit acceleration along an
axis (`cartesian_velocity_controller.cpp:741-749`), and the same sign rule
carries through everything below.

## 2  What the arm has to do

The tool is to hold still in `W`. Let `r`, `ṙ`, `r̈` be the tool's position,
velocity and acceleration **relative to `B`** — what the joints produce — and
`ω_rel`, `α_rel` its angular velocity and acceleration relative to `B`.

The world acceleration of a point moving in a rotating frame is

```
a_W = a_O + α × r + ω × (ω × r) + 2 ω × ṙ + r̈
```

Setting it to zero, and likewise the world angular acceleration
`α_W = α + α_rel + ω × ω_rel` with `ω_rel = −ω` from zero world angular
velocity:

```
r̈     = −[ a_O + α × r + ω × (ω × r) + 2 ω × ṙ ]        (1)
α_rel = −α                                               (2)
ṙ     = −( v_O + ω × r )                                 (3)
```

(3) is the velocity the arm must already be producing for (1)'s Coriolis term
to be the right one; it is what the outer loop's `N_p` term feeds forward
(`PIDController.cpp:604`), so it is an input here, not something this
feedforward commands.

With `ω = α = 0`, (1) collapses to `r̈ = −a_O` and (2) to `α_rel = 0`, which
is the premise the current code is written against
(`cartesian_velocity_controller.cpp:699-708`). So the translation-only case is
the degenerate case of this, and that is the first thing a test should check.

**Joint space.** With `J` the Jacobian at the tool in `B`:

```
J q̈ + J̇ q̇ = [ r̈ ; α_rel ]
q̈_ref = J# ( [ r̈ ; α_rel ] − J̇ q̇ )                      (4)
```

`J#` is the damped least-squares inverse already configured by `ik_sigma_min`
and `ik_lambda`. Fixing it at the current configuration is what makes the map
linear in the base motion, which is what lets the terms be built and weighted
separately.

## 3  The joint torque

Three pieces, and they must be kept separate because each one double-counts
against something different.

**(a) Holding the tool.** `τ_tool = M(q) q̈_ref` with `q̈_ref` from (4).
`M` is `JntToMass`. This is the existing term with a richer right-hand side.

**(b) The inertial force field on the links.** In a frame with acceleration
`a_O` and rotation `ω, α`, a link of mass `m_i` whose centre of mass sits at
`c_i` with velocity `ċ_i` relative to `B` carries an inertial force and, about
its own centre of mass, an inertial moment:

```
F_i = −m_i [ a_O + α × c_i + ω × (ω × c_i) + 2 ω × ċ_i ]
M_i = −[ I_i α + ω × (I_i ω) ]                           (5)
```

with `I_i` the link's rotational inertia about its centre of mass, expressed
in `B`.

The `a_O` part is **uniform** across links, which is the whole reason the
current code can use `JntToGravity`: a uniform field is a gravity field, and
KDL's gravity torques are linear in it. Every other part of (5) depends on
`c_i`, so no uniform-field solver can produce it.

**(c) Gravity under tilt.** `τ_g = G(g_B) − G(g_B0)`, see §5.

## 4  Mapping to KDL

**(a) and (c)** need nothing new. `JntToMass`, `JntToJacDot` and the three
`unit_acceleration_models_` already built at
`cartesian_velocity_controller.cpp:501-506` cover them. Those three are
`ChainDynParam`s with unit gravity along `−x`, `−y`, `−z`, so because gravity
torque is linear in the field,

```
G(v) = −( v_x G_x + v_y G_y + v_z G_z )
```

for any field `v` — which gives the tilt correction in §5 and the `a_O` part
of (5) with no allocation in the control loop. `ChainDynParam`'s gravity is
fixed at construction, so this linearity is the only way to rotate gravity
each cycle without rebuilding the solver.

**(b)'s non-uniform part** needs per-link wrenches, and
`KDL::ChainIdSolver_RNE::CartToJnt(q, q̇, q̈, f_ext, τ)` takes them. The
convention matters and is easy to get wrong: `/usr/include/kdl/
chainidsolver_recursive_newton_euler.hpp:37,56` states the external wrenches
are **"expressed in the segments reference frame"**, so each wrench must be
rotated into its own segment's frame and referred to that segment's origin —
`f_ext[i] = F_i.Inverse() * wrench_in_B` with `F_i` the segment's pose in `B`,
since KDL's `Frame * Wrench` moves a wrench from the frame's local
coordinates to its parent and shifts the moment with it.

Isolating the `f_ext` contribution, so the arm's own Coriolis and gravity do
not come along:

```
τ_field = RNE(q, q̇, 0, f_ext) − RNE(q, q̇, 0, 0)
```

both with zero gravity. **This subtraction is not optional** and it is also
the test: with a uniform `f_ext` equivalent to a field `v`, `τ_field` must
equal `G(v)` from the linearity above. That is an exact identity, it needs no
simulator, and it is the check that pins the frame and sign convention. Write
it before trusting any number out of this path.

## 5  The latent bug: gravity in base_link

`sim_pid_control/config/sim_vel_controller.yaml:161-163` says, of
`gravity: [0, 0, -9.81]`:

> Gravity in root_name. Valid here because every joint between world and
> base_link has rpy 0 and the only rotation is about z.

**The six-axis model breaks that premise.** It inserts pitch and roll between
the plate and the arm, so `base_link` tilts and `g_B = R_WB^T g_W` is no
longer `(0, 0, −9.81)`. The solver is built once at init
(`cartesian_velocity_controller.cpp:190-196`) with the constant, so with
`six_dof_gantry:=true` the existing gravity feedforward — `ff_gravity: 1.0`,
applied every cycle at `:279-290` — is wrong by `G(g_B) − G(g_B0)` whenever
roll or pitch is non-zero.

At the shipped 8 mrad amplitudes the unmodelled lateral field is
`9.81 × 0.008 = 0.078 m/s²`, about 0.8 % of gravity, so on an arm of roughly
20 kg it is order 1.6 N at the tool — small, systematic, and growing linearly
with tilt. It is a bug today, independent of stage 4, and it is why the tilt
correction is listed as its own term in §3 rather than folded into the
inertial field.

## 6  Which terms actually matter here

At the amplitudes in `gantry_multisine_6dof.yaml` — 6 mm and 8 mrad per axis,
tones from 0.5 to 1.75 Hz, giving `α` ≈ 0.6 rad/s², `ω` ≈ 0.07 rad/s,
`a_O` ≈ 0.25–0.47 m/s², link centres of mass 0.1–0.8 m from `B`'s origin:

| term | magnitude | verdict |
|---|---|---|
| `a_O` (uniform) | 0.25–0.47 m/s² | dominant, already implemented |
| `α × c` tangential | ~0.3 m/s² | **comparable to `a_O` — the term worth adding** |
| gravity under tilt | 0.078 m/s² | small, systematic, a bug today (§5) |
| `I α` link rotational | ~0.06 N·m | small |
| `ω × (ω × c)` centripetal | ~0.003 m/s² | negligible, two orders down |
| `2 ω × ċ` Coriolis | ~0.007 m/s² | negligible |
| `ω × (I ω)` gyroscopic | negligible | negligible |

So the useful implementation order is: the tangential term and the tilt
correction first, the rest for completeness. Centripetal and Coriolis scale as
`ω²` and would only matter at roughly ten times these rates — worth
re-checking before any run at larger rotation amplitudes, not worth
optimising for now.

## 7  Avoiding double counting

Four compensations already act on this arm. The rotational feedforward must
not repeat any of them.

| already there | what it covers | overlap |
|---|---|---|
| `computeFeedforwardOffset()`, `:279-290` | the arm's own `G + C q̇` in `B` | **Gravity overlaps.** §3(c) must be the *difference* `G(g_B) − G(g_B0)`, never `G(g_B)`, or gravity is applied twice. The arm's own Coriolis `C(q, q̇) q̇` does not overlap: it is the arm's motion against itself, while `2 ω × ṙ` is the arm's motion against the base's rotation. Different terms, both needed. |
| `computeInertialTorque()`, `:698-789` | the base's linear acceleration | Replaced, not added to: (1) with `ω = α = 0` reproduces it exactly. |
| `N_p`, `N_d` in `PIDController.cpp:604` | the base twist and its derivative carried to the tool, as a *velocity* command | No torque overlap — a different actuator path. But `N_p` is what makes (3) true, so it is a precondition here, and switching it off invalidates the Coriolis term. |
| the outer world-frame PID | the residual error | Feedback on what is left; no model overlap. |

## 8  Modes

`base_feedforward_mode`, one parameter, three values, so the three can be
compared in one experiment with everything else fixed:

- `off` — no inertial torque at all. `inertia_feedforward: false` today.
- `legacy` — translation only, the current behaviour, bit for bit. This is
  what keeps the stage 1 baseline comparable, so it must stay reachable and be
  the default until the six-axis path is validated.
- `six_dof` — §3 in full.

`legacy` must be exactly the current code path and not a special case of the
new one, or the stage 1 comparison stops being a control.

## 9  Tracing

Per the brief, four quantities per joint per cycle, which the existing
`InertialFeedforwardState` already carries three of: the raw control command
`q_cmd_`, the feedforward torque, the position offset the torque maps to
through the servo (`:948`), and the final joint command (`:965`). The six-axis
path adds the three torque pieces of §3 separately — holding, field, tilt —
because a sign error in one of them is invisible in their sum.

## 10  Verification this needs

- **The `f_ext` identity in §4**, as a unit test. No simulator.
- **Zero base motion**: every piece must be identically zero, so that
  enabling the mode cannot move the arm.
- **Pure translation**: `six_dof` must equal `legacy` to within solver
  tolerance, and the stage 1 paired baseline must reproduce. This is the
  degeneracy check and the regression check in one.
- **Single-axis rotation**, one axis at a time, where the expected sign of
  each term can be reasoned about by hand.
- **Mixed**, for cross terms.
- Each against `off` and `legacy`, paired, same waveform and seed.

## Not implemented

Everything above is derivation and specification. No code was written for it.
The reason is honest rather than technical: the pieces that would make it
trustworthy — the `f_ext` convention test, the zero-motion and
pure-translation degeneracy checks, and the stage 1 regression — are the bulk
of the work, and a feedforward with an unverified sign in one term is worse
than none, because it quietly degrades the result it is supposed to improve
and the degradation looks like tuning.

What is ready to build on: the state interface it needs now exists and is
clean (`BaseMotionState`, §1), the analytic `α` it should consume is already
published, the term magnitudes in §6 say what to write first, and §5 is a bug
worth fixing whether or not the rest follows.
