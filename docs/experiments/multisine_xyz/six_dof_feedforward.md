# Six-axis base dynamics feedforward — derivation and design

**Status: implemented.** `computeSixDofTorque()` in
`sim_cartesian_velocity_control/src/cartesian_velocity_controller.cpp`, selected
by `base_feedforward_mode: six_dof`. The translation-only law it extends is
audited in
[the stage 1 and 2 record](README.md#14-computeinertialtorque---inputs-formula-signs-frames)
and remains the default. This document is the derivation, which terms matter at
the amplitudes this project uses, how it avoids double-counting the
compensations already in the loop, one latent bug the six-axis model introduced
that it fixes, and what is verified. See "What is and is not verified" at the
end.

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
rotated into its own segment's frame and referred to that segment's origin.

**And the sign is not the one you would guess.** KDL's RNE *subtracts* `f_ext`
in its recursion — `f_ext` is the wrench the environment exerts on the segment
and the returned torques are what the joints must supply — so feeding a force
field in as `f_ext` yields the torque needed to **hold against** it, which is
the same sense as `JntToGravity` for that field, not its negative. This was
got wrong first: the test below compared against the negative and the two
agreed to the last digit in magnitude while differing in sign at every joint
and every posture. Had the test been written after the implementation, or
skipped, the whole rotational feedforward would have pushed the arm the wrong
way, and that is a failure mode that looks like a tuning problem.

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

## What is and is not verified

**Verified, and it caught a real error.** `test_inertial_wrench.cpp`, three
identities, no simulator:

- a uniform field applied as per-segment `f_ext` equals KDL's own gravity
  torque for that field, over four fields and four postures, to 1e-9;
- the `RNE(f_ext) - RNE(0)` subtraction removes the arm's own dynamics, checked
  with a non-zero joint velocity so there is something to remove;
- the three unit-axis solvers span any field, including an 8 mrad tilt, which
  is what §5's correction relies on.

The first of these failed on the first run, against the negative of the right
answer, which is how the sign in §4 was found. Had the implementation been
written first and the test after, or skipped, the rotational feedforward would
have pushed the arm the wrong way.

**Verified by construction.** The translation degeneracy is algebraic, not
approximate. With `omega = alpha = 0` and no tilt, the field piece is
`RNE(f_ext)-RNE(0)` for the uniform field `-a_O`, which the first identity
makes exactly `G(-a_O)`, and the tool piece expands to
`sum_axis a_O(axis) M J#(-e_axis)` plus the Jacobian-derivative bias. Summed,
that is term for term what `computeInertialTorque()` builds. The two laws
therefore agree on the unprojected, equally weighted model torque.

**Partly verified: the live Gazebo checks.** `run_six_dof_feedforward.sh` now
brings the six-axis model up, switches the arm to the Cartesian controller in
`six_dof`, moves to the SRDF `init` pose and runs the six cases of SS10.
Four of the six checks pass, including every tilt check: the tilt torque
tracks the measured tilt in all six cases, which is the piece SS5 exists for.
Measured peaks, in N*m, from
`experiment_results/stage4_checks/six-dof-feedforward-checks.csv`:

| case        | tool  | field | tilt | total | active | max tilt |
|-------------|-------|-------|------|-------|--------|----------|
| zero        |  9.94 |  1.49 | 1.25 |  9.64 |  5.2%  | 47.1 mrad |
| translation |  8.11 |  1.39 | 0.65 |  6.87 |  7.1%  | 36.9 mrad |
| roll        |  3.80 |  0.82 | 0.60 |  4.30 |  8.8%  | 31.4 mrad |
| pitch       |  6.26 |  1.45 | 0.82 |  7.20 |  6.1%  | 29.6 mrad |
| yaw         | 10.19 |  1.10 | 0.73 |  9.30 |  7.4%  | 33.1 mrad |
| mixed       | 15.20 |  2.41 | 1.00 | 13.69 |  6.7%  | 34.2 mrad |

Getting this far found four integration faults, three of them in the
controller rather than the harness:

- the mode fell back to the translation law whenever the angular acceleration
  topic was silent, which is exactly what a pure-translation run looks like,
  so `six_dof` never ran for the case its degeneracy is defined by;
- the whole compensation path gated on a non-zero *linear* acceleration, so a
  pure rotation - the case this stage exists for - produced nothing at all.
  The gate now asks whether any of the six is excited and either weight set is
  non-zero;
- with the base still, `q_ddot_ref` degenerates to `J#(-J_dot q_dot)`, a
  function of arm velocity alone, and the tool piece was applying it
  unconditionally: 7.5 N*m with the gantry commanded nothing. `legacy` is
  immune because its bias is split by each axis' share of `|a_O|^2` and so
  vanishes with it. The tool and field pieces are now gated on actual base
  motion; the tilt piece is not, because a base that only *leans* still needs
  the gravity correction;
- the harness drove the arm from its all-zeros spawn pose, which for a UR5e is
  fully extended and singular, and then hit an actionlib sim-time deadline
  race: `action_client.py:591` computes `timeout_time = get_rostime() +
  timeout` once, and under `use_sim_time` `get_rostime()` is 0 until the first
  `/clock`, so the deadline lands at t = 60 s while bringup is already at
  t = 230 s and `:626` fires immediately against a server that is running and
  publishing `/status` at 5 Hz. It now waits for the clock before building the
  client, as `gantry_disturbance.py` already did, and moves to `init` first.

**Not verified: the signs and degeneracies of SS10.** Two checks still fail -
`zero` reports 9.94 N*m of tool and 1.49 N*m of field torque where SS10 asks
for nothing. The gate is working; the premise is not. With no disturbance node
running there is no commanded acceleration and no published angular
acceleration, so the gate can only have opened on a non-zero measured angular
velocity: the base is not still. It sags and settles under the arm's own
weight, 29.6 to 47.1 mrad across the six cases, and the pose-derived rate
follows that. "The gantry was commanded nothing" is therefore not "the base is
not moving", and the SS10 `zero` case needs restating against what the base
actually does before it can judge anything.

**Blocker: the gimbal does not hold attitude, so the plant cannot yet judge
the law.** `active_pct` is 5.2 to 8.8 per cent - the IK comes back velocity
limited on roughly 92 per cent of cycles even at the `init` pose, so
`reference_unconstrained_` is false and the torques above are peaks over a
small minority of cycles. The chain is the 30 to 47 mrad sag above: the
world-frame PID chases the attitude error, commands too large a Cartesian
velocity, and the IK saturates. At 47 mrad the apparent lateral gravity is
`9.81 sin(0.047) = 0.46 m/s^2`, which is the same size as the 0.25 to
0.47 m/s^2 this configuration commands - the sag is as large as the
disturbance under study, not the 8 mrad SS5 was sized for. This is a stage 3
plant problem that stage 4 surfaced: stage 3 never ran the arm controller on
the six-axis model. Until the roll and pitch position loops hold attitude
under load, no stage 4 result on this plant is worth scoring.

**Not verified: the stage 1 regression.** `legacy` is unchanged by inspection -
in that mode `six_dof_ready` is false, so both the gate and the torque take
exactly the paths they did before, and `base_feedforward_mode` defaults to
`legacy` - but the paired baseline has not been re-run to confirm it.

**Known gap: the weighting is coarser than legacy's.** `legacy` weights each
base axis separately, with the closed-loop `[-2, -0.75, 1]`, and projects x
and y onto the disturbance direction. `six_dof` cannot: once the base rotates,
the tool and field pieces are not separable per base axis, so it applies the
mean of the translation weights to a translation-dominated cycle and the mean
of `inertia_rotation_gain` otherwise, and does not project. For a
pure-translation comparison to be like-for-like, set the three translation
weights equal and leave `inertia_project_translation` empty; otherwise the two
laws differ by the projection and the weight spread, not by the physics.
