## 5. Hardware

### Arm specification

> Closing document of phase 8 (§12, phase 0 document #1). Written on 2026-09-05.
>
> Every number here is a measurement or a derivation, not a target. The rule of
> §10 applies: *"today's measurements enter as a starting point, not as a target."*
> When the real arm is printed everything is measured again (phase 16) and a new
> column is added to this table; the numbers here are not deleted.
>
> All numbers come from simulation. Backlash, flex, friction and thermal drift
> are not modelled (§8), which is exactly everything in which a printed arm is
> weak. The precision and cycle rows will get worse on the real arm; the reach
> and payload rows will move less, because they are geometric or static.

| Criterion | Value | Where it comes from |
|---|---|---|
| Reach (shoulder → tool0) | 0.376 m | Derived, not chosen: task envelope → camera viewing distance → TCP point cloud → base placement → link lengths (`app/derive_design.py`) |
| Links | pedestal 0.150 · upper arm 0.153 · forearm 0.153 · wrist 0.070 m | Same derivation; `tests/test_design.py` checks that it does not drift |
| Axis count | 5 (J4 pitch + J5 roll) | A 6th axis is not a flange add-on but a wrist module swap (`config/arm_design.yaml`, `arm.wrist`) |
| Payload, tool mounted on the flange | 0.09 kg (screwdriver tip) | `config/tools/screwdriver_tip.yaml` |
| Payload, maximum extra load in the task envelope | 0.20 kg | J2 gravity torque measured over 131 real poses; at 0.20 kg it is 1.885 Nm against a driver ceiling of 2.0 Nm (margin 1.06x) |
| ~~Payload, maximum extra load in the theoretical worst pose~~ | ~~0.09 kg~~ | ~~1.996 Nm with the arm fully stretched out horizontally, margin 1.00x~~ This row was corrected on 2026-09-06, see below: that pose cannot be reached |
| Payload, with camera bracket, worst reachable pose | 2.252 Nm | Ceiling 2.0 Nm, margin 0.888, above the ceiling. Measured once the bracket (0.08 kg) entered the model; see the table below |
| Payload, motors placed by the own rule of §5 | 1.8409 Nm (only j3 moved back) · 1.2641 Nm (j3+j4+j5) | Margins 1.086 and 1.582. The 2.2534 Nm of today's model is the torque of the mounting that the "Mechanics" section below forbids (2026-09-07, see below) |
| Drive | 2.5 Nm / 6.0 rad/s (per joint) | NEMA17 + 8:1 belt assumption; `force_margin_ratio` 0.80 gives the 2.0 Nm the driver is allowed |
| ~~Drive, J2 measured lower bound~~ | ~~3.5 Nm~~ | ~~Below it J2 saturates and the arm cannot brake; torque stops being the binding constraint at 3.5 Nm~~ Measured again and refuted: 3.5 Nm is not a threshold, it is one point on a continuous curve (see below) |
| Drive, J2 measured dependence | Torque binds over the whole range | At 2.0 Nm the overshoot is 2.935 mm, at 3.5 Nm 0.411 mm, at 5.0 Nm 0.063 mm, at 7.5 Nm about 0. No knee, no floor (§3, re-measurement of 2026-09-06). How much torque to take is a budget decision and not a threshold: phases 12/13 |
| Drive, J2, a point usable as a lower bound | 0.411 mm overshoot at 3.5 Nm | 13.7% of the budget (3.0 mm). At today's 2.0 Nm the same sweep gives 2.935 mm (97.8%), and a separate 100 round measurement gave 3.571 mm, more than the whole budget. The number is not a recommendation, it shows the price of the choice |
| Drive, J2, measured ratio/cost curve | 12:1 → overshoot 0.505 mm, cycle +2.9% · 16:1 → 0.122 mm, +11% | Same motor, only the reduction changes. Up to 24:1 the scan error is 0: the feared speed cost did not arrive as a failure, it arrived as cycle time (ratio sweep of 2026-09-07, see below). At today's 8:1 the overshoot is 2.935 mm, 147% of the 2.0 mm damping budget |
| Precision, budget | 3.0 mm radial | 12 mm hole − about 6 mm pin (§3) |
| ~~Precision, measured total deviation~~ | ~~0.375 mm mean / 0.611 worst~~ | ~~100 rounds / 300 descents~~ Measured before the bolted-contact fix, changed by the row below |
| ~~→ arm component~~ | ~~0.359 / 0.598 mm~~ | ~~19.9% of the budget, the dominant component~~ "Dominant component" was refuted (§3) |
| ~~→ vision component~~ | ~~0.021 / 0.057 mm~~ | ~~1.9% of the budget~~ |
| Precision, measured total deviation | 0.0498 mm mean / 0.5722 worst | 100 rounds / 300 descents, zero failures; after the bolted-contact fix (§3, 2026-09-06) |
| → arm component | 0.0319 / 0.5553 mm | No longer dominant on average, but it still sets the worst case |
| → vision component | 0.0185 / 0.0493 mm | |
| Precision, budget use | mean 1.7%, worst 19.1% | Of the 3.0 mm budget; the mean improved 12 times, the worst case did not improve (§13 open question) |
| ~~Cycle time, per hole~~ | ~~6.81 s~~ | ~~3 targets + scan~~ |
| Cycle time, per hole | 6.69 s | 3 targets + scan; linear descent 3.0 s, lift 3.0 s. The guard accounts for 61 ms (9 per thousand) |
| Cycle time, per round | 23.2 s | Scan + 3 holes + return to start |
| Cartesian tracking limit | 0.05-0.06 m/s | Above it a straight line cannot be followed; the knee was measured (§3). This is the binding constraint of the cycle time |

#### J2 TORQUE MEASURED AGAIN WITH THE CAMERA BRACKET (2026-09-06, phase 10 step 1c)

Until 2026-09-06 the camera bracket was in no scene: it lived only in the
measurement twin, as a massless box. So the payload table of the specification
left out a mass the arm actually has to carry. The bracket is now a link of the
URDF (`camera_bracket`, bolted to tool0) and its mass of 0.08 kg is a pass-1
assumption (29×29×55 mm module plus printed bracket; it will be measured from
CAD in phase 12).

The measuring tool is `app/measure_torque.py`. The payload row of §5 had been
measured before, but the tool that measured it never entered the repository, so
there was nothing repeatable at hand to measure again. The tool sweeps the 273
real poses in the task envelope; the contribution of the bracket comes from
PyBullet's inverse dynamics and the contribution of the tool from an explicit
point mass term (the tool is deliberately not in the URDF). That term is not
made up, it is tested: the bracket's contribution is computed in two
independent ways and compared, and the difference is 1.96e-10 Nm.

| Bracket | Task envelope maximum | Reachable theoretical worst | Margin (ceiling 2.0 Nm) |
|---|---|---|---|
| 0.00 kg | 1.622 Nm | 1.959 Nm | 1.021 |
| 0.04 kg | 1.751 Nm | 2.096 Nm | 0.954 |
| 0.08 kg (today's assumption) | 1.879 Nm | 2.252 Nm | 0.888 |
| 0.12 kg | 2.007 Nm | 2.391 Nm | 0.836 |

Decision of 2026-09-06: `max_force_nm` was not changed (it stays at 2.5 Nm).
Motor and reduction choice belong to phases 12/13, and changing it today would
change the assumption and not the measurement. That the margin fell from 1.00x
to 0.888 is written here because it is the basis of the decision.

#### WHERE THE MOTOR SITS ENTERED THE MODEL: §5 WAS VIOLATING ITS OWN SPECIFICATION (2026-09-07, phase 12 step 0a)

All the torque numbers above turned out to be the torque of a mounting that the
"Mechanics" section below forbids. `config/arm_design.yaml` put every motor as
a point mass at the centre of its own joint, while §5 "Mechanics" requires:

> Motors as close to the base as possible, driven through belt reduction

Two sentences stood in the same document and one measured the other. The model
described a worse machine than the one we decided to build, and the difference
would have been paid for in phase 13 in motor money.

Lever times weight, with the masses of the settings file (arm stretched out
horizontally):

| Motor | Distance to J2 | Contribution to J2 |
|---|---|---|
| j3 (0.28 kg) | 0.153 m | 0.420 Nm |
| j4 (0.10 kg) | 0.306 m | 0.300 Nm |
| j5 (0.10 kg) | 0.306 m | 0.300 Nm |

j5 sits in the same place as j4, because the joint origin of j5 is zero relative
to link_4. The first calculation had put it at 0.376 m and assumed a
contribution of 0.369 Nm; it was corrected once the URDF was read.

Measured (`app/measure_torque.py --motor-placement`, 273 task poses, worst pose
grid 13, bracket 0.08 kg, tool 0.09 kg):

| Motor placement | Task envelope maximum | Worst reachable | Margin (ceiling 2.0 Nm) |
|---|---|---|---|
| identity, today's model | 1.8786 Nm | 2.2534 Nm | 0.888, above the ceiling |
| j3 → j2 | 1.5087 Nm | 1.8409 Nm | 1.086 |
| j3, j4 → j2 | 1.2571 Nm | 1.5525 Nm | 1.288 |
| j3, j4, j5 → j2 | 1.0056 Nm | 1.2641 Nm | 1.582 |

Moving only the J3 motor to the shoulder brings the margin under the ceiling
(0.888 → 1.086), and nothing has to be bought for it: the motor was being
bought anyway, it is only bolted somewhere else.

The numbers hold along two independent routes: the hand lever calculation says
1.833 / 1.533 / 1.232 Nm, PyBullet's inverse dynamics says 1.841 / 1.553 /
1.264, a difference under 0.03 Nm. (An exact match is not expected, because
when the placement changes the worst pose being searched for shifts too.)

The mass is moved, not destroyed. `tests/test_urdf.py` checks that the total
mass is conserved and that the motor of j3 leaves link_3 and is added to
link_2. The job of this test is to guard a boundary and not a calculation: the
placement has to change where the arm carries something, not what it carries. If
the total drifted, the torque would look improved, but the reason would be
bookkeeping and not mechanics.

It has a cost and the cost is written down in advance. Driving J3 by belt from
the J2 frame couples the two axes (parallelogram effect: when J2 turns, J3
turns too). Either it is cancelled mechanically with an idler pulley, or it is
absorbed in the joint mapping with a linear term. Because the term is linear,
the closed form IK is not affected (`kinematics/analytic.py`); its counterpart
is written into the MCU joint mapping of phase 14. Driving J4/J5 remotely means
running two belts past the elbow, which is why it has its own rows in the
table: J3 is the easy one.

No setting was changed today. `motor_placement` was left at identity and the
mechanism was added without changing any measurement: the identity placement
produces the old URDF exactly, so all numbers of §3 stay comparable. Which
placement to choose depends on packaging in CAD (phase 12 step 1); choosing
today would change the assumption and not the measurement (same reasoning as on
2026-09-06).

#### DRIVE IS NOW DERIVED, AND §5'S TORQUE TABLE WAS HIDING A COST (2026-09-07, phase 12 step 0b)

`max_force_nm` (2.5) and `max_velocity_rad_s` (6.0) were two independent
hand-written numbers. Both come from a single physical choice, motor and
reduction, and they move in opposite directions: getting more torque from the
same motor means losing speed at the same ratio. As separate numbers, a
mutually contradictory pair could be written and nothing would object.

The main issue is not the bookkeeping but the measurement itself. The torque
sweep of §5 (`app/measure_dynamic_torque.py`) varies only
`force_margin_ratio`, that is it asks "I raised the torque, what happened to
the overshoot". On a real machine torque is obtained in two ways:

| Route | Effect on speed | Cost |
|---|---|---|
| Bigger motor | none | money, mass, current, heat |
| More reduction | falls in the same proportion | zero money |

The table of §5 silently assumed the first. The cost of the second was never
measured, even though it had been measured that this cost can bind: at a speed
of 2.0 rad/s (0.6 rad/s effective with `speed_margin_ratio` 0.30) the arm could
not reach the scan poses within the 15 s timeout.

The drive is now derived from the motor and the per-joint reduction
(`kinematics/generate_urdf._drive_limits`):

```
force(j) = round(motor_torque_nm * reduction[j])
speed(j) = min(round(2*pi * motor_max_rev_s / reduction[j]),
               max_speed_limit_rad_s)
```

With the same NEMA17 assumption (0.314 Nm, 10 rev/s) the derived table is:

| Ratio | URDF effort | J2 ceiling (×0.80) | URDF velocity | Effective speed (×0.30) |
|---|---|---|---|---|
| 8:1 (today) | 2.50 Nm | 2.00 Nm | 6.00 rad/s | 1.80 rad/s |
| 10:1 | 3.10 | 2.48 | 6.00 | 1.80 |
| 12:1 | 3.80 | 3.04 | 5.20 | 1.56 |
| 16:1 | 5.00 | 4.00 | 3.90 | 1.17 |
| 20:1 | 6.30 | 5.04 | 3.10 | 0.93 |
| 24:1 | 7.50 | 6.00 | 2.60 | 0.78 |

Going up to 5 Nm is possible without a new motor. The sweep of §3 measured an
overshoot of 0.063 mm at the 5.0 Nm ceiling (2.935 mm at today's 2.0 Nm). The
cost is speed, and the known breaking point is 0.6 rad/s; 20:1 leaves us
0.93, a margin of 1.6 times. It is narrow but real, and it can be measured
without spending money. The job of step 0c is exactly to join the last two
columns of this table: for every ratio both the overshoot and the scan pose
timeout will be measured.

The mechanical limit is recorded: a single belt stage becomes difficult above
about 6:1 (on GT2, 20 → 120 teeth is already a pulley of 76 mm diameter). A
ratio like 16:1 needs two stages. A cheap planetary gearbox is not an option:
its backlash is 0.5-1.5° against the limit of 0.076° derived in §13.

The speed limit is an unmeasured margin and is marked as such. The ceiling
derived from the motor is 7.9 rad/s at 8:1, and the settings say 6.0, which is
76% of it. What the gap protects was never measured. It was not removed, for the
same reason as the `force_margin_ratio` decision of §14 (2026-09-06): spending
an unmeasured safety margin without measuring it means winning in simulation
and losing in reality. Step 0c will put a price on it. (Above 10:1 the limit is
already inactive, because then the motor itself is what binds.)

Today the URDF did not change. The derivation reproduces today's file exactly
(0.314 × 8 = 2.512, rounded to 2.5 Nm; 2π×10/8 = 7.9, clipped to 6.0) and the
20 round measurement of §3 stayed identical. Choosing the ratio is the job of
phase 13.

#### RATIO SWEEP: THE TABLE THAT BUYS THE MOTOR (2026-09-07, phase 12 step 0c)

The torque table of §5 from 2026-09-06 was run with `force_margin_ratio`, so it
priced torque as if it were independent of speed. This sweep varies the
reduction: the same motor, torque and speed changing together. The tool was
run with `--ratio`; the ratio goes through the URDF's own generator
(`kinematics/generate_urdf._drive_limits`), so there is no second drive model.

20 rounds / 60 descents, `force_margin_ratio` fixed at 0.80, a separate scene for each ratio:

| Ratio | J2 ceiling | URDF speed | Effective speed (×0.30) | J2 saturation | Overshoot mean | Overshoot deepest | Settled deepest | Round time | Scan error |
|---|---|---|---|---|---|---|---|---|---|
| 8:1 (today) | 2.00 Nm | 6.0 rad/s | 1.80 | 21.95% | 0.810 mm | 2.935 mm | −0.668 mm | 22.25 s | 0 |
| 10:1 | 2.48 | 6.0 | 1.80 | 12.38% | 0.367 | 1.415 | −0.346 | 22.16 s | 0 |
| 12:1 | 3.04 | 5.2 | 1.56 | 5.15% | 0.130 | 0.505 mm | −0.0002 | 22.89 s | 0 |
| 16:1 | 4.00 | 3.9 | 1.17 | 0.91% | 0.003 | 0.122 mm | −0.0002 | 24.75 s | 0 |
| 20:1 | 5.04 | 3.1 | 0.93 | 0.10% | 0.000 | 0.0002 | −0.0002 | 26.70 s | 0 |
| 24:1 | 6.00 | 2.6 | 0.78 | 0.00% | 0.000 | 0.0002 | −0.0002 | 28.53 s | 0 |

First result: the feared speed cost did not arrive as a failure. Up to 24:1
there is no scan error at any ratio and no round was cut short. The known
breaking point was 0.6 rad/s (effective speed); 24:1 leaves us 0.78, the row
closest to the limit, and even that one passes. So "getting torque through
reduction means losing speed" is true, but in this task speed is not the
binding constraint.

Second result: the cost shows up as cycle time. It goes from 22.25 to 28.53 s
(+28%) at the far end. The measurement has an internal check of its own: at 8:1
and 10:1 the speed limit (6.0 rad/s) is what binds, so the URDF speed is the
same, and the round time comes out the same too (22.25 / 22.16 s, a 0.4%
difference). So this column really measures speed and not torque.

Most of the time is anyway the job of the Cartesian tracking limit and not of
the motor (descent 0.021 m/s, §3); the increase comes from the free motions,
going to the scan poses and returning to start.

Third result: the options are now priced.

| Ratio | Overshoot | Against the damping budget (2.0 mm) | Cycle cost |
|---|---|---|---|
| 8:1 (today) | 2.935 mm | 147%, exceeds the budget | none |
| 12:1 | 0.505 mm | 25% | +2.9% |
| 16:1 | 0.122 mm | 6% | +11% |
| 20:1 | about 0 | about 0% | +20% |

12:1 is almost free and brings the damping inside the budget. 16:1 gives four
times more margin and costs 11%. None of them needs a new motor.

No decision was made and no setting was changed. Choosing the ratio is the job
of phase 13, and choosing today would change the assumption and not the
measurement. Also, this table measures a single dimension of the ratio; three
more things affect the choice and are not measured here:

1. Output resolution. A full motor step is 1.8° divided by the ratio at the
   output. At 8:1 that is 0.225°, which on a 0.376 m lever is 1.48 mm, half of
   the 3.0 mm budget. At 16:1 it is 0.74 mm. This is a second reason for a
   higher ratio that is independent of torque, and it was not measured.
2. Motor current and heat. Holding 2.25 Nm at 8:1 asks 0.281 Nm of the motor,
   60-70% of the NEMA17 holding torque, continuously. At 16:1 it is 30%. The
   thermal deformation risk of §13 feeds directly from here; it will be
   measured in phase 12 step 1.
3. Reflected inertia. The load inertia reaches the motor divided by the ratio
   squared; a high ratio makes dynamic control easier.

Mechanical limit: a single belt stage becomes difficult above about 6:1 (on
GT2, 20 → 120 teeth is already a pulley of 76 mm diameter). 12:1 and above need
two stages. A cheap planetary gearbox is not an option: its backlash is
0.5-1.5° against the limit of 0.076° derived in §13. The cost of packaging will
come out in the CAD of phase 12 step 1, and only then does the ratio choice
become final.

The 8:1 row is the check run and reproduces the 2026-09-06 table of §5 exactly
(saturation 21.9%, overshoot 2.935 mm, settled −0.668 mm). So the ratio axis
added to the tool did not disturb the old measurement.

#### THE TOOL'S DEFAULT GRID WAS NOT PRODUCING §5'S NUMBER (2026-09-07)

While the measurements above were being run, the baseline came out as 2.2432
Nm, but §5 says 2.252. A check run was made (the rule of §12): with the code
and the settings of `HEAD` it also gives 2.2432, so the deviation does not
come from the change of phase 12.

The reason: the worst pose is searched for with a grid sweep, and a sparse
grid misses the worst pose and reports a torque smaller than it is.

| `--worst-grid` | Worst reachable | Margin |
|---|---|---|
| 9 (old default) | 2.2432 Nm | 0.892 |
| 13 (new default) | 2.2534 Nm | 0.888 |
| 17 | 2.2512 Nm | 0.888 |
| 21 | 2.2522 Nm | 0.888 |

After 13 the number stays inside a band of 0.002 Nm. The default was raised to
13. This is not a quality improvement: it brings the tool back to the number
that the document says was produced by it. Someone running with the old default
would see 2.2432, look at §5 and say "something drifted", while the only thing
that had drifted was the resolution of the search. This is the third example of
the class of error that §5 had already recorded twice: the measuring tool is
itself part of the measurement.

#### THE "FULLY HORIZONTAL" POSE OF §5 TURNED OUT TO BE UNREACHABLE

The old row gave the theoretical worst case as 1.996 Nm with the arm fully
stretched out horizontally. Fully horizontal means `q3 = 0`, and the limit of
j3 starts at 0.5516 rad, so the arm cannot take that pose. The torque measured
in that pose is 2.022 Nm (so the old number was right), but the worst pose the
arm can go to is a separate question and is found by searching: 1.959 Nm
without the bracket, 2.252 Nm with it.

The tool does not sweep j1 and this is not an assumption: gravity is along the
z axis and the J2 axis turns together with j1, so the torque does not depend on
j1. It is verified by measurement: at three different j1 values the difference
is exactly 0.000 Nm.

The specification has no single target row, and this is deliberate. Setting a
target before a customer specification is written would amount to declaring
the measured number the target, which by definition always holds. The binding
targets are set in the first real job; this table is the starting point of
that bargaining.

Three numbers are already used as binding constraints:

1. Reach is an output, not an input. When the part got smaller the reach got
   smaller too (0.614 → 0.376 m). For a new part the arm is sized again;
   `app/derive_design.py --part` exists for exactly this.
2. The payload margin is 1.00x and this is narrow. The arm cannot carry
   anything but its own tool. If we move to a 6 axis wrist the J2 torque rises
   to 2.25 Nm and the margin falls below one; on that day the gravity balancer
   (below, "Mechanics") stops being a matter of bargaining.

   The cost of that margin was measured on 2026-09-06 and did not stay on
   paper. J2 is at its torque limit for 56% of the descent time; because the
   arm spends almost all of its torque holding its own weight, it cannot brake
   the descent and presses 2.5 mm into the plate, 83% of the 3.0 mm budget.
   Torque stops binding at 3.5 Nm (the overshoot saturates at 0.897 mm, more
   brings nothing). So the narrow margin of the specification does not only
   mean "cannot carry a load", it eats position accuracy directly. When motor
   and reduction are chosen in phases 12/13, this is the binding number.

   Today `force_margin_ratio` could have been raised from 0.80 to 1.00 to gain
   2.493 → 1.283 mm, and this was deliberately not done: that ratio exists so
   that the motor is not driven at its rated torque (a stepper motor close to
   rated torque skips steps), and what it protects was never measured.
   Spending an unmeasured safety margin for 1.2 mm means winning in simulation
   and losing on the real arm.
3. The drive does not limit cycle time, control does. The linear tracking
   limit is 0.05-0.06 m/s and the reason is not torque but the coordination
   between joints (§3). The same holds for the part of the damping that does
   not come from torque: even if J2 were given infinite torque, 0.897 mm
   remains, and this comes from the step response of PyBullet's
   POSITION_CONTROL, not from the physics of the arm. It was deliberately not
   chased: on the real arm that loop will be in the MCU and its dynamics will
   be entirely different, so chasing it today would mean writing a layer to be
   thrown away later. On the real arm the servo loop will be in the MCU and the
   joints can be driven with a single interpolator; the improvement comes from
   there, not from a stronger motor.

### Mechanics

- A ready made open source model, printed in PETG or ABS (not PLA, because motor heat deforms it)
- Every element in the load path is metal: shafts, bearings, belts
- Plastic is only the connecting bracket
- Motors as close to the base as possible, driven through belt reduction
- A gravity balancer on the J2 axis (counterweight or gas spring)

Printed reducers (cycloidal, harmonic) are not attempted: in plastic they develop backlash and wear out their teeth.

### Electronics specification

Parts are chosen in phase 13. The binding constraints:

- Absolute position feedback at the output of every joint
- A state broadcast of at least 100 Hz between the host computer and the control board
- Hardware emergency stop: it cuts motor power independently of software
- Motor and logic power lines are separate, with a common ground at a single point
- Moving cables have connectors and can be serviced
- I2C is not used over long distances (CAN or RS485)

To be delivered: a working board, the pinout, a protocol document.

### Control split

| Layer | Language | Job | Timing regime |
|---|---|---|---|
| MCU | C | Step generation, joint interpolation, encoder, limits, safety | Hard real time |
| Computer | Python | Kinematics, image processing, application, interface | Soft real time |

During a motion the computer is not inside the loop. The computer sends the target, the MCU executes the motion in its own deterministic loop, and reports when it is done. Industrial robots work the same way.

On the MCU, step generation is done with a timer + DMA and not with a software loop, because jitter shows up directly in precision.

---

