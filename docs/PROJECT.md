# Robot Arm Project: Handbook

> This file is the single reference point of the project. It lives in the repository as `docs/PROJECT.md`.
> When a decision changes, this file is updated first and the code is written after.
> Someone taking over the project, or the same person six months from now, should be able to read this file
> from start to finish and begin working.

| | |
|---|---|
| Start | 2026-08-17 (first entry of the decision log) |
| Run by | One person; the schedule and roles are set accordingly (§10, §11) |
| Time left | 6-9 months; more than half of it is an unmeasured hardware estimate (§10) |
| Repository | https://github.com/nibbl4/robot-arm |
| Last updated | 2026-09-05 |

---

## 1. Why we are doing this project

The goal is not to build a robot arm. The arm is a tool.

The real goal: develop a capability that replaces expensive mechanical hardware in industry (fixtures, positioning systems, a precise arm, a separate measuring station) with software, and turn it into a software core that can be sold again and again.

The sentence we would tell a customer:

> "We do the same job with cheaper hardware, and software closes the gap."

Concrete counterparts of this thesis:

| Classical solution | Our solution |
|---|---|
| A custom fixture for every part | Position detection with a camera |
| Force-torque sensor | Motor current + a spring loaded tip |
| Expensive, high precision arm | Cheap arm + visual feedback |
| Separate measuring station | Inspection inside the cell |
| Calling the integrator when the product changes | The foreman teaches it in 10 minutes |

This project is the proof of that thesis.

### Three things the project should leave behind

1. Competence: having built a real robotic system end to end, covering kinematics, calibration, image processing, real time embedded work and integration. In this project all of it accumulates in one person (§11).
2. A reusable software core: independent of the hardware and adaptable to a new job through a settings file.
3. Proof: a working cell, measured numbers, a video. Something to show to a customer, a grant body or an investor.

---

## 2. What we are building: the finished product definition

A plate with holes in it is put on the table loosely, by hand. Crooked, shifted, in a different place every time.

The system does the following:

1. Finds the position and angle of the plate with the camera
2. Detects the holes on it
3. Classifies every hole: empty / filled / faulty
4. Puts the empty holes in order
5. The arm goes above each hole in turn, descends, makes contact and lifts
6. At every descent it measures the deviation from the centre and records it
7. Shows on screen: the number of holes found, processed, skipped and why, the mean deviation, the cycle time
8. The operator can teach a new plate type within 10 minutes (half done: the tool exists, `app/teach.py`, but it is a command line with 12 flags; doing it from the screen is phase 17)

No screw is actually driven. Everything other than driving is real.

### Why we do not drive screws

What we sell is not driving. The screwdriver, torque control and screw feeder are solved problems that can be bought. The part nobody has solved is finding the hole on a part that sits with no fixture, differently every time, and going onto it without error. Our demo shows that. Also, because nothing is driven, the demo can be repeated endlessly: no consumables, no part is spoiled, it runs eight hours at a trade fair.

### Scope

In scope: a 5 axis arm with a 3D printed body. Part and hole detection by image processing, calibration, motion control, the operator interface, the simulation environment.

Out of scope: real screw driving and torque control, screw feeding, glue application, CE certification, series production.

Left to later phases: the screwdriver tip, adding a wrist axis, different end effectors, transfer to a real customer cell.

> Scope rule: nothing outside this list is done. "Let's add this too" is what kills projects of this kind. A new idea is written into the idea book in section 14 and is not taken into the current phase.

---

## 3. Success criteria

### Primary criterion

Deviation from the hole centre when the tip comes down: the mean and the worst value over 100 trials, in millimetres, with measured data.

We produce this number by measuring, not by eye with a "looks like it held". The sentence "it works perfectly in simulation" tells nobody anything; "0.6 mm mean and 1.4 mm worst over 100 trials" tells everything.

#### Measured: detection error (simulation)

The final criterion is the deviation when the tip comes down, and it comes from two components: detection error and arm accuracy. Today only the first is measured; the second will be added in phase 16 when the real arm exists. Error budget: a 12 mm hole and a ~6 mm pin leave 3.0 mm of radial clearance in total, and this clearance is shared between the two components.

| Date | Condition | Mean | Median | Worst | Missed | Misclassified |
|---|---|---|---|---|---|---|
| 2026-08-22 | Camera on the tip, 3 scan poses, 100 rounds / 600 holes | 0.082 mm | 0.069 mm | 0.393 mm | 0 | 0 |
| 2026-08-22 | Same run, hole position fitted to the model | 0.039 mm | — | 0.121 mm | 0 | 0 |
| 2026-09-05 | Camera moved to the side of the flange, 100 rounds / 600 holes | 0.080 mm | 0.069 mm | 0.384 mm | 0 | 0 |
| 2026-09-05 | Same run, hole position fitted to the model | 0.038 mm | — | 0.108 mm | 0 | 0 |
| 2026-09-05 | Small machine (our own arm + 0.50 scale plate), 100 rounds / 600 holes | 0.047 mm | 0.042 mm | 0.210 mm | 0 | 0 |
| 2026-09-05 | Same run, hole position fitted to the model | 0.020 mm | — | 0.054 mm | 0 | 0 |

The last two rows are the test of a prediction, not a new measurement. When moving to the small machine, `config/cell.yaml` stated that the scale improves from 0.78 to 0.54 mm/pixel (1.4 times) because the same hole pattern is viewed from closer, and that "the detection error is expected to drop by a similar ratio and will be tested in §3; if it does not, then the scale is not the only thing that changed and something else has shifted." Measured: the error dropped 1.7 times (mean) and 1.8 times (worst). The prediction held, so what changed really was only the scale.

The second row of each pair is the gain of model matching: the hole position is derived not from the noise of a single detection but from the part pose solved from all holes by least squares. Random error falls by about √n (6 holes → 2.4 times; measured 2.1 times on the mean, 3.2 times on the worst).

#### Measured: deviation when the tip comes down (the primary criterion)

The arm now actually goes to the targets (`app/scenario.py`). The primary criterion of §3 was measured end to end for the first time: 100 rounds, 300 descents, zero failures.

| Date | Measure | Mean | Median | Worst |
|---|---|---|---|---|
| 2026-08-23 | Total deviation (tip ↔ true hole) | 0.059 mm | 0.058 mm | 0.163 mm |
| 2026-08-23 | → target component (image) | 0.034 mm | — | 0.102 mm |
| 2026-08-23 | → arm component (kinematics + control) | 0.073 mm | — | 0.093 mm |
| 2026-09-05 | Total deviation, small machine (100 rounds / 300 descents, 0 failed) | 0.375 mm | 0.364 mm | 0.611 mm |
| 2026-09-05 | → target component (image) | 0.021 mm | — | 0.057 mm |
| 2026-09-05 | → arm component (kinematics + control) | 0.359 mm | — | 0.598 mm |

The weight of the components reversed. On 2026-08-23 the two components were of the same order; on the small machine the image improved 1.6 times (0.034 → 0.021 mm) while the arm got 4.9 times worse (0.073 → 0.359 mm), and the arm now dominates the deviation. The cause is size: the same cartesian motion needs a larger joint angle on the small arm, so the servo tracking error (how far a joint lags behind its commanded angle) is magnified more when it reaches the TCP (the tool centre point, the working point at the tip). Use of the budget (3.0 mm) rose from 5.4% to 20.4%. That is still comfortable, but improvement effort should now go to the arm, not to the image.

The split into components is necessary: it is the only way to know where to look when the deviation grows. It is not odd that the total comes out smaller than the components: the two errors point in different directions and partly cancel.

Use of the error budget: a 12 mm hole and a ~6 mm pin leave 3.0 mm of radial clearance. In the worst case 20.4% of it is used (small machine; it was 5.4% on the old arm).

> Warning: these numbers come from simulation. Backlash (play inside gears and joints), flexing, friction and thermal drift are not modelled (§8), which is exactly everything a printed arm is weak in. The arm component will grow on real hardware; the 95% share in the budget stands for exactly that. The value here is not an upper bound, it is a lower bound.

#### Measured: identity and target accuracy

The real gain is not in the deviation but in identity. In the same run:

| Criterion | Value |
|---|---|
| Identity assignment accuracy | 100% (600/600) |
| Invalid fit / ambiguity | 0 / 0 |
| Missing holes and false detections | 0 / 0 |
| Targets produced | 300 (100 rounds × 3) |
| Target error (going to a pin hole or a filled hole) | 0 |

That there are 3 targets and not 6 is correct: of the 6 holes one is a pin hole (not a target) and two are filled. The detector cannot make this distinction, since a pin hole and a screw hole look the same optically; the part recipe makes it.

`fit_pose()` takes 0.72 ms, too small to measure next to the detector's 5.96 ms.

Run it with `python app/measure_detection.py`. In every round the plate is put at a random pose drawn from the range in the settings file (no fixture). The scale is 0.78-1.01 mm/pixel, so the deviation is at sub pixel accuracy.

~~In the same run the plate's own position deviation comes out at 3.0 mm. This is not an error but an expected bias: because the plate is 6 mm thick, under an oblique view its side wall also enters the silhouette and the contour shifts outwards.~~

Correction (2026-08-22, measured): the explanation above was wrong. All of that 3.0 mm came from the z axis and was a comparison error: the detector reports the plate pose on the top surface, where the hole mouths are, while the true value is the centre of the part, exactly half a thickness (3.0 mm) away. The measurement took a 3D distance and mistook this difference for deviation.

Split into components (15 placements):

| Component | Value |
|---|---|
| 3D distance | 3.000 mm |
| → vertical (z) component | 3.000 mm, half a thickness, not a measurement error |
| → horizontal (x-y) component | 0.008 mm |
| Plate angle error | 0.005° mean, 0.058° worst |

So the contour bias is negligible. The measurement code now reports the horizontal component (`app/measure_detection.py`): 0.011 mm over 100 rounds.

There is a consequence: hole positions derived from the contour were measured too, and came out at 0.009 mm mean / 0.165 mm worst, better than direct detection (0.078 / 0.297). So the measurement basis of the decision "hole positions are not derived from the contour" is invalid; the decision was updated in §14 with its new reasoning.

#### Measured: FK/IK back calculation error (§8 step 2)

The "arm component" number above does not answer the question of how good the solver itself is: it is measured only in a small region of the cell, at moments when the arm is already close to the target. §8 step 2 asks this separately and `app/measure_kinematics.py` measures it: a random posture within the joint limits is generated, the TCP pose of that posture is computed by forward kinematics (so it is certain that the target is reachable), inverse kinematics solves that pose, and the solution is computed back and compared with the target.

The result is not a single number; it depends on where the solver starts from:

| Date | Solver | Seeding | Unsolved | Position mean | Position worst | Posture jump |
|---|---|---|---|---|---|---|
| 2026-09-04 | PyBullet (numerical, 7 axes) | far | 47.5% | 0.173 mm | 1.280 mm | 3.01 rad |
| 2026-09-04 | PyBullet (numerical, 7 axes) | near | 9.0% | 0.189 mm | 0.982 mm | 0.034 rad |
| 2026-09-05 | Closed form (our own arm, 5 axes) | far | 0.0% | 1e-5 mm | 7e-5 mm | 0 rad |
| 2026-09-05 | Closed form (our own arm, 5 axes) | near | 0.0% | 1e-5 mm | 7e-5 mm | 0 rad |

1000 rounds, seed 20260904. The last two rows were repeated with 4 separate seeds (8000 targets) and gave the same output in all. Seeding with the target posture itself is not measured: that would be telling the solver the answer.

Of the three findings of 2026-09-04, two were refuted and one was fixed:

1. ~~Half of the poses known to be reachable cannot be solved.~~ Refuted. This was not a fault of the arm but of the numerical solver. In closed form there is no state of "the solver gave up": either a solution exists or the target really is unreachable. 8000 of 8000 targets were solved.
2. ~~The seed decides success more than it decides the error.~~ Refuted. In closed form the seed has no effect on whether a solution exists. The posture jump also comes out zero, that is even a cold seed finds the very posture that produced the target. The reason was derived, not measured: the limit range of j3, `[0.5516, 2.7887]`, is entirely positive, so the elbow down branch never falls inside the limits and the posture stays unique once the pose is given. If a 6th axis is added this finding becomes invalid and the choice of posture becomes an explicit decision.
3. The tip offset silently enlarges the error. This was valid and was fixed (2026-09-05, phase 8). The driver's IK acceptance check now looks at the TCP, not at the flange. In the old form, with the flange off by 0.83 mm / 7.50 mrad, the tip error was measured at 1.28 mm and the structural ceiling was `1 mm + 0.06 m × 0.020 rad = 2.2 mm`, which is 73% of the budget.

These numbers are the solver's own consistency, not the accuracy of the arm. Coming out at 7e-5 mm in closed form does not mean "our arm is micron accurate"; it only means "FK and IK use the same geometry". The real accuracy of the arm is measured together with the controller (the tip deviation table above: 0.351 mm arm component) and will be measured again with calibrated link lengths on real hardware in phase 7 (§9).

#### Measured: following the linear path, the new limit of the small arm

The descent to and the rise from a hole have to be a straight line (§14, 2026-08-23). How well the arm can follow this line was measured for the first time on 2026-09-05, and it showed that a new limit appears when moving to the small arm.

0.094 m vertical descent, way point step 2 mm, off line deviation (perpendicular distance from the path axis):

| Path speed (m/s) | 0.020 | 0.030 | 0.040 | 0.050 | 0.060 | 0.070 | 0.0875 |
|---|---|---|---|---|---|---|---|
| Deviation (mm) | 1.55 | 1.55 | 1.59 | 1.58 | 3.14 | 7.81 | 15.93 |

The last column is the speed given by the old setting (`linear_speed_m_s: 0.25`, inherited from the KUKA iiwa). The knee is between 0.05 and 0.06 m/s.

The cause of the knee is not torque or controller gain, and this was eliminated by measurement: raising the force margin from 80% to 100% moved the deviation from 15.94 to 15.96 mm (that is, not at all); raising the gain from 1.0 to 2.0/4.0 did not lower the deviation and broke arrival. The remaining explanation is coordination between joints: in a vertical descent j4 has to close at the same rate as j2 opens, and with independent PD controllers (each joint corrected on its own, with no knowledge of the others) j4 lags and the tip slides inwards in the radial direction. The slide measured at 0.0875 m/s is 14.2 mm and entirely radial.

The inner edge of the working envelope is badly conditioned. The whole hole envelope (x 0.117..0.247 m) was swept; path lag:

| x (from the base axis) | 0.117 | 0.143 | 0.169 | 0.195 | 0.221 | 0.247 |
|---|---|---|---|---|---|---|
| Lag (mm) | 11.4 | 2.5 | 2.0 | 2.0 | 2.7 | 4.0 |

As the tip comes closer to above the base axis, the joint motion needed for one mm of vertical descent grows. This is not a fault but how the arm is: the only touch that failed in the 20 round scenario run happened exactly there (x = 0.114). The speed was therefore chosen for the worst point of the envelope (0.06 m/s), not for its average.

Side finding: the arrival criterion must not depend on speed. With `position_tolerance_m` at 3 mm the measured arrival deviation was 0.3 mm, but not thanks to the tolerance: the arm happened to dive onto the target and settle there. When slowed down the arm creeps in, the speed drops below the rest threshold while 1.8 mm away, and it says "arrived". With the tolerance pulled to 1.5 mm, arrival came down to 0.23-0.62 mm everywhere. If the criterion is left loose, chance decides the result.

#### Measured: collision clearances, task path and joint envelope (phase 10)

The tool is `app/measure_collision.py`. Clearances are measured not in the production scene but in a separate DIRECT twin (a PyBullet instance without a window) built from the same settings; in every sample where the twin diverges the flange pose is compared and checked (limit 1e-9 m). The production scene is not moved: a measuring tool does not change what it measures.

Task path: 100 rounds, 552,738 samples (every sim step), 0 failed rounds.

| Pair | Tightest clearance |
|---|---|
| tool ↔ part | −3.124 mm (contact: the task itself, see below) |
| tool ↔ table | +2.876 mm |
| link_1 ↔ part | +22.124 mm (the tightest in the real sense) |
| link_1 ↔ link_5 | +25.0 mm (the tightest self collision clearance) |
| link_1 ↔ link_4 | +25.806 mm |
| link_1 ↔ link_3 | +26.714 mm |
| link_5 ↔ bracket | +27.5 mm |
| bracket ↔ part | +30.802 mm |
| bracket ↔ table | +30.9 mm |

The task path does not collide. The +27.5 mm clearance of the camera bracket had been measured in only four postures in phase 8; it is now verified along the whole trajectory.

The one negative number is the task itself. `descent_depth_m: 0.0`, so the commanded path never goes below the plate surface; the tip touches the surface (§2: no screw is driven). The measured −3.124 mm is therefore not a collision but the press depth, and all of it is the arm overshooting its command. It is twice the arrival tolerance (`position_tolerance_m`, 1.5 mm).

This number was not visible until now, for two separate reasons:

1. The `tool0` link has no collision body, and the `collision:` section of the screwdriver tip (config/tools/screwdriver_tip.yaml) had never been read. The tip passed freely through the plate and no contact was visible anywhere.
2. The primary criterion is only horizontal: `_horizontal_distance_m` in `skills/motion.py` measures x-y. The reasoning was that the z of the target is a known quantity; but the error of the z the arm arrives at is a separate matter, and it is what determines the contact force. The vertical component (3.1 mm) is 6 times the horizontal arm component (0.488 mm worst).

Giving the tip a physical body in the production scene was deliberately not done: it would have changed all the §3 numbers in this section, and contact is the wanted behaviour anyway. The press depth is instead measured and kept as a budget in the phase 10 guard.

#### Measured: the plate placement envelope is exactly at the limit of the design rule

In the 100 round collision measurement the tightest real pair was `link_1 <-> part` (+22.124 mm), that is the plate comes close to the pedestal column. That number is a coincidence: it is the worst of the random placements drawn in those rounds. The guarantee of the envelope is a separate question and is computed independently of the draw.

| Measure | Value |
|---|---|
| Guaranteed worst clearance of the envelope | 20.168 mm |
| Margin the design asks for (`body_plate_clearance_m`) | 20.000 mm |
| Margin left | 0.168 mm (0.8% of what was asked) |

The worst placement: x = 0.152 (the edge of the envelope nearest the base), yaw = +0.5 rad (the end of the feed direction range), that is a corner of the envelope.

The placement satisfies its own rule but sits exactly at the limit. The four numbers that set the constraint were in three separate files and none of them checked another: the plate body size, the x/y range of the envelope, the yaw range of the feed direction (all in `config/parts/*.yaml`), and the pedestal radius + requested margin (`config/arm_design.yaml`).

When any of them moves, the plate enters the pedestal column and nothing blows up: in simulation the plate passes through the column (there is no collision check), and in a real cell the operator physically cannot put the plate there and the system cannot say why.

`tests/test_cell_layout.py` binds all four together. The test itself was also tested: all seven separate mutations are caught: plate 120×80 → 130×90, envelope x_min 0.152 → 0.147, yaw ±0.5 → ±0.7 rad, pedestal 60 → 62 mm, robot base z 0.30 → 0.31, table 300 → 320 mm (without updating the surface), table 600×500 → 300×200 mm. A test that passes does not prove that it protects what it claims to protect; that is why this was measured separately.

The same test also binds the height triple. `work_surface_height_m`, the top surface of the table box and the z of `robot_base_in_world` have to be the same number; `tests/test_detector.py` bound the first two and the third was free. If they diverge the robot is mounted inside the table or in the air, and all the deviation measurements of §3 shift silently.

The table (600×500 mm) is generous. The widest spread of the plate is x ≤ 0.284, y ≤ 0.117 m; the table is more than enough. If derived it would shrink, it would not loosen any constraint, so the derivation was postponed and the constraint that can break was bound instead.

#### Measured: vertical deviation, the tip pressing into the plate (2026-09-06)

Since the primary criterion of §3 was set up it has been horizontal only (`skills/motion.py`, `_horizontal_distance_m`). The reasoning was that the z of the target is a known quantity, not a measured one; but that reasoning is for the z of the target, not for the error of the z the arm arrives at. The two are separate and the second had never been measured. Since the collision body of the tool was in no scene, the tip also passed freely through the plate.

Once measured (`descent_depth_m: 0.0`, so the commanded path never goes below the plate surface, and every number found is the arm overshooting its command):

| Measure | Value |
|---|---|
| Settled vertical deviation (100 descents) | −0.113 mm mean / −0.211 mm deepest |
| Transient overshoot (552,738 samples) | 1.010 mm mean / 3.124 mm deepest |
| Coming back out (diving and recovering) | 0.893 mm mean / 2.067 mm largest |

So the arm dives to the bottom and comes back; the overshoot is 15 times the settled error. Compared with the horizontal arm component (0.488 mm worst) the overshoot is 6 times. In a real cell it corresponds to the tip pressing 2-3 mm into the plate by force: a printed arm bends, the plate slides or the motor stalls.

Two independent measurement paths confirm each other: `app/scenario.py` (commanded target ↔ reached TCP) gives −0.113/−0.211 mm, and `app/measure_collision.py` (tool body ↔ plate box) gives 0.117/0.231 mm.

#### Measured: the cause of the overshoot, J2 runs out of torque

> This section was measured before the bolted contact fix. The sweep was run again on 2026-09-06 with `app/measure_dynamic_torque.py`; the main finding (J2 saturates, torque is binding) stands, but the following three results were refuted: the "knee" at 3.5 Nm, the "irreducible floor" of 0.897 mm and J3 at 74%. It was not deleted because it is a record; the new one is below, under the heading "J2 torque swept again after the fix".

The cause was not assumed; it was eliminated by one variable sweeps (5 rounds / 15 descents):

| What was changed | Overshoot mean | Result |
|---|---|---|
| step length 1 / 2 / 5 mm | 0.941 / 1.010 / 0.792 | arc sagitta eliminated |
| descent speed ×0.5 / ×1 / ×2 | 0.283 / 1.010 / 1.279 | scales with speed |
| position gain 0.3 / 1.0 / 2.0 | 0.322 / 1.010 / (arm oscillates) | scales with gain |
| torque margin 0.40 / 0.80 / 1.00 | 25.703 / 1.010 / 0.570 | strongest effect, but 0.40 is not a measurement, it is the arm collapsing (below) |

Torque was deliberately tested again: `config/robot.yaml` had eliminated it by measurement ("2.5 / 5 / 10 / 30 Nm all four exactly the same"), but that measurement was for the settled error. For the overshoot the opposite came out. An inherited elimination does not count as an elimination.

The correlation was turned into a mechanism: J2 saturates. Along the descent the joint torques were measured relative to their limits:

| `force_margin_ratio` | J2 limit | Samples J2 spent saturated | Overshoot |
|---|---|---|---|
| 0.80 (today) | 2.0 Nm | 384 / 687 (56%) | 2.493 mm |
| 1.00 | 2.5 Nm | 172 (25%) | 1.283 mm |
| 1.40 | 3.5 Nm | 31 (5%) | 0.897 mm |
| 2.00 | 5.0 Nm | 0 | 0.897 mm |
| 3.00 | 7.5 Nm | 0 | 0.897 mm |

No other joint saturates (J3 at most 74%, J4 7%, J1 and J5 zero). ~~J3 74%~~: it came out at 0.5% in the new measurement.

Two conclusions at once, both of them later refuted:

1. ~~1.596 mm of the overshoot (64%) is due to torque, and it stops being torque bound at about 3.5 Nm, 1.75 times today's allowance.~~ Torque does not stop being binding anywhere; the curve is continuous, there is no knee.
2. ~~The remaining 0.897 mm is not torque: it persists even at infinite torque. Its source is servo/step dynamics and it is a separate job.~~ There is no such floor: at 7.5 Nm the overshoot is 0.0002 mm. That remainder was the bolted contact itself.

This is not a control tuning problem; it is the specification of §5 showing up in behaviour. §5 had recorded the J2 margin with the tool as 1.00x; that turned out to be more than narrow on paper: since the arm spends almost all of its torque holding its own weight, it cannot brake the descent. The cost is 2.5 mm at the contact point, which is 83% of the 3.0 mm error budget.

#### Two fixes tried that did not work (both rejected by measurement)

The plan of phase 10 foresaw a slowing profile. Both were measured and did not hold; the code was not left in the repository.

1. A trapezoid profile on way point timing. In the last N mm of the path the time→distance mapping was turned into a ramp: `slowing 0 / 5 / 10 / 20 mm -> overshoot 2.298 / 2.351 / 2.358 / 2.358 mm`. No effect at all. The reason was measured: at every way point `_send_motor_target` gives the servo `maxVelocity = max_speed x speed_scale`, so the servo attacks every 2 mm step at full speed; when the way point is given does not change this. The arm is always one way point behind (measured: 1.920 mm, about one step).
2. A ramp on the servo's speed limit. Towards the end of the path `maxVelocity` was reduced: `5 mm -> no descent completed · 10 mm -> overshoot 7.057 mm, 6 of 15 descents · 20 mm -> 3 of 15 descents`. Worse. A slowing arm satisfies the rest threshold before the position threshold, and the move ends without reaching the target; this is the error already recorded in `config/robot.yaml`.

Lesson: "slow it down" is not a solution in this architecture. If the arm cannot brake, the cause is not the speed of the command but the lack of torque to brake with.

#### Measured: half of the deviation turned out to be a modelling error (2026-09-06)

In phase 10 step 1c, when the camera bracket entered the URDF with its mass, the task broke: 6 of 9 descents failed, and at 0.10 kg none could be completed. The first explanation was insufficient torque and it was plausible, since the margin in §5 was already 1.00x. It was wrong.

The cause was searched for with one variable control runs:

| Run | Result |
|---|---|
| Bracket not in the scene | 9/9 descents complete |
| Bracket present, mass 0 | 9/9 complete; the numbers are bit for bit identical to the run without the bracket |
| Bracket 0.08 kg | 3/9 |
| + drive 2.5 → 3.5 Nm | 3/9 (pressing improves, descents do not) |
| + speed 3 times slower | does not rescue it, the cycle doubles |
| + gain 2x / 4x | does not rescue it (4x is worse) |
| + timeout 15 → 60 s | stays at the same 9.674 mm |

In the failing move no joint saturated (highest 52.5%). j4 sits in a stable equilibrium 71.87 mrad behind the target, and the 0.049 Nm it applies equals the gravity load the bracket puts on j4 (0.055 Nm).

What told the cases apart was the table. Same target, same gain, same URDF:

    raw PyBullet, table not in the scene      ->  0.000 mm
    table in the scene, no filter             ->  9.674 mm  (j4 71.87 mrad behind)
    link_1 <-> table collision filtered       ->  0.000 mm

PyBullet puts a 1 mm margin on URDF cylinders (this had already been measured in step 0), and the pedestal column is a cylinder. So the robot stood permanently 1 mm sunk into the table it is bolted to. The force of the contact looks like zero and `getContactPoints` shows it as harmless; but a permanent contact constraint is solved in the same solver as the motor constraints and enlarges the solver's residual. That residual scales with the load on the flange, which is why it exceeded the arrival tolerance once the bracket was added.

The fact had been seen but not connected: the list of structural pairs the twin measured in step 0 already contained `link_1 <-> table` ("never separates in any posture").

The fix is physical, not a threshold setting: a bolted joint is not a contact pair (`sim/pybullet_driver.py`, `_filter_bolted_contacts`). The links to filter are not written by hand: in the home posture the ones touching the mounting box are scanned for and written to the log.

##### The primary criterion of §3: 100 rounds / 300 descents, after the fix

| Measure | Old (100 rounds, no bracket) | New (100 rounds, with bracket + fix) |
|---|---|---|
| Total deviation when the tip comes down | 0.375 / 0.611 mm | 0.0498 / 0.5722 mm |
| → image component | 0.021 / 0.057 | 0.0185 / 0.0493 |
| → arm component | 0.359 / 0.598 | 0.0319 / 0.5553 |
| ~~Vertical deepest press~~ | ~~3.124 mm~~ | ~~0.810 mm~~ This row is wrong: it compares a mean with a deepest value; see the correction below |
| Cycle time | 6.81 s/hole | 6.69 s/hole |
| Failed descent / wrong hole | 0 / 0 | 0 / 0 |

Budget use (3.0 mm): on the mean 20.4% → 1.7%, on the worst 20.4% → 19.1%.

The conclusion "the arm dominates the deviation" was refuted. On the mean the arm component fell from 0.359 to 0.032 mm and came to the same order as the image component (0.019 mm). So the priority "improvement effort should go to the arm, not to the eye" was the work of this artefact. The worst case did not improve (0.598 → 0.555 mm): what makes the tail is not the bolted contact but something else, and that has not been found yet. The 17 times gap between the mean and the worst is a new question.

A lesson that generalises: a contact that simulation shows as harmless may not be harmless. Even a constraint with zero force enlarges the solver's residual, and that residual scales with load, so the fault looks like the fault of something else the day the load changes.

#### Measured: J2 torque swept again after the fix (2026-09-06)

The torque sweep above (`force_margin_ratio` 0.40..3.00) was run before the bolted contact fix and its result had been written into §5 as a binding specification line: "measured lower bound for J2 is 3.5 Nm". That line will choose the motor in phases 12/13. Since the fix directly affects the overshoot, the sweep became invalid and was run again.

The tool that ran the sweep had not entered the repository, a repeat of the fault §5 itself recorded ("the tool that measured had not entered the repository and there was nothing repeatable at hand to measure again"). So the tool was written first: `app/measure_dynamic_torque.py`. The posture and the applied motor torque are read from the production client without stepping (`getJointStates` does not advance the simulation); the ceiling is derived not from a private field of the driver but from the joint `effort` value of the URDF, and the correctness of the derivation is checked throughout the run: if the applied torque exceeds the ceiling the measurement stops.

20 rounds / 60 descents, a separate scene for each margin:

| `force_margin_ratio` | J2 ceiling | J2 saturation share | Overshoot mean | Overshoot deepest | Settled deepest | Descents |
|---|---|---|---|---|---|---|
| 0.40 | 1.0 Nm | 100% | — | — | — | 0 |
| 0.80 (today) | 2.0 Nm | 21.9% | 0.810 mm | 2.935 mm | −0.668 mm | 60 |
| 1.00 | 2.5 Nm | 12.1% | 0.356 mm | 1.380 mm | −0.374 mm | 60 |
| 1.40 | 3.5 Nm | 4.8% | 0.082 mm | 0.411 mm | −0.0001 mm | 60 |
| 2.00 | 5.0 Nm | 1.5% | 0.006 mm | 0.063 mm | −0.0002 mm | 60 |
| 3.00 | 7.5 Nm | 0.2% | 0.000 mm | 0.0002 mm | −0.0002 mm | 60 |

The correlation stands, and the mechanism was not the work of the fix. As the torque ceiling rises, both saturation and overshoot fall in one direction. So the explanation "J2 saturates, the arm cannot brake" holds independently of the bolted contact artefact.

But three conclusions were refuted:

1. ~~"Torque stops being binding at about 3.5 Nm."~~ It does not. At 3.5 Nm J2 is still saturated for 4.8% of the descent and the overshoot is 0.411 mm. Going to 5.0 Nm lowers the overshoot a further 6.6 times (0.411 → 0.063). There is no knee; the curve is continuous. Consequence: how much torque to get is not a threshold question but a budget question, and §5 was rewritten accordingly.
2. ~~"The remaining 0.897 mm is not torque: it persists even at infinite torque. Its source is servo/step dynamics and it is a separate job."~~ There is no such floor. At 7.5 Nm the overshoot falls to 0.0002 mm. That "irreducible remainder" of 0.897 mm was the bolted contact itself, so there is nothing to write into §10 as a separate work item.
3. ~~"J3 saturates at most 74%."~~ Measured today: 0.5%. The only saturating joint is J2, and this is rewritten in every run, not assumed (at 0.80: j1 0.1% · j2 21.9% · j3 0.5% · j4 0% · j5 0%).

`margin = 0.40` is not a measurement, it is a collapse. With a 1.0 Nm ceiling the arm cannot hold its own weight (gravity torque 1.9-2.3 Nm, the load table above): it cannot go to the scan pose, no target is produced, no descent happens. Because the collapsed arm went below the plane, the first version of the measuring tool reported this as a 12.46 mm "overshoot". That number is not a press, it is the arm falling; if it is written into the overshoot column the effect of torque looks bigger than it is. The tool no longer reports overshoot when no descent was completed (`not_measured=no_descent_completed`). The `0.40 -> 25.703 mm` row in the old sweep table of §3 is of the same kind, and carries no such warning there.

#### Correction: "vertical deepest press 3.124 -> 0.810 mm" compares a mean with a deepest value

The after fix table above says "Vertical deepest press | 3.124 mm | 0.810 mm" and a 3.9 times improvement is read from it. The two cells are not the same quantity. 3.124 mm is the deepest value of the transient overshoot measured before the fix (above, "Transient overshoot (552,738 samples) 1.010 mm mean / 3.124 mm deepest"). 0.810 is of the order of the mean of the overshoot.

Measured again after the fix on equal terms, `app/measure_collision.py --rounds 100`, 300 descents (159 contact descents + 141 ending on a dive and recovery):

| Measure (100 rounds / 300 descents) | Before the fix | After the fix |
|---|---|---|
| Transient overshoot, mean | 1.010 mm | 0.750 mm |
| Transient overshoot, deepest | 3.124 mm | 3.571 mm |
| Settled press, mean | 0.117 mm | 0.271 mm |
| Settled press, deepest | 0.231 mm | 1.252 mm |

The press did not improve. With equivalent numbers the deepest overshoot rose by 14% (3.124 → 3.571) and the deepest settled press got 5.4 times worse (0.231 → 1.252). The only thing that improved is the mean of the overshoot (1.35 times).

This does not mean the fix did not work: the horizontal deviation, the primary criterion of §3, really improved 7 times and that table stands. What it means is that the fix improved the horizontal deviation and did not improve the vertical press, and the cause of the press (J2 saturating) is still there. Had the comparison not been corrected, the torque line of §5 could have been loosened needlessly.

> Lesson, the second time in this document: two numbers standing side by side in a table are not the same thing just because they carry the same name. The first was a mean taken from a single round (2026-09-05, the teaching residual); this second one mixes a mean with a worst. In both the number was right and the comparison was wrong.

#### Measured: the portable collision model (phase 10 step 2)

`kinematics/collision.py` runs without PyBullet; the guard has to give the same answer on the real arm too (§4). The bodies are capsules, the obstacles are oriented boxes, and the model is deliberately pessimistic: links with a box section are wrapped by their circumscribed radius (link_2 +7.0, link_3 +6.4 mm), and a sampling margin is subtracted from the capsule to box distance. That margin is not a guess but a proven lower bound: the distance function is 1-Lipschitz along a line segment.

Validation with `app/measure_collision.py --validate-model`, against the truth of the twin (500 random postures, 4454 pair comparisons):

| Criterion | Result |
|---|---|
| False clear (the model says clear, PyBullet says collision) | 0 |
| Most optimistic gap in the decision band (±5 mm) | −0.012 mm; the model is always below |
| Most optimistic gap in deep penetration | +21.3 mm (harmless: both say collision) |
| Mean pessimism | 12.6 mm |

The gap in deep penetration is real and expected: the point to box measure is "distance to the nearest face", while PyBullet's is the separation distance along the contact normal. Looking at a single number the model would have been taken for "optimistic"; that is why the split by region was written into the measuring tool.

The model derives the structural pairs from the chain (end point sharing), and the derived set comes out exactly the same as the seven pair set that PyBullet measured by sweeping 200 postures, `link_1 <-> table` included.

The tool was modelled as a flat ended cylinder, not a capsule, and this too was learned by measuring: the spherical end of a capsule hangs 8 mm below the TCP, so when the tip touched the plate the model said "the tool is 1 mm inside the table" (the plate is 6 mm thick) and the guard rejected every descent. The overhang was not real; the body had been modelled wrongly.

#### Measured: the guard (phase 10 step 3)

The guard sweeps the path before the command is given; if it is risky the arm does not move at all and the reason is `collision_risk`. The pairs are split in two because contact is the task itself: those that should never touch (link↔furniture, link↔link, bracket↔everything, tool↔table) and tool↔part. The second is not removed from the sweep: the plate is modelled with holes, and the exemption is only the mouth of the target hole.

The exemption cylinder is built above the fitted hole, not above the commanded target. The difference is critical: if built from the target the cylinder would slide with the target and the check would catch nothing.

The margin was chosen by measurement. First the margin was set to zero and 20 rounds were run, and the tightest clearance the model saw on the task path was recorded: 5.000 mm (`tool ↔ table`; the plate is 6 mm thick and the sampling margin 1 mm, so it is a structural number). The margin was set short of that, at 2 mm.

| Measure | 100 rounds |
|---|---|
| Moves checked | 1000 |
| Moves rejected | 0 |
| Tightest clearance observed on the task path | 4.762 mm (`tool ↔ table`) |
| Effect of the guard on cycle time | 6.69 s/hole (6.69 before) |

The cost was measured separately: 61 ms per hole (free motion 5.3 ms, linear motion IK 4.0 + sweep 23.9 ms per move), that is 9 parts per thousand of the cycle.

The press budget is a separate rule because pressing happens during the move and cannot be seen beforehand by a path sweep. After the descent ends, the measured vertical deviation is compared with the budget; there is no extra probing cost, since that number was already being read. The budget is 2 mm; the deepest measured press is 0.810 mm (300 descents) and the budget is narrow enough to catch the 3.124 mm from before the fix. `tests/test_guard.py` binds three numbers to each other: commanded depth + measured overshoot ≤ budget.

The guard was tested by deliberately breaking things: a test that passes does not prove that it protects what it claims to protect (the lesson of step 1):

| Scenario | Expected | Result |
|---|---|---|
| Target shifted outside the hole pattern (descent onto a filled surface) | should be rejected | ☑ `collision_risk` |
| An artificial obstacle put on the path | should be seen | ☑ rejected with the obstacle pair |
| Normal touch at a task target | should not be rejected | ☑ passes |

What it does not cover is written down plainly: a foreign object on the table, the plate sliding and a motor stall are not prevented by this guard; a check before the move knows only the world it models. The safeguard for those is current/force measurement and belongs to the electronics of §5 (phases 13/14). Claiming it is prevented in software would be fooling the simulation.

#### Measured: joint limits are not a safety mechanism

The only check the driver makes before a move today is the joint limit (`driver/base.py`, `LimitViolation`). Within the limits, 5000 random postures were swept:

| Measure | Value |
|---|---|
| Colliding postures | 2105 / 5000 (42.1%) |
| Deepest penetration | −157.7 mm |
| Most frequent pairs | tool↔table 23.6% · bracket↔table 21.4% · link_1↔link_5 20.5% · link_1↔tool 20.0% |

The task path stays clean today (table above) but no mechanism guarantees this: it is only the coincidence of where the targets fall. This is the justification for phase 10 and it is now a measured number.

#### Three things found in the measuring tool itself

All three are of the kind that would have given a silently wrong result if assumed:

1. PyBullet puts a 1 mm margin on URDF cylinders and not on boxes. This was tested against known separations: box 0.000 mm, cylinder −1.000 mm (exactly, at every distance), and 0.000 mm again with `URDF_USE_IMPLICIT_CYLINDER`. In our arm link_1/link_4/link_5 are cylinders and link_2/link_3 are boxes. Two consequences: `link_1 ↔ table` came out −1.000 mm and this is not penetration (the pedestal sits exactly on the table); and the bracket clearance table in `config/arm_design.yaml` is 1 mm pessimistic (the truth is +27.5 mm), and a correction note was written into the file.
2. The rule "skip neighbouring links" is not enough. link_4 and link_5 share the same joint centre (J5 is a rotation about the tool axis, with no translation), so the non neighbouring `link_3 ↔ link_5` gives exactly the same number as the neighbouring pair in every posture. Structural pairs are therefore found by sweeping: in 200 random postures a pair whose widest clearance still stays below zero never separates (7 pairs were eliminated). The threshold was measured too: structural pairs reach at most 3.2e-8 m, every pair that separates exceeds 1e-3 m; there are five orders of magnitude between and no pair sits in the middle. Comparing against zero missed two pairs.
3. The measuring tool was disturbing the trajectory it measured. `get_state()` advances the simulation by one step; since the sampler called `is_done()` + `get_state()`, two steps were taken at every poll, and the arrival check was made every second step instead of every step. Measured: the sample count 2712 → 5401 (exactly double), the result −2.255 → −2.298 mm. The artefact was real but its effect was 0.04 mm. The posture is now read from the production client without stepping.

#### Measured: calibration poses, the structural limit of 5 axes

The camera is mounted 70 mm to the side of the flange (a mounting fact, §4). The tool axis and the flange have to lie inside the vertical plane set by J1. Together, "the camera should look at the board" and "the flange should stay in the plane" become a single equation:

    -Cx·sin(q1) + Cy·cos(q1) = -ox·sin(q5) - oy·cos(q5)

The wrist turn q5 is solved from this, not chosen. For it to be solvable, `|q1| <= asin(bracket_radius / board_distance) = asin(0.07/0.182) = 22.6°`; this was swept and verified (no solution at ±25° and ±30°).

The old tool did not know this constraint at all: it scattered the camera over a spherical cap above the board and left its role arbitrary. On the 7 axis KUKA iiwa it worked; on our own arm 24 of 24 poses came out unsolvable and calibration collected zero frames.

The reachable region is also not a rectangle but a diagonal band: the further the arm reaches, the narrower the angle it can tilt through (at 0.14 m -30°..+20°, at 0.22 m -10°..0°, at 0.26 m only 0°). Swept with a fixed tilt range, 13 of 24 poses dropped out. After the tilt range was tied to distance, 32 of 32 poses are used. Result (32 frames, intrinsics real):

| Measure | Value | Threshold |
|---|---|---|
| fx / fy error | 0.071% / 0.086% | 0.5% |
| cx / cy error | 0.06 / 0.57 px | 3.0 px |
| Fitted distortion (zero in truth) | 0.0104 | 0.10 |
| Reprojection residual | 0.261 px | 0.6 px |
| Hand-eye position / angle error | 0.204 mm / 1.055 mrad | 1.2 mm / 4.0 mrad |
| Hand-eye subset spread | 1.390 mm | 4.0 mm |

The measured camera offset is `[0.070069, -0.000013, -0.000192]` against the design `[0.07, 0, 0]`: a real lateral offset of 70 mm is found again with a 0.2 mm error.

#### Measured: effect of lens distortion on the budget

Distortion is zero in simulation and will not be on a real lens. If not corrected, the shift at the corner of the frame (640×480, 55° vertical) is:

| k1 | Shift | At 0.83 mm/px | At 0.38 mm/px |
|---|---|---|---|
| −0.02 (very good lens) | 6 px | 5.0 mm | 2.3 mm |
| −0.10 (typical USB camera) | 30 px | 25.0 mm | 11.4 mm |
| −0.20 | 60 px | 50.0 mm | 22.9 mm |

The budget is 3.0 mm. Even with the best lens, distortion alone eats the budget. The correction was added to `vision/projection.py` on 2026-09-04; because with the coefficients at zero it gives a result bit for bit identical to the ideal pinhole, the simulation numbers did not change (verified).

Choosing the lens is a precision decision. A cheap wide angle lens leaves fewer pixels per mm at the edges even when corrected by calibration.

#### Contribution of calibration to the budget (simulation)

| Source | Contribution |
|---|---|
| Hand-eye calibration (with ideal intrinsics) | 0.547 mm |
| Added by intrinsic calibration | +0.231 mm |
| Total camera calibration | 0.778 mm |

That is 26% of the 3.0 mm budget. The root of both is the same: the noise floor of corner finding, 0.374 pixels. This floor comes from the renderer of the simulation (measured with the intrinsics pinned to the truth, and it did not change when the resolution was quadrupled); on a real camera optics and lighting will take its place. If improvement is needed it comes from pose variety, not from better intrinsics.

#### Measured: accuracy of teaching mode (§2 item 8)

The operator declares what was measured with a caliper, and the system measures the hole positions. Since the true positions are known in simulation, accuracy was measured against them (3 scan poses × 4 frames = 12 rounds, 6 holes):

| Measure | Value |
|---|---|
| Deviation of the taught position from the truth | 0.072 mm mean · 0.193 mm worst |
| Spread between rounds (largest) | 0.115 mm |
| Clusters discarded (ghost blobs) | 0 |
| Difference of the measured diameter from the caliper declaration | 1.222 mm, systematic |

(On 2026-09-05, taught again after the camera was moved to the side of the flange. The numbers of the previous mounting: 0.070 mm mean · 0.185 worst, spread 0.084 mm, diameter difference 1.299 mm. Because the optical layout was kept, the results stayed of the same order.)

The end to end effect, measured with two recipes on the same scene:

| Recipe | Rounds | Total deviation | Target component | Arm component |
|---|---|---|---|---|
| Hand written | 20 | 0.056 mm mean · 0.114 worst | 0.037 mm | 0.071 mm |
| Taught | 20 | 0.089 mm mean · 0.164 worst | 0.049 mm | 0.071 mm |
| Taught | 100 | 0.093 mm mean · 0.199 worst | 0.043 mm | 0.073 mm |

Over 100 rounds / 300 descents there are zero hangs, wrong holes and unmatched descents.

Teaching adds 0.043 mm to the budget, 1.4% of the 3.0 mm budget. The arm component comes out exactly the same with both recipes, so the difference is entirely on the image side; that is expected behaviour, since the arm did not change.

The test is meaningful for this reason: the scene puts the real plate and the system tries to find it with the taught recipe. The two are separate files (the `--part` flag); if they were the same file the system would have been verifying itself.

The diameter measurement is systematically swollen, and this should be noted separately: a 12.0 mm hole is measured as 13.3 mm (11%). The reason is that the blob area also includes the shadow at the edge. This number does not enter the recipe: the operator's caliper value is written there; the measured diameter is only the "is the wrong part on the table" cross check, and its threshold is set above this bias.

#### Measured: the fit residual is a measure of consistency, not of quality

The operator screen (§2 item 7) shows the fit residual. The same scene was run with two recipes; 20 rounds for each recipe, the residual being the mean over the rounds:

| Recipe | Fit residual (20 round mean) | Deviation from the truth |
|---|---|---|
| Hand written | 0.081 mm | 0.056 mm (20 rounds) |
| Taught | 0.084 mm | 0.093 mm (100 rounds) |

The residuals of the two recipes cannot be told apart (a 4% difference, within round worst values 0.116 and 0.124 mm), yet their distances from the truth differ 1.7 times. The indicator does not see the difference.

Conclusion: a low residual does not mean "correct". The question the residual answers is "is this part this model": when the wrong part arrives or a hole has moved, the residual grows. What measures accuracy is a measurement against the truth, and that is available only in simulation or with a measuring rig.

> Correction (2026-09-05). This section first rested on the following table: hand written 0.103 mm, taught 0.024 mm, with the claim "the taught recipe fits four times better". Those two numbers had been taken from a single round. When raised to twenty rounds the difference disappeared (0.081 / 0.084). A control run was made: the same script gives 0.082 / 0.081 with the old camera mounting too, so the disappearance of the difference comes not from moving the camera but from taking the mean.
>
> The conclusion of the section did not change, its basis did, and the new basis is stronger: before, it said "the residual is good but the accuracy is bad"; now what was measured is that the residual does not react at all to a 1.7 times difference in accuracy. It is on record because a conclusion drawn from a measurement of a single round may be noise even when it looks backed by numbers.

### Secondary criteria

| Criterion | Target | Measured (2026-09-05, simulation) |
|---|---|---|
| Repeatability | (fill in) | cannot be measured, see below |
| Cycle time (per hole) | ~~(fill in)~~ regression limit 7.5 s; not a target, see below | ~~6.81 s (round: 23.2 s)~~ · 6.69 s (round: 22.33 s), measured again on 2026-09-09 |
| Consecutive trials (without stopping) | 100 | 100 rounds / 300 descents, 0 hangs (run again on 2026-09-09: 300/300, 0 failed) |
| Time to teach a new part | 10 min | 7.3 s, the share of the system only; the end to end measurement has not been made yet, its protocol is below |

#### Cycle time: a regression limit, not a target (2026-09-09)

The target field of this row had said "(fill in)" since 2026-08-17 and its trigger was clear: the target is set by the specification of the first real job. There is still no such job, so the number was not invented: an invented target says nothing whether it is met or not.

In its place a number was put in the field that does something an invented target cannot: a regression limit of 7.5 s/hole (`config/scenarios/hole_tour.yaml → scenario.max_time_per_hole_s`). Its job is not to reach a target but to catch degradation. A change that lowered the linear speed, raised the approach height or added a step to the path made the cycle longer, and until now this showed up nowhere: the tool printed the number and nobody looked.

The limit was set by measurement. Today's value moves between 6.65 and 6.81 s with the round count (placement differences: 1 round 6.79 · 10 rounds 6.65 · 100 rounds 6.69); 7.5 is about 10% above the worst observation, that is it leaves four times the observed spread (2.4%) as margin. If the speed halved the time would double and the limit catches that easily.

It runs in CI and turns it red; this is what changes the limit from a printed number into a protected one. The test runs a single round (~3 s) and that is enough, because the time is deterministic: it comes from the driver's time stamp (step count × dt), not from wall clock. Two separate runs gave the exact same number; with wall clock the test would be unstable under CI load.

When the test turns red the question to ask is not "shall we raise the limit" but what slowed down and why.

The repeatability row stays "(fill in)" and has to: it can only be measured on the real arm (phase 16). Mechanical backlash and flexing are not modelled in simulation, so what would be measured comes out zero, and zero is not a repeatability value, it is the absence of a measurement.

#### §3 measurements run again (2026-09-09)

"Retry" was added to the recoverable class of §4, and this was the only change that could alter the measurement path, which was the reason the plan left this work to the end ("adding retries changes the measurement path of §3 and the numbers become incomparable with the past"). It was run again:

| Measure | Recorded (2026-09-05) | Again (2026-09-09) |
|---|---|---|
| Total deviation (100 rounds / 300 descents) | 0.0498 / 0.5722 mm | 0.0498 / 0.5722 mm, the same |
| Failed touches · wrong holes | 0 · 0 | 0 · 0 |
| Detection error (100 rounds / 600 holes) | 0.047 / 0.210 mm | 0.047 / 0.197 mm |
| Cycle time | 6.81 s/hole (round 23.2 s) | 6.69 s/hole (round 22.33 s) |

The numbers did not change and the reason they did not was measured: no recoverable error occurs in today's run at all (300 of 300 touches succeed), so the retry path is not triggered even once. The correctness of the feature was therefore pinned not by measurement but by a test: a fake arm fails the first descent and holds on the second (`tests/test_panel.py`).

The 6.81 → 6.69 difference in cycle time is not from this change: the old number was left over from 2026-09-05 and the README gave 6.69 the same day, so the two documents had already diverged. The fresh measurement united them.

#### How often `ambiguous_identity` is raised: the cost of the orientation prior (2026-09-09)

`skills/summary.py` has carried this flag from the start and its docstring describes the danger: "a rival solution assigning the same detections to OTHER holes exists... if the operator does not see this, the arm goes to the wrong hole every round and in the deviation measure this does not show at all." How often it is raised had not been measured until now. It was measured.

The experiment: the same part (`plate_small`, a 2×3 grid that coincides with itself under a 180° turn), the same 100 rounds, the only difference the orientation prior (`part.orientation_prior.yaw_range_rad`). The measurement was made with `app/measure_detection.py --no-yaw-prior`.

| | prior present | prior absent |
|---|---|---|
| Raw detection error | 0.047 / 0.197 mm | 0.047 / 0.197 mm, the same |
| Missed · false detections | 0 · 0 | 0 · 0, the same |
| Fit residual (RMS) | 0.0486 mm | 0.0486 mm, the same |
| Invalid fit | 0 / 100 | 0 / 100 |
| Ambiguous fit | 0 / 100 | 100 / 100 |
| Identity accuracy | 100% | 44% |
| Fitted deviation | 0.0196 / 0.0693 mm | 37.58 / 80.65 mm |
| Targets produced | 300 | 0 |

The only rows of this table to read are the top three. Raw detection, the missed count and the fit residual are bit for bit identical. So the fit of the model looks perfect by its own measure (0.0486 mm), because the pattern fits equally well when turned by 180° and the residual cannot tell the two apart. Identity, though, is 1900 times worse: 37.58 mm instead of 0.0196 mm.

This is exactly the situation `skills/summary.py` warns about: the error does not show in the deviation measure. Looking at the measurement it is possible to say "everything is fine".

The system falls to the safe side, and this was measured too: `skills/targets.py` produces no target on an ambiguous fit ("sending the arm because it is probably correct is driving a screw into the wrong hole"), so the targets produced are 0. The arm does not move. So on a symmetric part without a prior the system does not do the wrong job, it does no job at all; that is the correct behaviour, and it is 100% consistent over 100 rounds.

A warning was added at teaching time. If the taught hole pattern coincides with itself under a 180° turn and the operator did not declare a feed direction, a red line appears on the confirmation screen (`vision/teaching.py`, `is_symmetric`). It is a warning, not a rejection: the operator may really not know the feed direction, and the system falls to the safe side anyway. But this is the cheapest moment for the fix; fixing later means teaching again.

`app/measure_detection.py` now takes `--part` too and changes the part of the scene (not only the model: if they diverged the detector would look for a plate of the wrong size and the whole detection would silently go to waste). The taught recipe was run this way: 100 rounds, 0 missed, 0 ambiguous, identity 100%, deviation 0.034 / 0.101 mm. That this deviation is better than that of `plate_small` (0.047 / 0.197) is not because the recipe is better: in the taught recipe the wander envelope has zero width (the cell default) and the part is put in the same place every round.

A side result is worth recording: a two hole pattern is always symmetric (two points always coincide with themselves about their midpoint). Since `min_detections` is 2, a warning is always raised when a two hole part is taught without a prior. That is also correct; orientation cannot be solved from two holes.

#### Regression armour: which number is protected by a test (2026-09-21)

The tables above are a record. A separate question is: if these numbers degrade, who tells? It was audited on 2026-09-21 and the answer was weaker than expected.

| §3 figure | Measured | The test limit of that day | Margin |
|---|---|---|---|
| Raw detection error (mean) | 0.047 mm | 0.30 mm | 6.4× |
| Raw detection error (worst) | 0.210 mm | 1.00 mm | 4.8× |
| Fit residual | 0.049 mm | there was no limit | — |
| Tip error | 0.375 mm | 1.00 mm | 2.7× |
| Cycle time | 6.69 s | 7.5 s | 1.12× |

Reading: detector accuracy could degrade 5-6 times and CI would stay green. On top of that, the tool producing the 100 round figure of §3 (`app/measure_detection.py`) was not run by any test; the only basis of the number in the table was this document.

The precondition of tightening the limits was to measure determinism, not to assume it:

    same placement, 5 repeats        difference 3.97e-11 m  (4e-8 mm, float noise)
    separate process, same sequence  all 17 significant digits identical
    three fixed placements, 2 runs   identical to six decimal places

The placement generator is seeded from the settings (`sim/scene.py`, `random.Random`), so the sequence is repeatable too. Without determinism a tight limit would have made CI fragile; it would not have been tightened without measuring.

The same measurement showed one more unexpected thing: the error grows systematically with placement.

| Fixed placement | raw mean | raw worst | fit residual |
|---|---|---|---|
| centre | 0.0332 mm | 0.0423 mm | 0.0330 mm |
| near corner | 0.0583 mm | 0.1356 mm | 0.0674 mm |
| far corner | 0.0647 mm | 0.1772 mm | 0.0779 mm |

The 4 times increase from the centre to the corner is no coincidence: all area thresholds rest on the single scalar produced by `projection.metres_per_pixel`, and that scalar assumes "the plane is perpendicular to the camera"; the function's own docstring says "it drifts towards the edges under an oblique view". This is where the price of that assumption first showed up as a number. It was not fixed, because first one must measure how much of the tilt will also be there in a real cell.

The limits were set on top of this (`config/regression.yaml`) and kept at about 1.6 times the measured values. The one remaining unknown was the difference between macOS and Linux CI: it cannot be measured locally.

Measured (2026-09-22) and there is no difference. The same 10 round run on two platforms:

| | macOS (TinyRenderer) | Linux CI |
|---|---|---|
| mean error | 0.048 mm | 0.048 mm |
| worst error | 0.155 mm | 0.155 mm |
| identity accuracy | 100% | 100% |
| fitted mean / worst | 0.0192 / 0.0409 mm | 0.0192 / 0.0409 mm |
| fit residual | 0.0501 mm | 0.0501 mm |

Identical at every printed digit, so determinism covers the platform too. What made the measurement visible is the record step added to CI: since pytest swallows the output, when a test was green the measured error was visible nowhere; "it passed" and "by how much" are different questions. Now every CI run leaves a measurement record.

The limits were still not tightened. The platform margin came out zero, but the margin had not been reserved for that alone: runner hardware, OpenCV/PyBullet minor versions and how much of the tail the round count samples are inside the same margin. 1.6 times already catches a degradation of 1.6 times; the gain from today's 5-6 times was taken. Tightening further would only make sense after each of those three items has been measured.

A drift that was measured was also noted: the worst fitted error is written in this document as 0.054 mm (2026-09-05), and today 0.0693 mm is measured. The mean holds (0.020 → 0.0196). Whether the difference is a regression or tail sampling is not known, because that number was not protected by any test until now. This is exactly the reason the armour was written.

#### Where the detector breaks: degradation sweep (2026-09-09)

`app/measure_robustness.py`. It sits between the camera and the detector, degrades the frame and raises the severity to look for the breaking point. The production code did not change; what is measured is the robustness of the detector in its present state.

Why now: all thresholds today are tuned to PyBullet's scene with no noise, no shadow and a single part. Knowing beforehand which surprise the real camera will bring (phase 15) is cheaper than asking "is calibration wrong, is the lens bad, or is code missing" all at once that day.

Breaking criterion: missed holes > 0, false detections > 0, or the error exceeding the §3 target (1.0 mm mean / 1.5 mm worst). 3 placements per severity, total run ~55 s.

| Degradation | Real world counterpart | Break | What happens |
|---|---|---|---|
| Brightness gradient | One sided lighting | 0.4 (edge 40% dark) | Holes are found but the error is 2.48 mm, 83% of the budget |
| Gamma, darkening | Ambient light dropping | did not break (up to 4.0) | The ratio thresholds do their job |
| Gamma, brightening | Ambient light rising | 0.6 | 6 of 6 holes disappear |
| Glare (specular) | Reflection from a metal surface | 80 grey levels | Error 3.58 mm, exceeds the budget |
| Gaussian noise | Sensor noise | σ = 45 | 823 false detections |
| Occlusion | Shadow of the arm, an object passing over | 0.1-0.2 | The visible holes stay correct; the edge of the cover produces a false blob |
| Framing shift | The part overflows the frame | did not break (at 0.10 m) | Holes disappear but the visible ones are at 0.106 mm, 0 false detections |

Four things to read:

1. Lighting is asymmetric. Darkening holds up to 4.0, brightening loses all holes at 0.6. The cause is `blob_threshold_ratio: 0.80`: brightening squeezes the hole/surface brightness ratio upwards and the hole stays above the threshold and is not counted as a blob. In a real cell this means "we raised the light a little", the most likely intervention.
2. The brightness gradient is the earliest to break and the most insidious. The hole count stays correct, only the positions shift by 2.48 mm. An operator looking at the count thinks nothing is broken. The cause is written in the detector: surface brightness is taken from the whole mask as a single number (75th percentile).
3. There is no defence against noise. The detector has no preprocessing (a search for `GaussianBlur` / `morphologyEx` gives zero results). It holds up to σ = 30, and at 45 there are 823 false detections.
4. The framing shift no longer breaks, and this is the work of PR #8. Even with half the part outside the frame the visible holes are at 0.106 mm and there are no false detections at all: contours touching the edge are rejected. Without the edge rejection, clipped blobs would have been reported with positions shifted by millimetres.

##### Measured again after surface brightness became a spatial field (2026-09-22)

The silent row of the table above was fixed: `_surface_brightness` returned a single 75th percentile of the whole mask and fed both the thresholding and the empty/filled classification. It is now divided into blocks and measured as a spatial field (`detector.hole.brightness_window_hole_diameters`).

What was fixed is not the degradation but the model: the assumption "the plate is equally bright everywhere" is wrong in a real cell too; all lighting is one sided to some degree. The "measured, not fixed" decision of 2026-09-09 was overtaken by this distinction: what was fixed is not the symptom of a degradation but the assumption itself.

| Degradation | Earlier break | Now | Reading |
|---|---|---|---|
| Brightness gradient | 0.4, error 2.480 mm | 0.7 | The silent shift is over: at 0.4 the error is 0.121 mm (20 times less) |
| Gamma, darkening | did not break (4.0) | did not break | Unchanged |
| Gamma, brightening | 0.6, 6/6 holes lost | 0.6 | The break level is the same but holes no longer disappear (found 67% → 100%); false detections cause the break |
| Glare | 80, error 3.58 mm | 120 | Improved |
| Gaussian noise | 45 | 30 | Got worse, see below |
| Occlusion | 0.1 | 0.2 | Improved |
| Framing shift | did not break (0.10) | did not break | Unchanged |

On the undegraded scene §3 is bit for bit the same, and this is the main proof that the fix is right: mean 0.048 · worst 0.155 · identity 100% · fitted 0.0192 / 0.0409 mm · missed 0 · false detections 0. If the numbers had moved, what was done would not have been a fix but a silent shifting of thresholds.

The noise row got worse and this is a cost, put on record. Block percentiles play with noise, so the threshold field is noisy too; a single number was more stable in this respect. Because PyBullet has no noise this row is a synthetic stress, but it is a measured regression and is not excused. It is the first place to look at with a real camera in phase 15.

The window width was not chosen by guess, it was swept. As a multiple of the hole diameter (not pixels: when the scale changes a pixel count loses its meaning):

| factor | gradient break | noise break | false detections at brightening 0.6 |
|---|---|---|---|
| 2.0 | 0.4 | 20 | 15 |
| 3.0 | 0.4 | 30 | 8 |
| 4.0 | 0.7 | 30 | 4 |
| 6.0 | 0.5 | 30 | 2 |

4.0 was chosen. That 6.0 is worse is no coincidence: as the window grows the field approaches a single number and cannot follow the gradient.

The second thing found along the way: the search region and the brightness reference are different things. At the first attempt the field was computed from the search mask, and on the undegraded scene 10 rounds produced 13 false detections. The cause: the search mask deliberately extends beyond the plate so as not to clip a hole at the edge, the dark table there pulls the percentile of the edge blocks down, and the table ring, which used to be a single piece and fail the area filter, was broken up into pieces the size of a hole (63-65 mm from the centre, solidity 0.92, brightness ratio 0.76, against 0.09 / 0.55 for real holes). The reference is now taken from the unexpanded plate mask; false detections went back to zero.

This table produces a record, not a fix. Which degradation to fix is a separate, later decision. Fixing without measuring means winning in simulation and losing in reality; the real camera will say which fix is really needed (phase 15), and this table keeps ready where to look that day.

The numbers come from a sample of 3 placements; the breaking point of occlusion moves between 0.1 and 0.2 with placement. What is sought is not an exact probability but the order of magnitude of the breaking point.

#### Preview latency and the process limit (measured 2026-09-23, phase 18 PR 4)

The operator sees what the camera sees before starting the measurement. Measured with a real process + a real arm + a real camera (macOS, offscreen Qt):

| What | Time | Note |
|---|---|---|
| First preview | 0.88 s | the process is born: spawn + import + connection included |
| Later previews (×5) | 0.71 s | 0.71 · 0.71 · 0.71 · 0.71 · 0.71, no spread |
| Setup in the child process (`setup_s`) | 0.089 s | arm + URDF + camera + scene |
| Going to the pose + frame (`motion_s`) | 0.63-0.68 s | about 0.565 of it is the frame itself (§8) |
| Full measurement, in the same process | 7.20 s | 12 frames; exactly the 7.2 s of §10 |

The gain of a long lived process is 0.17 seconds, and this refuted the reasoning of that decision: the reasoning was "so that every preview does not pay a ~2 s connection cost". The source of the assumption was the "~2 second start-up cost" line of §14 (2026-09-09), and that line measures the Qt/panel process, not the PyBullet connection. The decision was kept but for other reasons; details are in §14 (2026-09-23).

The preview flow itself was not measured, it was tested: the declaration was deliberately broken, plate size 12 instead of 120 mm, and the screen wrote in 0.88 seconds:

    Plate not found: the largest contour is 120x80 mm.
    Does the plate size you entered match this?

Before, this was a `no_plate` with no reason given, at the end of a 7.2 second measurement. The gap that was closed had been written in `ui/form.py`: "if 12 is typed instead of 0.12 ... the operator is never told why."

The cost of the frame crossing the process boundary was also measured: 640×480×3 = 921,600 bytes, pickling + unpickling 0.05 ms (median of 20 runs). RENDERING the same frame takes 565 ms (§8), so transport is 0.01% of production. Shared memory and JPEG compression were rejected for this reason: both would have brought more problems than they solved.

#### Logging and filtering counters in a separate process (measured 2026-09-25, phase 18 PR 6)

A child process does not inherit the logging state. In a process born with `spawn` the root logger is empty; measured in a fresh interpreter:

| What | Value |
|---|---|
| Handler count of the root logger | 0 |
| Level of the root logger | 30 (WARNING), the level of `lastResort` |
| Does INFO pass | no |
| Does DEBUG pass | no |
| Does WARNING pass | yes, but unformatted (no time stamp and no source name) |

So until `log.setup(...)` is called inside `ui/measurement_process.run`, all the INFO telemetry of a measurement run from the teaching window was silently dropped, and that path is the one the operator actually uses.

The acceptance test was run with a real process (window + real arm + real camera, one preview request). In `logs/<date>.log` the two pids are side by side in chronological order:

```
13:21:39 INFO pid=80156 ui.worker measurement_process_ready setup_s=0.086
13:21:39 INFO pid=80158 sim.pybullet_driver move_to_pose position_m=[0.112,0,0.19]
13:21:40 INFO pid=80158 vision.plate_detector hole_filtering contour=8 ... accepted=6
13:21:40 INFO pid=80158 skills.teaching preview_frame_taken pose=scan_center
13:21:40 INFO pid=80156 ui.worker preview_ready plate=True hole_candidates=6
```

All nine INFO lines coming from the child process were not written at all before this PR.

Hole filtering gates. On the undegraded scene, `app/measure_detection.py --rounds 10`, per frame (the same in all ten rounds):

| Gate | Count |
|---|---|
| Raw contour | 8 |
| Area filter | 2 |
| Clipped blob | 0 |
| No centroid | 0 |
| Projection error | 0 |
| Accepted | 6 |

The numbers enter no threshold; the §3 figures are bit for bit the same as before this was added (a raw dump of 243 lines, empty `diff`).

Splitting the test set in two. `pytest -m "not heavy"`:

| Set | Tests | Time |
|---|---|---|
| Full suite | 577 | 64.5 s |
| Fast (`not heavy`) | 440 | 11.3 s |
| Heavy (`heavy`) | 137 | 53.3 s |

#### Stop latency (measured 2026-09-24, phase 18 PR 5)

The teaching measurement can now be stopped. Measured with a real process + a real arm + a real camera: from pressing "Stop" until the result arrives.

| What | Time |
|---|---|
| With the gate polled only in the motion loop | 1.204 s |
| With the frame loop polled too (five different moments) | 0.052 · 0.219 · 0.333 · 0.465 · 0.498 s |
| First preview after the stop | 0.683 s (`setup_s` 0.09, the same process) |

The first row is the measure of a flaw: `skills/waiting.py` polled only inside MOTION waits, and taking a frame is not motion. Four frames per pose take about 2.4 seconds, so the stop could be caught only at the next pose change. Once the poll was put in the frame loop too, the latency fell 20 times.

The remaining latency is not a flaw but a limit: the gate cannot be polled in the middle of a `getCameraImage` call and a 640×480 frame takes 565 ms (§8). The distribution shows exactly that: the latency is what is left of the frame being rendered at the moment of the press. The upper bound is one frame.

The real gain of the soft stop is not latency but that the connection stays alive. Before, the only way out was `terminate()`: the arm connection died and the next request paid the setup again. Now the preview after a stop takes 0.683 s and `setup_s` does not change, that is it is the same child process. This is the operator's real pattern anyway: stop, correct the declaration, try again.

#### The end to end measurement protocol of §2 item 8 (OPEN as of 2026-09-09)

The 7.3 s in the table is the system's share: the arm goes to three scan poses and takes 12 frames. What the item promises is something else: "an operator who does not program must be able to teach the system a new part in 10 minutes." That number has not been measured so far and cannot be measured by software: it needs a human measuring a real part with a caliper. An invented number does not close the item, it spoils the document.

What is ready for the person who will make the measurement:

1. Start the session with `.venv/bin/python app/panel.py --rounds 5` and stop it with `d`.
2. Start the stopwatch here. `t` opens the teaching window.
3. Measure the part with a caliper and fill in the fields (millimetres and degrees, no conversion), then press Measure.
4. On the confirmation screen look at the hole positions and types, then press Save.
5. Stop the stopwatch. The same duration also drops into the log, and the stopwatch is for checking only: `teaching_ui_saved … ui_duration_s=`

The time of measuring with the caliper IS included in this number, and it is the real bottleneck; the share of the screen comes out at 7.5 s in a scripted run.

If the number is under 10 minutes, the (half) mark of §2 item 8 is lifted; if over, what took long is written down, and that is where the fix goes.

The difference that can be counted today is this much:

| | command line | interface |
|---|---|---|
| typed | a command of 159 characters, 7 flags, 8 numbers | 9 fields |
| unit | metres and radians, the operator converts from the caliper | millimetres and degrees |
| terminal | required | none |

> Correction (2026-09-05). This table used to say "Repeatability (distribution of 30 trips to the same pose): σ = 0.0057 mm". That number is not repeatability. The scenario run with `--fixed-part` is entirely deterministic: a 2 round run and a 30 round run give the same numbers (0.0496 / 0.0741 / 0.0187 and 0.0495 / 0.0741 / 0.0188). The spread of the camera pose over 30 trips of the arm to the scan pose was measured and came out 0.0001 mm: there is no round to round variation. `error_std_mm` is in fact the spread between the errors of the three holes, so it measures a hole dependent systematic difference.
>
> In simulation real repeatability is zero by definition: randomness comes only from the part placement, and that is fixed. This row can be filled in only on the real arm; trying to fill it in simulation is a perfect example of what you think you measure and what you measure coming apart.

The 7.0 s in the time to teach a new part is only the system's share: the arm going to three scan poses and taking 12 frames. The real bottleneck is the operator measuring the plate with a caliper and declaring the hole types; almost all of the 10 minute budget is there. The number was measured not to say "done" but to know how much of the budget the system eats.

In the repeatability measurement the part is held fixed, that is the lack of fixtures is switched off and only the arm is measured. Accuracy and repeatability are different things (§15): the camera corrects accuracy, it cannot correct repeatability. Since backlash is not modelled in simulation this σ is not realistic; the value on the real arm will be measured with a dial indicator in phase 16 and that will be the real number.

### Architecture criterion

> Does the same application code run both in simulation and on the real arm, with only the settings file changing?

This is the rehearsal of the "different customer" test. If it passes the skeleton is sound.

### Definition of failure

The arm works nicely but the code has to be rewritten from scratch for the second application. In that case what exists is not a company but a hobby.

---

## 4. Architecture

### Layers

```
            Operator interface
                   ↓
     Application logic (scenario recipes)
                   ↓
  Skill layer (go, pick, release, check, scan)
                   ↓
         Kinematics and planning
                   ↓
 ───── hardware independence boundary ─────
                   ↓
             Driver interface
              ↓          ↓
        Simulation    Real hardware
                      (MCU → motor, encoder)
```

No layer above the boundary knows which hardware is attached below. The commercial value of the project sits on this line.

### Interfaces

| Interface | Responsibility | Implementations |
|---|---|---|
| `RobotDriver` | Go to a pose, report state, stop | Simulation / printed arm / bought arm |
| `Camera` | Give a frame, give the intrinsic parameters | Virtual / USB / industrial |
| `Tool` | Grip, release, report state | Vacuum / fingers / screwdriver |
| `Detector` | Produce a list of objects from an image | Classical OpenCV / template / learning based |
| `Kinematics` | FK, IK, limit check | Analytic / numerical |

Rule: an interface does not leak the vocabulary of what is below it upwards. `RobotDriver` does not say "the step count of joint 3", it says "the tip is at this pose". `Detector` does not return pixels, it returns calibrated world coordinates.

### Skill layer

Application code does not command the robot directly. It calls skills:

`go(pose)` · `pick(object)` · `release(pose)` · `check(object)` · `scan(region)` · `align(target)`

Every skill carries its own error handling: if `pick()` could not grip it tries again, and if it failed twice it returns an error.

The customer scenario is a sequence of these skills, a recipe file and not code. What we will write for the second customer is a new recipe and perhaps a new detector. The core does not change.

### Configuration

No numeric constant is found in code.

| File | Content | How often it changes |
|---|---|---|
| `config/robot.yaml` | Link lengths, limits, reduction ratios | Rarely |
| `config/cell.yaml` | Camera place, tray place, working area, scan poses | With every installation |
| `config/vision.yaml` | Detection thresholds, detector choice, measurement targets | While tuning |
| `config/parts/*.yaml` | Part definitions, tolerances | Often |
| `config/calib/*.yaml` | Calibration outputs, time stamped | With every calibration |

### Coordinate frames

Defined frames: `world`, `robot_base`, `tip`, `camera`, `tray`, `part`.

- Transformations are kept in one central place
- Every coordinate carries the frame it is in in its variable name: `part_pose_in_camera`
- Units are metres and radians, without exception

These three rules are where projects sink silently. Take them seriously.

### State machine: there are two, and the distinction was found by measuring in phase 11

```
session (app/session.py)  OFF → CALIBRATION → READY → RUNNING ⇄ STOPPED → ERROR
driver  (driver/base.py)  OFF → READY → RUNNING → ERROR
```

The six state machine above had stood in the document since 2026-08-17 and `StatusCode` in `driver/base.py` was counted as its counterpart. When counted in phase 11, two of the six states turned out to be assigned nowhere in the code: `CALIBRATION` and `EMERGENCY_STOP` appeared only on the line where they were defined.

The distinction was not a correction but the discovery of what is right: calibration is not a driver state but a session state. The driver does not know it has been calibrated and does not need to; there is no such concept below the hardware independence boundary. The driver kept its own four states; the contract that the MCU firmware will implement in phase 14 was not enlarged.

The panel shows the two on separate lines. They have to be separate: while the session is `STOPPED` the driver is `READY` (the arm accepts commands but the operator does not want them), and this distinction is the answer to the question "why is the arm not moving".

`EMERGENCY_STOP` stays in the definition and is never assigned by software. The emergency stop is hardware (the electronics specification of §5, §13); the explanation of `stop()` in `driver/base.py` says so too. The operator's stop key leads to `STOPPED`. For software to be able to move to it would be to present a hardware protection that does not exist as if it did. The state stays in the definition because in a real cell the emergency stop chain will be a feedback line (phase 13), and that day it will be entered from outside.

Leaving `ERROR` is only to `OFF`: the table below says "stop and lock" for a fatal error, and if a key could return to `READY` that promise would not be kept.

Every transition is logged. A forbidden transition raises an exception and is not silently ignored: if the panel shows a state that does not exist, what the operator sees and what the arm does diverge, and the reason for the screen's existence collapses.

### Error classes

| Class | Example | Reaction |
|---|---|---|
| Recoverable | Part could not be gripped, could not be detected | Retry, then skip |
| Needs intervention | Tray empty, no IK solution | Ask the operator |
| Fatal | Communication lost, limit exceeded | Stop and lock |

In industrial software half the code is error handling. It is not something to add later.

This table was not in the code until phase 11 (§10): all reasons were on a single plane and `skip_and_continue` was applied to all of them, so the "needs intervention" class in practice meant "skip and continue". Now `skills/errors.py` reads the classification from the recipe (`config/scenarios/*.yaml` → `scenario.error_classes`) and does not embed it in code: which error calls the operator differs from job to job. The same `collision_risk` means "skip, we look later" in one job and "nobody touch the arm, come and see" in another.

In the intervention class the operator is offered four choices: `retry · skip · end_round · stop`. Retrying is bounded by the recipe (`max_retries`, the counterpart of the sentence "if it failed twice" above). A reason not named in the recipe counts as recoverable, and a test verifies that every reason in the recipe really exists in the code; a typo would silently fall into that class.

~~OPEN GAP: the table says "retry, then skip" for the recoverable class; the code only skips, it does not retry.~~ CLOSED 2026-09-09 (`scenario.max_auto_attempts`, default 1). The counter is kept SEPARATE from the operator's "retry" allowance. §3 was run again and the numbers did not change; the reason was measured: no recoverable error occurs in today's run (300/300 succeed) and the retry path is not triggered even once. Its correctness was pinned by a test (a fake arm fails the first descent and holds on the second); simulation cannot measure this because it is deterministic.

"LOCK" OF THE FATAL CLASS WAS IMPLEMENTED ON 2026-09-21. The table had said "stop and lock" since 2026-08-17 and the code did only half of it. `skills/tour.py` broke the target loop on a fatal reason, which is correct, but `skills/cycle.py` returned early only for `stopped_by_operator`; on a fatal reason it fell through and moved the arm with `return_to_start_after_round` and reported the round as `completed=True`. `app/panel.py` counted that as READY and entered the next round. So when communication was lost the system kept running.

Now the round is cut with `fatal=True` on a fatal reason, the return to start is not made (a return is a motion, and a fatal error means "do not command this arm any more"), and the panel puts the session into ERROR and exits; since leaving ERROR is only to OFF, the promise of "lock" really holds.

A second flaw found the same day: the state machine had no READY → ERROR transition. When a round ends the session moves to READY; if a `DriverError` is raised after that, the panel wants to move to ERROR and an `InvalidTransition` was thrown, masking the original error: the operator would see a state machine error instead of the real cause. The promise of "lock" is kept by restricting the exit from ERROR, not by restricting the entry.

### Patterns to avoid

- Hard coded coordinates in application code: the moment you write `go(0.3, 0.2, 0.1)` you have forked the code for the second customer
- Image code that knows the robot: the detector holds no "then the arm should go there" knowledge
- Robot code that knows the part: the driver does not know which product it processes
- A repository copied per customer: if you are opening a `customer2/` folder the architecture has collapsed
- Global variables and one big file

---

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

## 6. Tools

### To be installed now

| Area | Tool | Installation |
|---|---|---|
| Simulation | PyBullet | `pip install pybullet` |
| Numerics | NumPy | `pip install numpy` |
| Image processing | OpenCV | `pip install opencv-python` |
| Writing code | VS Code + Python extension | n/a |
| Version control | Git + GitHub | n/a |
| Task tracking | GitHub Issues + Projects | n/a |

### To be added as the phases advance

| Area | Tool | When |
|---|---|---|
| CAD | Fusion | Phase 12 |
| Slicing | OrcaSlicer / PrusaSlicer | Phase 12 |
| Mesh simplification | Blender / MeshLab | Phase 8 (URDF) |
| Firmware | C, STM32CubeIDE or PlatformIO | Phase 14 |
| Signal debugging | Logic analyzer | Phase 13 (do not skip) |
| Automated tests | GitHub Actions | ☑ set up (phase 4) |
| Interface | cv2 window, `app/panel.py` (§14). The presentation layer will change in phase 17: teaching needs text input and `cv2.waitKey` cannot provide it. Because the screen data is kept apart from the presentation in `skills/summary.py`, only the presentation changes | ☑ Phase 11 · ☐ Phase 17 |

### To be evaluated (not now)

| Tool | When it makes sense |
|---|---|
| MuJoCo | When realism of contact physics is needed |
| ROS 2 Jazzy + Gazebo | When sensor simulation and record/replay are needed |
| Docker | At CI and at delivery to the customer |
| NVIDIA Isaac Sim | If synthetic image data is needed |

### Environment

- `venv` + a pinned `requirements.txt`
- The development environment and CI use the same Python version
- At least one machine runs Ubuntu 24.04, because the robot computer will be that later

Setup:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/pytest            # tests, does not open a window
.venv/bin/python app/demo.py
```

macOS note: PyPI has no ready made PyBullet package for macOS, so it is built
from source (about 5 minutes). The old zlib inside PyBullet clashes with the
current macOS SDK (the `fdopen` macro breaks `stdio.h`); the build is done like
this:

```bash
CFLAGS="-Dfdopen=fdopen" CXXFLAGS="-Dfdopen=fdopen" .venv/bin/pip install -r requirements.txt
```

PyBullet 3.2.7 does not build with Python 3.14; use Python 3.9–3.12.

Docker is not entered for now: the simulator opens a window, and getting a GUI out of a container means X11/GPU trouble. A project starting from zero spends its first two weeks on Docker and not on the robot.

---

## 7. Repository structure

```
robot-arm/
  docs/          specification, protocol, interface documents, this file
  urdf/          robot description and STL files
  sim/           simulation driver
  driver/        driver interfaces (RobotDriver, Camera) and the real hardware driver
  common/        settings reading, logging, driver factory
  kinematics/    FK, IK, calibration
  vision/        image processing
  skills/        skill layer (scan, go, touch, target selection)
  app/           application logic, operator panel, measurement and calibration tools
  config/scenarios/  scenario recipes (not code, an ordering of skills)
  config/        robot.yaml, cell.yaml, parts/, calib/
  firmware/      STM32 code (to be opened in phase 14, absent today)
  tests/         automated tests
  requirements.txt
```

`sim/` and `driver/` implement the same interface. The rest of the project does not know which one is connected.

The concrete implementation is chosen only in `common/factory.py`; `driver.kind`
in `config/cell.yaml` says which driver will be built. The upper layers never
import a name like `sim.pybullet_driver` anywhere.

---

## 8. Simulation plan

| # | Step | Acceptance test | Status |
|---|---|---|---|
| 1 | URDF loads | Every joint on the right axis, limits sensible | ☑ (our own arm; generated from `config/arm_design.yaml`, `tests/test_urdf.py` checks that it does not drift) |
| 2 | FK/IK verification | Round trip error acceptable over 1000 random poses | ☑ (measured again with the closed form on 2026-09-05: worst position 7e-5 mm, 0% without solution under both seedings, §3) |
| 3 | Kinematic simulation driver | Application code runs end to end | ☑ |
| 4 | Physics and workspace | Cell placement decided, collision working | ☑ (phase 10, 2026-09-06: the placement constraint was tied to a test, the portable collision model was verified against PyBullet, 0 false clears over 500 poses, and the guard was put into the `skills/` layer; 100 rounds / 300 descents, 0 rejections over 1000 motions) |
| 5 | Virtual camera | Image processing can be developed before the hardware arrives | ☑ (fixed + on the tip) |
| 5b | Model matching and target list | Identification 100%, target error 0 | ☑ |
| 6 | End to end scenario | No jam over 100 consecutive trials | ☑ (100 rounds / 300 descents, 0 jams) |
| 7 | Regression test set | Runs automatically on every change | ☑ (GitHub Actions; 326 tests) |
| 8 | Hardware in the loop test | Firmware behaves safely in edge scenarios | ☐ |

### The limit of the simulation

Backlash, flex, friction and thermal drift are not modelled, which is exactly everything in which our printed arm is weak.

Precision claims come from the measurement fixture and not from the simulation.

Parameters measured on the real arm (calibrated link lengths, real acceleration limits, friction) are written back into the model regularly. If this loop is not set up, the simulation turns into a decorative animation over time.

#### The virtual camera is slow: no live image (measured 2026-09-07)

The question was: "the arm is descending but the camera image does not move,
neither in PyBullet nor on the operator screen; is that normal?" The answer:
the camera is not broken, there is a speed limit.

First it was shown that nothing is broken: when the arm was lowered in steps
of 20 mm, the camera descended exactly 20 mm in every step and the frame
changed too (mean difference between frames 3.17 → 4.06 → 5.21 → 6.36; it
grows as the plate gets closer). The arm does really move in the PyBullet
window: measured over one round, 85% of the time it is flowing, and the single
long freeze is 1.76 s at the start (scan frame + detection).

What is frozen is the camera image, and the reason is a single number:

| Resolution | Frame time | fps | Per pixel |
|---|---|---|---|
| 640×480 (today's job camera) | 565 ms | 1.8 | 1.84 µs |
| 320×240 | 143 ms | 7.0 | 1.87 µs |
| 160×120 | 37 ms | 26.7 | 1.95 µs |

One physics step takes 0.107 ms, so one frame equals 5269 physics steps. This
is why the operator screen is drawn once per round, and the frame it shows is
the one taken at the scan.

Hardware acceleration does not save it. `ER_BULLET_HARDWARE_OPENGL` was
measured: 913 ms in the GUI (tiny 1160 ms), and in DIRECT mode it does not
engage at all (562 vs 565 ms, there is no GL context). The cost is linear in
the pixel count and the time per pixel is the same at all three resolutions:
this is pure software rasterization.

A live image is technically possible and was not done for now. At 160×120, 37
ms (27 fps) would be enough, but lowering the resolution of the job camera
changes the input of the detector: the mm per pixel doubles and all the tables
of §3 would have to be run again. The right solution is to leave the job camera
alone and add a second, low resolution virtual camera only for display; that is
the work to be done when it is needed.

The real cell does not have this limit. A USB camera gives 30 fps and what
produces the image is the sensor itself, not the computer's rasterizer. So
these numbers are a limit of the simulation, not of the system.

---

## 9. Measurement and calibration

### Measurement fixture: built from the first day

A dial indicator is fixed in place, a defined pose is approached 30 times from the same direction, and the spread is recorded. Then the same test is repeated approaching from different directions; the difference between the two is the backlash.

It is repeated after every mechanical change. The results are written into the table below.

| Date | Change | Repeatability | Backlash | Note |
|---|---|---|---|---|
| | | | | |

In addition, at the start of every session a 60 second calibration check routine is run: go to fixed marks and write the deviation on the screen. If the deviation has grown, the mechanics have moved and no bug is searched for in software.

#### The check routine was written and what it catches was measured (2026-09-06, phase 11)

`app/calibration_check.py`. The arm goes to poses recorded on the calibration
day, a fixed mark (a chessboard) is seen in every pose, and the world pose of
the mark is computed from the chain:

```
marker_in_world = base_in_world · flange_in_base · camera_in_flange · marker_in_camera
                    (setting)       (from the arm)    (hand_eye.yaml)    (solvePnP)
```

Today's result is compared with the result for the same pose in the reference.
The reference is `config/calib/check_reference.yaml`; it is written on the same
day as the calibration (`app/calibrate_hand_eye.py --write`) and produced with
the check's own measurement chain. Had it been taken on another day, a drift
that happened in between would have entered the reference; had it been produced
with other code, the difference between the two paths would have been reported
as "drift" in the first session.

Why not arm repeatability: "go to the pose, compare commanded with reached" is
much cheaper and does not even need a camera, but it cannot see the bracket
moving: the arm keeps going to its target and only the camera looks somewhere
else. The failure that the sentence above wants to catch is exactly this one.

What it catches was measured. The movement of the bracket was imitated by
shifting the measured offset in `hand_eye.yaml`:

| Injected shift | Measured by the check | Result |
|---|---|---|
| 0.00 mm | 0.000 mm | passed |
| 1.00 mm | 1.000 mm | passed (below the threshold) |
| 3.00 mm | 3.000 mm | deviation grew |
| 5.00 mm | 5.000 mm | deviation grew |

The measurement is linear and unbiased: the injected shift is read back
exactly. It was also measured for rotation: 10 mrad → 0.570 mm, 50 mrad →
2.852 mm.

Without this table it could not be said that the check passes. In the
deterministic scene, run right after the reference, the deviation comes out as
0.000 mm; that number alone shows not that the check measures something but
only that it does not crash.

The duration was measured: 6 poses, 5.86 s, 10% of the 60 second budget. The
pose count was also chosen by measurement: at a 10 mrad rotation the deviation
of the six poses is between 0.543 and 0.583 mm (spread 7%), so more poses add
no information. The remaining 90% is a reserve for the real arm, where there is
settling oscillation and camera exposure time, neither of which exists in
simulation.

The threshold is not made up: it is a multiple of the hand-eye calibration's
own measured scatter, and that number stays in the reference file. The known
limit is written down too: with a multiple of 3.0 and the scatter of that day,
0.707 mm, the threshold comes out as 2.12 mm, so a shift of 2 mm passes
unnoticed and consumes two thirds of the 3.0 mm deviation budget of §3. The
right multiple cannot be derived from simulation: the check's own repeatability
is 0.000 mm here and will not be in the real cell. The multiple will be derived
again when the check is run back to back on the real arm and its own scatter is
measured (phase 16).

Without a reference the check does not pass. The status becomes `no_reference`
and the session does not move to READY. Silently saying "fine" would mean
treating an uncalibrated cell as calibrated, and this is the doctrine of
`common/calibration.py`.

### Calibration: three separate jobs, in order

1. Joint zeroing: determining the encoder offsets
2. Kinematic parameter identification: computing back the real link lengths of the printed part (the values in CAD do not hold; this step is usually skipped and precision is lost there)
3. Hand-eye calibration: joining the camera and the robot coordinate system

Do not mix the three. Teams that mix them lose months.

#### Job 3 was written and tested in simulation (2026-09-04)

The two calibrations on the camera side are ready as code and their
correctness is proven. The proof did not wait for a real camera: in simulation
the right answer is known, and the value found by the calibration was compared
with it.

| Tool | What it solves | Measured accuracy (simulation) |
|---|---|---|
| `app/calibrate_intrinsics.py` | fx, fy, cx, cy, distortion | fx 0.052% · fy 0.120% · cx 0.98 px · cy 0.60 px |
| `app/calibrate_hand_eye.py` | tip ↔ camera transform | position 0.547 mm · angle 0.914 mrad |

The outputs are written under `config/calib/` and do not enter the repository:
they are not design, they are the measured state of that camera and that
mounting. If one leaks into another's repository it silently produces wrong
measurements.

Procedure on the real arm:

1. A printed chessboard is placed on the table; the square edge is verified with a caliper (printers make a 1-2% scale error and it turns directly into distance error)
2. `app/calibrate_intrinsics.py --write`: the arm sees the board from 24 poses and tilts
3. `app/calibrate_hand_eye.py --write`: the same scan, tip ↔ camera is solved
4. If the camera is removed and refitted, the end effector is changed, or the bracket moves, 2-3 are repeated. If the lens or the resolution changes, 2 must be repeated

The confidence criterion is different on the real arm. There is no right
answer to compare against; two numbers are looked at: the reprojection
residual error in the intrinsics, and in hand-eye the scatter between solutions
coming from different halves of the data. If the scatter is large, the solution
has settled on noise and not on data, and the reason is usually too little pose
diversity.

---

## 10. Phases and progress

This project is run by one person. There are no parallel phases; every job waits for the previous one to finish. The calendar is not a team calendar either: the durations of two phases add up and do not overlap.

The order is deliberately software first, mechanics last. Three reasons:

1. Nobody is waiting. "The URDF opens the critical path, electronics and firmware wait for it" is a team argument. With one person there is no job waiting for the URDF, only the next job.
2. Spending money and time is postponed until the software has proven itself. All the numbers of §3 were measured with a ready made arm model and zero hardware expense. Had the software jammed in simulation, printed parts and a soldered board would have been scrap.
3. When the mechanics change, every measurement is run again (§9). Putting the layer most likely to change at the very end lowers the number of repeated measurements.

The cost is clear and accepted in advance: everything the simulation does not model (backlash, flex, friction, thermal drift, §8) will meet us all at once and at the very end. This document does not know what today's end to end deviation of 0.093 mm will become on the real arm, and says so.

### Work done

| # | Phase | Evidence | Status |
|---|---|---|---|
| 1 | Simulation skeleton, driver interface, FK/IK | §8 steps 1-3; FK/IK position error mean 0.17 mm | ☑ |
| 2 | Image processing, model fitting, identification | §8 steps 5/5b; 0 wrong detections over 600 holes | ☑ |
| 3 | Skill layer and end to end scenario | §8 step 6; 100 rounds / 300 descents, 0 jams | ☑ |
| 4 | Version control, GitHub, CI | §8 step 7; 326 tests, CI green | ☑ |
| 5 | Calibration tools (intrinsics + hand-eye) | §9; 0.204 mm · 1.055 mrad (32 frames, small machine) | ☑ |
| 6 | Teaching mode | Teaching accuracy 0.072 mm mean (§3) | ☑ |
| 7 | Operator screen | §2 item 7; §14 (2026-09-04). It became an interface in phase 11; on that day it was read only | ☑ |

These seven phases finished between 2026-08-17 and 2026-09-05, in about three weeks. This is a measurement but it does not carry over to the remaining phases: they were all work done at the keyboard and testable in the same minute. Soldering a board, printing parts and mechanical adjustment do not go at the same speed, because shipping, print time and rework do not exist in software.

### Remaining work, in order

| # | Phase | Duration | Basis | Status |
|---|---|---|---|---|
| 8 | Specification + our own URDF | 1-2 weeks | Finished 2026-09-05. The specification is in §5; the URDF is generated from `arm_design.yaml` | ☑ |
| 9 | Flange/TCP fix, running the §3 measurements again | 1 week | Finished 2026-09-05, together with phase 8. The IK acceptance moved to the TCP; the calibration poses were derived again under the constraint of 5 axes; the tables of §3 were updated with new rows | ☑ |
| 10 | Cell placement and collision (§8 step 4) | 1-2 weeks | Finished 2026-09-06. The pedestal height had already been derived in phase 8 (0.150 m); this phase tied it to a test, put the camera bracket into the model and wrote the guard | ☑ |
| 11 | Operator interface / control panel | 2-3 weeks | Finished 2026-09-06. All five items are closed; `app/panel.py` is the single door. The closing is below | ☑ |
| 12 | Mechanics: our own CAD, printing, assembly | 7-11 weeks | Estimate, updated on 2026-09-07. Step 0 (software, about 1 day) is done. "Choosing a ready made model" was dropped: an AR4 class arm is not taken as the base, its mechanism is taken, the reasoning is in §14. The decision "first one joint, then the arm" raised the estimate from 4-6 | ◐ |
| 13 | Electronics: board, wiring, power, emergency stop chain | 6-8 weeks | Estimate. Board turnaround + revision; the most uncertain item | ☐ |
| 14 | MCU firmware and communication protocol | 5-6 weeks | Estimate. It cannot be tested without the phase 13 board | ☐ |
| 15 | Real driver (`driver/`) + hardware in the loop test (§8 step 8) | 3-4 weeks | The driver interface is ready (§4); the work is fitting and error handling | ☐ |
| 16 | Calibration and repeatability measurement on the real arm (§9) | 2-3 weeks | The tools are ready (phase 5); what will be measured is the mechanics itself | ☐ |
| 17 | Teaching interface: the operator introduces a new part type from the screen | 2-3 weeks | Estimate. The unmet half of §2 item 8; its scope is below | ☐ |
| 18 | Demo, video, delivery package | 2-3 weeks | The screen is written (phase 7), the shooting and packaging remain | ☐ |

Total remaining: 27-38 weeks, about 6-9 months. No overlap, everything is serial.
(Corrected 2026-09-08: the summary lines did not agree with the table itself.
They said "29-41", while the open phases add up to 27-38. The cause was that
the summary lines were not updated when the phase 12 estimate was raised from
4-6 to 7-11 on 2026-09-07.)

The honest reading of this total is the following: phases 12-14 (mechanics + electronics + firmware) take 18-25 weeks, more than half of the total, and none of their durations was measured. Those three numbers were inherited from the old team table, and that table was based on estimates and not on measurement either. With one person there are two opposing effects, the learning load lengthens the time and the absence of coordination shortens it, and the net effect was not measured. When the first real number comes out, this table is updated.

The second assumption: this total assumes full time work. How many hours per week are set aside is not written in this document; as the time log of §12 is kept, the real multiplier will come out of it.

The two items that are not to be cut stay unchanged: integration (phase 15) and calibration (phase 16). In a team the risk had the form "everyone thinks they finished their own part, and putting them together costs two weeks". With one person the form changes and the risk does not: the first meeting of software that works in simulation with real hardware eats the same two weeks.

### Why phase 11 is a phase of its own

Today there is a screen and no interface. `app/screen.py` is read only: the only
input path is the quit key, and everything else is a command line flag given
before the cycle starts. This is not a lack of demo polish; it is work that the
document promised in four separate places without writing the counterpart:

| What the document says | Today in the code |
|---|---|
| §4 layer diagram: "Operator interface" at the top | Only a read only window; not even a status line |
| §4 state machine, six states | Present in `driver/base.py`; the operator neither sees nor changes it |
| §4 error class "needs intervention → ask the operator" | There is nowhere to ask; that class is in effect "skip and continue" |
| §9 "a 60 second calibration check routine at the start of every session" | Not written |

To this is added the own condition of §14 (2026-08-23): "the person writing
the recipe should not need to be a programmer." Today a session requires
running six separate Python scripts.

Scope: not a technology debate, but closing these gaps: stop and continue ·
show the state machine · ask the operator on an intervention class error ·
calibration check at session start · a single entry point. The presentation
layer stays `cv2` (§14, 2026-09-04); because the screen data already stands
apart from the presentation in `skills/summary.py`, if the day of FastAPI comes
only a new presentation is written.

Why its place is here. The interface sits above the hardware independence
boundary of §4; the URDF change of phase 8 does not break it, so the ordering
does not make it pay a price. The reason it comes after phases 8-10 is that
every number that would be shown on the panel today would belong to a KUKA iiwa
that we are not going to build. That it finishes before phase 15 (real driver)
is not negotiable: a software `stop()` exists in the driver but there is no key
for the operator to press, and on the day the real arm is attached a cycle
window that cannot be stopped is a safety problem. It does not replace the
hardware emergency stop (§5, §13), it stands next to it.

#### PHASE 11 CLOSED: 2026-09-06

| Gap | What was written |
|---|---|
| §4 interface layer | `app/panel.py`, the operator's single door; `app/screen.py` went down to a pure drawing module |
| §4 state machine | `app/session.py`, the session machine in the app layer next to the driver's; the two appear on separate lines in the panel |
| §4 intervention class | `skills/errors.py`, the classification is in the recipe, the operator is asked four options |
| §9 session start routine | `app/calibration_check.py`, hand-eye drift against the reference, 5.86 s |
| stop / continue | `skills/gate.py` + `skills/waiting.py`, in the middle of a motion |

The technical core was one loop in the plan and turned out to be four. 
`cycle.run_one_round()` is a blocking call, and the blocking was not in one
place: two copies in `skills/motion.py` and two in `skills/scan.py`. So the
first step of phase 11 again became a separation (as in phases B and C), and
the acceptance criterion was the same: the refactor must not move the
measurement. Every number of the 20 round report came out exactly the same and
stayed so until the end of the phase.

Why stopping commands again. `stop()` cancels the active command
(driver/base.py); there is no such thing as resuming from where it stopped. So
"continue" commands the motion from the start, and before commanding the
collision guard runs again: the line from the stopping point to the target is
not the line that was first checked. Trusting the result of the first check
would have meant counting an unchecked path as checked.

The operator stop does not listen to the error behaviour. The default
`skip_and_continue` is right in industry (a hole not holding is normal), but an
operator stop is not a fault, it is a decision; had it been applied, the arm
would have gone to the next hole right after being stopped.

The cost of the gate was measured: 1370 polls per round, 60 ns per call, 0.0004%
of the run. The throttling is at the cv2 gate and not in the skill layer; its
cost is latency and it is as much as `poll_interval_s` (the hardware emergency
stop is not subject to this latency).

Two faults came out when looking at the screen, and both were found not by
reading the code but by looking at the PNG that was produced:

1. The chessboard that the calibration check put on the table stayed there and
   the detector saw it as 10 false blobs. In the real cell the operator
   removes the board; in simulation there was no one to remove it, so the
   simulation was producing a disturbance that the real cell does not have.
2. When the panel filled up it silently dropped the remaining lines, and since
   warnings are at the end of the list, the first thing hidden was exactly the
   line the operator needed to see. The status lines added by phase 11 made
   this bug reachable. The panel now grows with the line count, and if it still
   does not fit, the loss itself is written.

Stopping was also shown with the real driver. Tests run with a fake arm (there
the motion is imitated with a counter); because it is a safety condition, the
whole chain was also tried with the simulator:

| What was done | Result |
|---|---|
| uninterrupted round | completed, 3 descents |
| stop in the middle of the scan | round half done, `stopped_by_operator`, 0 descents |
| stop in the middle of the tour | round half done, 1/3 descents; the next hole was not visited |
| pause + continue | round completed, 3/3 descents, the tip at the same place as in the uninterrupted round (0.0000 mm) |

The last row shows that pausing is transparent to the result: when the guard
runs again and the motion is commanded again, the arm arrives at the same place.

The panel window opens before the cycle starts. In the first version
`cv2.imshow` was called only at the end of a round, so the window did not open
until the first round finished. `cv2.waitKey` catches keys only while a window
is open, so during the first round the arm could not be stopped, and the
safety condition did not hold exactly where it was needed most. The window now
opens right after connecting and the status panel is refreshed at every poll
of the gate.

What is refreshed is only the status panel, not the camera frame: drawing the
status panel takes 0.66 ms and a camera frame 565 ms (measured). The image on
the operator screen is therefore the frame taken at the scan and does not change
during the round; whoever wants to watch the arm move live opens PyBullet's own
3D window with `--gui`. All the numbers, and why no live image was built, are
under "The virtual camera is slow" in §8.

This trial also found a fault. When stopped during the contact wait, the code
did not pull the arm up to the safe height, contrary to what its comment said;
the tool stayed in the hole and the next round would have started from there, so
a single stop would have taken down the whole cycle. It was fixed; its test was
written after checking that it first caught the fault. The other stop tests
could not see this path because `contact_dwell_s` is zero there and the wait
loop is never entered.

~~Left open: the recoverable class of §4 says "retry, then skip", the code only
skips.~~ Closed on 2026-09-09; §3 was run again and the numbers stayed the same
(details in §3).

Tests: 284 → 326, CI green.

### Why phase 17 is a phase of its own

§2 item 8 is a promise and half of it was not kept. The document says: "The
operator can introduce a new plate type within 10 minutes." The condition of §14
(2026-08-23) makes it even clearer: "the person writing the recipe should not
need to be a programmer."

Today that job is done like this:

```bash
.venv/bin/python app/teach.py --name plate_v2 \
    --size 0.24 0.16 0.006 --diameter 0.012 --depth 0.004 --kind hole_0=pin --measure
```

That is a command line with 12 flags, and `app/panel.py` never calls it. Phase
11 closed the gap "a session needs six scripts", but its scope was five items
and teaching was not one of them; it was left out deliberately (§10, phase 11
scope: "calibration and teaching stay as scripts of their own").

So what was measured and what was declared drift apart. The declaration is
"the operator introduces it in 10 minutes"; the measurement is "someone who
knows how to write a 12 flag command line introduces it".

This phase forces leaving `cv2`, and the reason is technical. The operator has
to type the plate size, the hole diameter, the depth and the kind of every hole.
`cv2.waitKey` returns a key code; a usable number entry field cannot be made
with it. In phase 11 cv2 was enough because the input there was four keys (stop,
pause, resume, quit); here it is not.

The door had been left open deliberately (§14, 2026-09-04): the screen data was
kept apart from the presentation in `skills/summary.py`, so writing a new
presentation does not require touching the logic. What is written in this phase
is a new presentation layer, not a new system.

Scope: not a technology debate, the counterpart of a single sentence: entering
the part recipe from the screen · confirming the measured hole positions ·
writing the recipe under `config/parts/` · opening it from the panel with one
key.

Out of scope: the operator changing thresholds and settings. This was promised
nowhere and it is not cheap. The rule of §4 is that all settings live under
`config/`, under version control; every measurement of §3 is tied to a specific
settings file. If the operator can change thresholds from the screen, the YAML
becomes machine written and the sentence "mean deviation 0.037 mm" turns into a
number whose settings are unknown. If it is ever to be done, a record of the
change and its link to the measurement must be designed first; that is a
separate job and it sits in the idea notebook.

Why its place is here. The teaching interface is above the hardware
independence boundary, so phases 12-16 do not break it. It comes before the
demo and delivery (phase 18) because it is part of the delivery package: if the
customer is going to be told "you introduce the new part yourself", that flow
has to work before the demo is shot.

#### Where phase 17 stands

- [x] Step 1: the teaching core was separated from the command line (2026-09-08).
      The logic was buried in the argparse of `app/teach.py` and an interface
      could not call it without copying it. The new module `skills/teaching.py`
      has `temporary_recipe`, `measure` and `write` as separate calls: the
      interface will put the operator's confirmation screen between them, which
      is the second item of the scope. The measurement writes nothing; writing
      is a separate decision.
      `app/teach.py` went down to a thin flag reader and its behaviour did not
      change: the 22 tests of `tests/test_teaching.py` pass unchanged, which was
      the acceptance criterion. For the decision paths of the core there are 11
      new tests (`tests/test_teaching_core.py`) that run without rendering, the
      pattern of `tests/test_panel.py`.
      Measured (same day, `--measure`): 6 holes · 12 rounds · scatter 0.0247 mm ·
      accuracy 0.034 mm mean / 0.136 mm worst · system time 7.1 s.
- [x] Step 2: a vision bug hunt (2026-09-08). All three defects are closed, the
      reasons are in §14:
      (a) A contour touching the edge of the image/mask is now rejected. Measured:
      for a cropped blob the area filter let it pass until 63% of the blob was
      cut off and its centre shifted by 3.36 mm, as much as the whole error
      budget of §3. Solidity gave no protection at all (0.96-0.98), because a cut
      circle is convex too.
      (b) Two dead settings (`thresholding` and the circularity report flag)
      became either read or deleted; the schema check was widened in the
      opposite direction: it is now tested that every key in
      `config/vision.yaml` has a reader in the code.
      (c) A taught recipe can now become part of the scene without being edited by
      hand; missing `simulation:` fields come from the cell defaults in
      `config/cell.yaml`. This was the precondition of step 4 ("open from the
      panel with one key").
      In addition, the never run `search_whole_image_if_missing` branch and the
      nonzero lens distortion path were tied to tests
      (`tests/test_detector_synthetic.py`, does not render, 0.14 s). Distortion
      had so far been tested only with the coefficients at zero; that was the
      first place that would break in phase 15. Measured: at k1 = -0.10, with the
      correction applied 0.16 mm mean / 0.26 worst, ignored 4.00 / 7.71 mm.
      Regression: the numbers did not change. `app/measure_detection.py` is
      exactly the same over 600 detections (0.047 / 0.197 mm, 0 missed);
      `app/scenario.py --rounds 20` is exactly the same (0.0366 / 0.5004 mm, 60/60
      touches, 6.65 s per hole).
      `config/parts/plate_taught.yaml` was stale (it had been taught from the old
      0.24x0.16 plate while the cell uses 0.12x0.08); it was taught again.
- [x] Step 3: the PySide6 teaching window (2026-09-09). A new `ui/` package; Qt
      only lives there, the same rule that `app/panel.py:15` set for cv2. Three
      pages: declaration form → measurement → confirmation + save. The logic that
      decides stays pure in `ui/form.py` and is imported without PySide6 being
      installed; most of its tests run without opening a window.
      It was run end to end (driven without a screen): form → 7.3 s measurement →
      confirmation → `config/parts/<name>.yaml`. No terminal is seen, no flag is
      typed.
      The measurement runs in a separate process, not in a thread, and this is a
      measurement and not a guess: with `QThread` the interface still froze,
      because PyBullet's software renderer does not release the GIL during the
      render. The heartbeat of the event loop (target 10 ms):

          QThread          92 beats · 12 blocks over 100 ms · 6.56 s blocked of 7.2 s
          separate process 727 beats · 0 over 100 ms · 0.00 s blocked

      The second gain: the measurement can now really be cancelled; a running
      thread cannot be killed safely, a process can be terminated.
      The dependency is `PySide6-Essentials`, not `PySide6`: 106 MB against an
      extra 450+ MB of `pyside6-addons` (QtWebEngine, an embedded Chromium, Qt3D,
      Charts, Multimedia). None of them will run on the cell computer. That it
      installs with Python 3.9.6 and opens a QApplication under
      `QT_QPA_PLATFORM=offscreen` was verified before the version was pinned.
      The end to end run caught a bug, and a silent one: when the dropdown was
      sorted alphabetically, the default hole kind became `through`
      (`target: false`), so on a taught plate the arm would go to no hole at all
      and no error would be seen anywhere; the scenario would quietly say "0
      touches". The default and the catalogue were moved to settings and a guard
      test was written.
- [x] Step 4a: one key from the panel (2026-09-09). `config/cell.yaml →
      operator.keys.teach` (`t`). The key is accepted only while the arm is
      stopped (`wait_to_resume`); on the polling path it is ignored, because
      opening a window in the middle of a cycle would leave the operator looking
      at the screen without seeing the arm. Both are tested.
      It opens in the same process, and this was measured and not guessed: on
      macOS the sequence cv2 window → `destroyAllWindows` → Qt `exec()` → cv2
      window again → a second Qt `exec()` was tried and all five worked. A
      separate process would have meant about 2 seconds of opening cost and
      carrying state between the two sides.
      The panel switches to the taught recipe: the detector, the model and the
      scene are renewed together. Without the switch the operator would have had
      to edit `config/cell.yaml` by hand to use the recipe, which is exactly the
      obstacle item 8 is trying to close. It was run end to end: the panel
      started with `drilled_plate_small`, a new recipe was written from the
      teaching window, the panel switched to it and ran a real round with the new
      part: 6 holes found, 5 visited (`hole_0` is a pin), `completed=True`.
      The limit, stated openly: the switch is for that session only.
      `config/cell.yaml` is not changed, because a machine writing the settings
      was rejected in §14 (2026-09-07): it becomes unknown which measurement was
      taken with which settings. When the panel is restarted it returns to the
      part the cell defines.
- [ ] Step 4b: the end to end time measurement of §2 item 8. This measurement
      has not been made yet and cannot be made by software: it needs a person
      measuring a real part with a caliper. An invented number would have
      damaged the document instead of closing the item.
      The measurable half is ready: the interface itself writes the time from
      the opening of the window to the writing of the file into the log
      (`teaching_ui_saved … ui_duration_s=`), so no stopwatch is needed. The
      system's share was measured as 7.3 s.
      The difference measured so far, in its countable part, is this:

          command line   a command of 159 characters · 7 flags · 8 numbers,
                         all in METRES/RADIANS (the operator converts from the caliper)
          interface      9 fields · all in MILLIMETRES/DEGREES · no terminal

      The *(half)* mark of item 8 is removed only if the real measurement comes
      out under 10 minutes. The protocol is in §3.

### Where phase 18 stands

Before phase 18 (demo and delivery) opened, a roadmap came out together with
the guideline: "let us develop the operator interface and the image processing
parts." Three headings: structural vision defects · interface field work ·
proactive gaps.

- [x] PR 0, measurement armour (2026-09-21). The numbers of §3 were not
      protected as much as thought: the accuracy of the detector could degrade
      5-6 times and CI would stay green. The thresholds moved to
      `config/regression.yaml`, the limits were brought closer to what is
      measured (0.30/1.00 → 0.10/0.28 mm), the fit residual got an absolute
      limit for the first time, and `app/measure_detection.py` entered CI.
      Determinism was a precondition and was measured; the macOS ↔ Linux
      difference was measured too and there is none.
- [x] PR 1, operator safety holes (2026-09-21). The row "the operator cannot
      intervene" in §13 had said "closed" for 15 days and was wrong: pause did
      not actually work. Six holes were closed; the tests were run first on the
      old code and failed, which is the proof that they are armour.
- [x] PR 2, surface brightness as a spatial field (2026-09-22). What was fixed
      is not a degradation but the model's assumption: "the plate has the same
      brightness everywhere". At a gradient of 0.4 the deviation went from 2.480
      to 0.121 mm. On an undisturbed scene it is identical at the bit level,
      which proves that the correction is not a shift.
- [ ] PR 3, ratio compression under lighting. Skipped, not cancelled.
      `config/vision.yaml` says "the ratio is preserved even if the lighting
      changes" and the measurement contradicts it. After PR 2 the problem turned
      from "the hole disappears" into "a false blob at saturation", so the
      target has to be measured again. PR 4 prepared the measuring instrument of
      this job (the saturation ratio); PR 3 will pick its threshold from the
      number coming from that screen and not make it up.
- [x] PR 4, the operator sees what the camera sees (2026-09-23). A single
      preview frame before the measurement, the last frame on failure, a
      diagnostic line. The numbers are in §3 ("Preview latency and the process
      limit"), the decisions in §14 (four of them, 2026-09-23). The detector was
      touched and the numbers of §3 did not move at the bit level on either
      path: the `app/measure_detection.py` dump is 243 lines, the `app/teach.py`
      dump is 6 holes + 12 plate poses, and `diff` is empty on both. Tests 448 →
      478.
- [x] PR 5, interface: preventing wrong choices and recovery (2026-09-24). Six
      jobs: a real stop during the measurement · a rejection with no holes
      landing on the frame and not on an empty table · a plate size cross check
      (its input is the `largest_candidate_edges_m` that PR 4 produced) · the end
      of silent overwriting, and a backup · the symmetry warning being visible in
      the drawing · bulk type assignment.

      The stop did not need new infrastructure: `skills/gate.py` had been there
      since phase 11 and the teaching cell was being built without a gate. The
      numbers are in §3 ("Stop latency"), the decisions in §14 (2026-09-24). The
      core was touched and the numbers of §3 did not move at the bit level on
      either path: the `app/measure_detection.py` dump is 243 lines, the
      `app/teach.py` dump is 27 lines, and `diff` is empty on both; the
      robustness breaking points are 7/7 the same. Tests 478 → 548.
- [x] PR 6, infrastructure and recording (2026-09-25). Five jobs: a persistent
      log file · hole candidates dropped silently · timeout semantics · file path
      safety · test infrastructure (conftest/marker/lint). 6c (two separate arm
      connections) and 6d (the scale being a single scalar, measure first) did
      not enter this round.

      Two items grew while planning and both were found by measurement. (1) The
      log file alone was not enough: because the measurement process is born with
      `spawn`, it does not inherit the log setup, and all the INFO telemetry of a
      measurement run from the teaching window was dropped. (2) The detector has
      four elimination gates, the roadmap counted one of them; three were silent,
      and the fourth was written at DEBUG so it was never printed at the INFO
      setting.

      One item shrank: `--name ../cell` is no longer "silent overwriting"; the
      protection of PR 5 had narrowed the hole and the remaining part was closed.

      The decisions are in §14 (seven of them, 2026-09-25), the log architecture
      in §12. The detector and 33 files were touched, and the numbers of §3 did
      not move at the bit level: the `app/measure_detection.py` dump is 243
      lines, `diff` is empty. Tests 548 → 577; `pytest -m "not heavy"` is 440
      tests in 11.3 s (the full suite 64.5 s).

### Old numbering

The old phase 0-8 ordering (phase 2 electronics, phase 5 image processing, phase 8 interface) was removed. It had been laid out for five people working in parallel and the order of the work actually done did not match it: image processing finished, and electronics was never started. The forward looking "phase N" references in other parts of the document were updated to the new table. The references in the §14 decision ledger were left untouched because they are records; the numbers there point to the old scheme.

Second shift, 2026-09-07: the teaching interface stepped in as phase 17 and
demo/delivery moved from 17 to 18. The same rule holds here: the records in §14
were left untouched, so the wording "phase 17 (demo)" in the record dated
2026-09-05 points to the numbering of that day; its counterpart today is phase 18.

### The seven documents of phase 0

| # | Document | Where | Status |
|---|---|---|---|
| 1 | Specification (reach, payload, precision, cycle) | §5 "Arm specification" | ☑ (2026-09-05, phase 8) |
| 2 | URDF (joint axes, links, limits) | `urdf/arm.urdf`, generated from `config/arm_design.yaml` | ☑ (2026-09-05, phase 8) |
| 3 | Driver interface | §4 "Interfaces" + `driver/` | ☑ |
| 4 | Communication protocol | n/a | ☐ phase 14 |
| 5 | Coordinate systems and units | §4 "Coordinate frames" | ☑ |
| 6 | Settings file format | §4 "Configuration" + `config/` | ☑ |
| 7 | Log format | defined in the header of `common/log.py`, not in the document | ◐ |

Phase 0 did not go as planned and it was right that it did not. The rule "produce seven documents before writing code" makes sense in a team of five waiting for each other's interfaces: there the document is a contract between people. With one person the other side of the contract does not exist; the interfaces were documented as they were written (§4) and pinned by tests. Documents 1 and 2 had stayed open because they needed a hardware decision, and they were written when that decision was made in phase 8, not because document discipline had loosened. The only remaining open document (4, the communication protocol) waits for the board of phase 14.

Documents 1 and 2 closed on the same day and the order mattered: first the URDF was generated, then the specification was written from it by measuring. Had it been the other way round, the specification would have been a wish list; as it is, behind every row there is a measurement that can be run.

### Next work

PHASE 8 CLOSED: 2026-09-05. All six items are done:

- [x] The three numbers in the specification were set: plate 240×160, hole diameter and acceptable deviation (budget 3.0 mm, §3)
- [x] The specification was written: reach, payload, precision, cycle time, in §5 "Arm specification". Today's measurements entered as a starting point, not as a target
- [x] `urdf/` was filled: a ready made model was not chosen, our own arm is generated from `config/arm_design.yaml` (`kinematics/generate_urdf.py`)
- [x] The flange/TCP fix: the IK acceptance check now looks at the TCP; the structural ceiling of 2.2 mm is gone
- [x] All the §3 measurements were run again with the new URDF, and a new row was added to the tables (the old ones stay)
- [x] PR #1 was merged (merge commit `19874b6`)

Two gaps found afterwards and closed. `config/robot.yaml`,
`config/arm_design.yaml`, `kinematics/generate_urdf.py` and the header of the
generated URDF itself, four places, said "tests/test_urdf.py checks that it does
not drift" and "tests/test_design.py checks that it produces the same numbers".
Neither test existed. So the basis of the claim "the URDF is not written by
hand, the derived number does not drift" had never been written. They were
written (11 tests); both passed on the first run, so the claim was true, only it
was not being verified.

### Next work (before phase 11)

PHASE 10 CLOSED: 2026-09-06. All five steps are done:

- [x] Step 0: the collision margins were measured (100 rounds, 552,738 samples) and it was shown by number that the joint limits are not a safety mechanism (42.1%)
- [x] Step 1: the design rule of the plate placement envelope was tied to a test (margin 0.168 mm)
- [x] Step 1c: the camera bracket entered the URDF; the J2 torque was measured again with the bracket (§5)
- [x] Step 2: `kinematics/collision.py`, a portable model, false clears 0
- [x] Step 3: the guard is in the `skills/` layer, `collision_risk` + the damping budget

The main finding of phase 10 was not in its plan: when the mass of the camera
bracket was added the task broke and the cause was assumed to be torque; when
measured it turned out to be a permanent contact between the robot and the
table it is bolted to. Once fixed, the primary metric of §3 improved 7 times and
the conclusion "the arm dominates the deviation" was refuted (§3 below).

TWO EXTRAS OF THE PHASE 10 CLOSING WERE CLOSED: 2026-09-06:

- [x] The torque lower bound of §5 was measured again (`app/measure_dynamic_torque.py`, a new tool): the mechanism stands, but the results "a knee at 3.5 Nm" and "0.897 mm irreducible floor" were refuted. §5 was rewritten accordingly
- [x] The numbers of §5 and the README were brought level with §3; it was found that the row "vertical deepest pressing 3.124 → 0.810 mm" compared a MEAN with a DEEPEST, and it was measured again at equal length (§3)

- [x] Phase 11: operator interface / control panel, finished 2026-09-06 (closing above)

### Next work (before phase 12)

- [ ] The cycle time target is set, together with the specification of the first real job. (2026-09-09: the field is no longer empty but it is not a target either: a 7.5 s/hole regression limit was set and it is guarded in CI; it catches degradation and does not replace a target.)
- [x] ~~"Retry" is written for the recoverable class of §4~~ 2026-09-09: `scenario.max_auto_attempts` (default 1), a counter separate from the operator's allowance. §3 was run again and the numbers did not change: in today's run no recoverable error occurs, so the path is not triggered. Pinned by a test.
- [ ] Phase 12: mechanics: choosing a ready made model, printing, assembly. The software order is over; from here on it is shipping, print time and rework (§10 intro)

### Phase 12: where we stand (2026-09-07)

Step 0 (software, before spending money) is DONE. Its purpose was to produce the
table that buys the motor; all three were measured and no setting was changed:
the 20 round measurement of §3 stayed exactly the same after every step
(`0.0366 / 0.5004 / 22.25`).

- [x] 0a, where the motor sits entered the model. The payload table of §5 was measuring a mounting that the "Mechanics" section of §5 forbids. Moving only the J3 motor to the shoulder raises the J2 margin from 0.888 to 1.086 (`--motor-placement`)
- [x] 0b, the drive is derived, not two independent hand-written numbers. From the motor + the per-joint reduction; the URDF stayed exactly the same
- [x] 0c, the ratio sweep. 12:1 → overshoot 0.505 mm, cycle +2.9% · 16:1 → 0.122 mm, +11%. Up to 24:1 the scan error is 0: the feared speed cost did not come as a failure
- [x] 0d, the §3 regression was run and compared after every step

The main finding of step 0 was not in its plan: a quarter of the torque crisis
was a modelling error and the rest can close without buying a new motor. The
question entering phase 13 is no longer "which motor do we buy" but "which ratio
can we package", and that is a question for CAD.

Next is step 1: learning CAD + the J2 module (Fusion 360 education edition).
Four measurements and the acceptance criteria: torsional stiffness ≥ 1700
Nm/rad · backlash ≤ 0.076° · motor ≤ 60 °C when holding for 30 min · bending of
the printed section (to be compared with the computed 0.17 mm).

~~The only remaining work in software is phase 17 (the teaching interface)~~
and because it is above the hardware independence boundary, phases 12-16 do not
break it; its place is right before delivery (the reasoning is above).

Status of 2026-09-09: three of the four steps of phase 17 and the key half of the
fourth are done; the retry gap of §4 and the cycle time field of §3 are closed
too. The only remaining work in software is the only work that cannot be done with
software: the end to end time measurement of §2 item 8 (step 4b); a person
measuring a real part with a caliper is needed. The protocol is in §3, and the
interface logs the time itself.

---

## 11. Work areas and safeguards

There is no role table: the project is developed by a single maintainer and there is nobody to hand tasks to. In its place stands how much of each of the same six areas is finished, because with one person the area list is not a task split but a learning order.

| Area | Counterpart in this project | Status |
|---|---|---|
| Kinematics | FK/IK, calibration, measurement tools | Written and measured (phases 1, 5) |
| Image processing | Detection, model fitting, hand-eye calibration | Written and measured (phases 2, 5) |
| Integration | Interface compatibility, tests, CI | Ongoing, 326 tests (phase 4) |
| Application / operator interface | Control panel, state, intervention, session routine | ☑ Finished 2026-09-06, `app/panel.py` (phase 11) |
| Mechanics | Ready made model, printing, assembly, URDF | URDF and specification finished (phase 8); printing and assembly not started (phase 12) |
| Electronics | Board, wiring, power, safety chain | Not started (phase 13) |
| Embedded | MCU firmware, motion control, protocol | Not started (phase 14) |

The order is no accident, it is the order of §10: the finished ones are the software on both sides of the hardware independence boundary, the unstarted ones are the hardware side. The one row in between is the operator interface, which is in the diagram of §4 and was half done in the code.

### Three things a team provides and what replaces them

| What a team has | What is missing | What replaces it |
|---|---|---|
| A second pair of eyes looks at the PR | An independent mind catching mistakes | CI + regression tests; the rule of running on a clean clone (§14, 2026-09-04) |
| A third machine refutes "it works for me" | Environment blindness | CI runs on Ubuntu. Passing locally does not count as evidence; the camera freeze was caught exactly this way |
| A weekly meeting asks about progress from outside | Being unable to audit oneself | At the end of every phase the measurements of §3 are run again; if a number dropped, the discussion is over |

These substitutes are not equivalent. CI catches a bug and does not catch a wrong interpretation. So far two numbers in §3 were interpreted wrongly, and they were refuted only when a check run was made. In a team it was more likely that someone would ask. The countermeasure was turned into a rule: run a check run when making a comparison (§12).

The decisions ledger (§14) and the regression tests take the place of knowledge transfer inside a team: a person who does not remember their own decision three months later is no different from a new team member. Everything that is learned is carried into the document and into tests; `main` always works, every decision stands with its reasoning in the ledger and every number can be reproduced.

---

## 12. Working rules

### Code

- A single repository, and the `main` branch always works
- Every piece of work is merged on its own branch with a PR. There is no second person to review; instead nothing is merged without green CI (§11)
- `print` is not used; structured logs are written (timestamp, process id, event kind, data)
- There are no numeric constants in code, all of them are in settings files
- When a new interface implementation is added, the existing interface is not changed
- Tests run fast with `pytest -m "not heavy"` (440 tests, 11.3 s); the full suite is 577 tests, 64.5 s
- `ruff check .` is a CI gate and runs before the tests

Where the log lives (phase 18 PR 6f). `logs/<date>.log` is a single file per day, in the repository root and in .gitignore. The window and the measurement process write to the same file; which line belongs to whom is read from the `pid=` field on the line. The retention time is `config/cell.yaml` → `log.file.retention_days` (30 days), and files past it are deleted at start up.

When looking at a fault in the field the order is: open `logs/<that day>.log`, search for `hole_filtering` lines (they say, one line per frame, at which gate the hole candidates were eliminated), then look at the `teaching_*` and `measurement_*` events. Every line has the form `key=value`, so a number can be pulled out with `grep -o`.

Logging is set up in a separate process. A process born with `multiprocessing` "spawn" does not inherit the logging state of the main process: the root logger has no handler, Python's `lastResort` takes over, and INFO/DEBUG are never printed. Anyone who writes a new child process has to call `log.setup(...)` on the first line.

### Regular review

The counterpart of a meeting with one person. Once a week, 30 minutes, a fixed day, and in writing, because what is said to oneself leaves no record:

- What finished last week, what is there this week, where it got stuck
- The status column of §10 is updated
- If a stuck job takes more than three days, the approach is changed: a fourth day on the same path means the question that nobody in a team asked

### Recording

- At the end of every phase a video is shot (a phone is enough)
- Every measurement is written into a table
- How many hours were spent in every phase is recorded: this will be the pricing basis of a second offer, and the real multiplier of the full time assumption in §10 will come from here
- A check run is made when making a comparison. A difference from a single run may be noise even if it looks backed by numbers; it happened twice in §3

### Definition: when a job counts as done

1. The acceptance test passed
2. The settings files were updated
3. Its documentation was written
4. It entered the repository and works on `main`
5. It ran on a clean clone and in CI; "it works for me" does not count as done

---

## 13. Risks

| Risk | Countermeasure | When live |
|---|---|---|
| Gravity sag | A J2 balancer, motors at the base. Measured on 2026-09-07: having the motors close to the base is not polish, it is the very thing that raises the margin from 0.888 to 1.086-1.582 (§5). The real job of the balancer is not the peak torque but the continuous holding current, which is the thermal row below | Phase 12 |
| Thermal deformation | PETG/ABS, a motor bracket in metal contact, a current limit. Not measured yet and one of the acceptance criteria of phase 12 step 1: the housing temperature of a motor holding the worst pose for 30 min ≤ 60 °C (the Tg of PETG is about 80 °C). A gravity balancer and a high reduction both lower this number | Phase 12 |
| Backlash accumulation | Belt reduction, measurement with an output encoder. Tied to a number on 2026-09-07: since the TCP lever is 0.376 m, setting aside 0.5 mm of the 3.0 mm budget for J2 means backlash ≤ 0.076° and torsional stiffness ≥ 1700 Nm/rad. Cheap planetary reducers have a backlash of 0.5-1.5°, 7-20 times the limit; the belt decision of §5 was tied to a number for the first time | Phase 12, 16 |
| Cable fatigue | Chain/spiral, service cycle, connector | Phase 13 |
| Scope creep | Nothing outside the specification is done | Continuous |
| Integration time | Kept as a separate phase in the calendar, not cut | Phase 15 |
| Simulation-reality gap | Parameters are written back from real measurement into the model. In a serial order this gap opens all at once and at the very end (§10) | Phase 15-16 |
| The project stops if the one person stops (bus factor 1) | There is no insurance, only damage reduction: `main` always works, decisions are in the ledger with reasons, measurements can be reproduced (§11) | Continuous |
| The durations of the hardware phases were not measured | Marked as estimates; at the first real number the table of §10 is updated | Phase 12-14 |
| ~~The operator cannot intervene~~ closed on 2026-09-06, REOPENED and closed again on 2026-09-21 | `app/panel.py`: stop/continue in the middle of a motion, the operator is asked on an intervention class error, and the session start calibration check runs. The cost of the gate was measured (0.0004% of the run); the delay between the key and the arm stopping is as much as `poll_interval_s`. It does not replace the hardware emergency stop, which is still in phase 13. CORRECTION 2026-09-21: this row had said "closed" since 2026-09-06 and was wrong: pausing did not actually work (`wait_to_resume` left with RESUME about 30 ms later without waiting for a key, details in §4). The gap stayed unseen for 15 days because the panel tests used a fake gate instead of the real one. It is now protected by tests that imitate the real `cv2.waitKey` behaviour (-1) | ☑ Phase 11, fix phase 18 |
| ~~The operator cannot see why the measurement failed~~ CLOSED 2026-09-23 | When a measurement failed the teaching interface only wrote a reason code (`no_plate`) and went back to the form: it did not say whether the framing, the light or the declaration was wrong, and the only way to learn was to run the 7.2 second measurement again. The risk was written in `ui/form.py:17-19` but had never made it into §13. Phase 18 PR 4: a single preview frame before the measurement, the last frame on failure, and a diagnostic line (surface brightness · saturation · mm/pixel). Verified end to end: on a wrong declaration the screen says the real size of the contour it found | ☑ Phase 18 |
| ~~The teaching measurement cannot be stopped~~ CLOSED 2026-09-24 | The teaching cell was built without a `gate` → `AutoGate` → for 3 poses / 12 frames / about 7 s the operator had no key. The only way out was `process.terminate()`: a SIGTERM in the middle of a PyBullet call and a dead arm connection. The stop that works in the panel (phase 11) had never been wired into the teaching path. Phase 18 PR 5: a soft stop with `FlagGate`: the arm stops in the motion/frame loop, the connection stays alive, and the result returns `stopped_by_operator`; if there is no answer it escalates to `terminate()`. The latency was measured: 0.052-0.498 s, the upper bound being the render of one frame. It does not replace the hardware emergency stop | ☑ Phase 18 |
| ~~A taught recipe is silently written over an existing one~~ CLOSED 2026-09-24 | `skills/teaching.write()` overwrote without asking for confirmation. The concrete damage: an operator typing `plate` as the name deleted `config/parts/plate.yaml`, the file the scenario refers to and one with a `simulation` section that teaching does not produce; `app/scenario.py` would never run again and the cause would not be visible. Phase 18 PR 5: the protection is in the core (not in the presentation, because three parties write), the default is strict, and before overwriting a `<name>.yaml.backup` is made. The interface warns while the name is being typed and Save does not write on the first click; the command line asks for `--overwrite` and makes the check before the measurement | ☑ Phase 18 |
| ~~The plate size declaration is never cross checked~~ CLOSED 2026-09-24 | There was a cross check for the diameter (`max_diameter_difference_mm`), none for the plate size. The risk had been written in `ui/form.py:16-19` since 2026-09-09: if 12 is typed instead of 0.12, "the reason is never explained to the operator." Phase 18 PR 5: `cross_check_size` compares the declaration with the largest contour found in the frame and names a decimal shift by name. The third branch is at least as valuable: if the sizes agree it rules the declaration out and sends the operator to the framing/light | ☑ Phase 18 |
| Foreign object, a sliding plate, motor stall | The collision guard (phase 10) does not prevent these and does not claim to: a pre-motion check knows only the world it models. The safety net is current/force measurement (§5 electronics specification) and the servo loop in the MCU | Phase 13-14 |
| The tip presses into the plate and the reason is the torque of J2 | Measured again (2026-09-06): at today's 2.0 Nm the deepest overshoot is 3.571 mm, the whole of the 3.0 mm budget. As the torque ceiling rises it falls monotonically and there is no knee, so it is not something to close with software. The binding decision is the choice of motor and reduction in phases 12/13 (§5) | Phase 12-13 |
| The worst case of the deviation is 17 times larger than the mean | Measured on 2026-09-06 and the cause was not found: when the bolted contact was fixed the mean fell from 0.359 to 0.032 mm while the worst stayed at 0.598 → 0.555 mm. What makes the tail is a separate mechanism (§3) | Open question |

### Safety: not negotiable

- A hardware emergency stop is mandatory, independent of software
- Nobody is in the workspace during tests
- The motor current limit is set
- No cheap/uncertified solution is sought for protecting people

When an accident happens an uncertified solution finishes the company.

---

## 14. Decision ledger

The decisions made and their reasons. If a decision changes, the old one is not deleted, it is struck through and the new one is written below it: the answer to the question "why did we do it like this" three months later stays here.

| Date | Decision | Reasoning | Why the alternative was not chosen |
|---|---|---|---|
| | 5 axes, not 6 | Enough for the application, low calibration load | A 6th axis can be added later |
| | Belt reduction | Low backlash, cheap, moves the motor to the base | A printed reducer wears out in plastic |
| | Python (upper layer) | Fast iteration; the time goes into the arm's motion | The gain of C++ is too small to measure |
| | PyBullet, not ROS 2 | A fast start for a team starting from zero | ROS 2 will be evaluated in phase 3 |
| | No Docker | The simulator opens a GUI, the setup load is heavy | It will be used at CI and delivery |
| | Screws are not tightened | The capability we sell is finding positions; the demo is endlessly repeatable | Tightening in a later phase |
| 2026-08-17 | Python 3.9 (development environment) | pybullet 3.2.7 finds no ready wheel on macOS and is built from source; it does not build with the C-API of 3.14. The build needs `CFLAGS="-Dfdopen=fdopen"` | 3.14 was tried, the build failed. When the robot computer is Ubuntu 24.04 the version will be evaluated again |
| 2026-08-17 | The `common/` package | Settings reading, logging and the driver factory sit below both sim and app; if put in app/ the layer direction would reverse | Each module reading its own YAML meant repetition and a scattered log setup |
| 2026-08-17 | Camera extrinsics in the interface | If the detector is to return world coordinates it has to know the camera pose; it goes into the interface before a second application is written (§12) | Adding it later would have meant changing the existing interface |
| 2026-09-04 | The repository was put under git | 169 tests, a team of five and a calendar of 8-9 months were proceeding without version control; it is the precondition of §8 step 7 (CI) | Pushing to a remote repository was left as a separate decision |
| 2026-09-04 | FK/IK was opened to the interface (`forward_kinematics`, `inverse_kinematics`, `joint_limits_rad`) | §8 step 2 is an acceptance test and has to run on the real arm too. Had the measurement tool reached into the private methods of the sim, the test would not have carried over to hardware (the architecture criterion of §4) | Having the tool call `_inverse_kinematics` directly was quick but single use; no new math was written on the sim side, the existing was opened |
| 2026-09-04 | A pure IK query does not disturb the driver state and prints no ERROR log | `_inverse_kinematics` set the state to ERROR when there was no solution; the 1000 round sweep would have continued with a broken driver after the first unsolvable pose, and hundreds of false error lines would have drowned the real faults in noise. The diagnosis of the query is inside the exception | The behaviour in a motion attempt was kept exactly (`motion_attempt=True`); calling it a "fault" was wrong in a query where the arm does not move |
| 2026-09-04 | The repository was opened on GitHub as private | §1 defines what comes out of the project as "what will be shown to a customer, a grant, an investor"; PROJECT.md is in effect a strategy document (sales thesis, calendar, risks). With commercial intent, publishing the thesis from the start is unnecessary | Opening publicly would have given portfolio value but an opened repository cannot be taken back: it is copied and cached. Opening later is always free |
| 2026-09-04 | The commit e-mail was changed to a noreply address BEFORE the push | Six commits carried a personal address and it would have entered the history permanently. Fixing after the push changes all commit hashes; if a team cloned it, everyone's history diverges. Doing it before anyone clones is free | `filter-branch` is counted as deprecated but ships with git and preserves dates for 6 commits; `--reset-author` would have overwritten the dates too |
| 2026-09-04 | No license file was added | Code without a license is "all rights reserved" by default, which is consistent with the commercial intent in §1 | MIT/Apache can be added later; a granted license cannot be taken back |
| 2026-09-04 | Distortion correction was added now | `Intrinsics` carried the coefficients but the projection was pure pinhole; in simulation the coefficients are zero so the error was invisible. On a real lens it eats the whole budget at best (§3) | Adding it when the hardware arrives would have meant asking "is the calibration wrong, is the lens bad, is the code missing" all at once on that day |
| 2026-09-04 | Calibration files are under `config/calib/` and do not enter the repository | Recipe files are design and are the same on every machine; calibration is the measurement of that camera, that lens, that mounting. If mixed, one leaks into another's repository | Putting it in `config/` was simple but meant writing two different things in the same place |
| 2026-09-04 | The hand-eye solver (Tsai-Lenz) was written by hand | OpenCV 5.0's Python bindings have no `cv2.calibrateHandEye` (the constants are there, the function was removed); scipy is not a dependency. It was verified to machine precision on synthetic data | Lowering the pinned opencv version was a decision affecting the whole project and contradicted the version pinning principle of §6 |
| 2026-09-04 | Tests must not depend on the EXISTENCE of a calibration file | `config/calib/` is in .gitignore; with the file present the hand-eye error is 0.778 mm, without it 0.547 mm. The test gives the intrinsics explicitly | Testing the production path was tempting, but a test that gives a different result on a clean clone is not a test |
| 2026-09-04 | The acceptance thresholds were written AFTER the measurement | Putting the threshold first and then fitting the measurement to it is circular. The job of the thresholds is not to say "is the solver good" but to catch degradation | The structural ceiling (2.2 mm) could have been used as a threshold but would not have caught a degradation from 1.28 mm to 2.0 mm |
| 2026-09-05 | The calendar of §10 and the roles of §11 were rewritten for a single person | The document assumed a team of five and parallel phases; neither is real. A wrong calendar does not only give wrong dates, it imposes a wrong order: the old table put electronics (phase 2) before image processing (phase 5) because in a team those two jobs would run in parallel. With one person the order is serial, and the work actually done did not fit the old numbering either: image processing finished, electronics was not started | Leaving the document as it was and saying "everyone knows it is one person anyway" was the cheapest choice; but §10 is the single reference for the calendar and the order of work and will be looked at in six months. Keeping the phase 0-8 numbering could also have been tried, but it would have made the team ordering permanent |
| 2026-09-05 | The operator interface became a separate numbered phase (phase 11), before phase 15 | In §10 written the same day the interface was absent: phase 7 said "operator screen ☑", §6 said "if needed", and the rest was buried in phase 17 (demo). Yet `app/screen.py` is read only, its only input path is the quit key. What was missing was not polish but work the document promised in four places and did not write: the §4 interface layer, the §4 state machine being visible to the operator, the §4 class "needs intervention → ask the operator", and the §9 session start calibration check. That it finishes before the real driver (phase 15) is a safety condition: a software `stop()` exists in the driver and there is no key for the operator to press | The next job could have been done right away (before phase 8). Measured and rejected: today's scan poses ask for 0.831-0.929 m of reach from the base, while the small machine we decided to build has 0.34 m, 2.7 times. Every number shown in the panel would have been the number of a KUKA iiwa we will not build. Because the interface is above the hardware independence boundary of §4, waiting costs it nothing |
| 2026-08-17 | Ray-plane intersection for pixel→world | There is no depth in a real cheap USB camera; a method that works in sim has to work in reality too | The depth buffer is specific to simulation and does not carry over to reality |
| 2026-08-22 | The principal point comes from settings, not from the ideal centre | The render was measured to be a full pixel off vertically relative to the model (du=0.00, dv=-0.99; an off by one in the flipping of the OpenGL row order). When the correction was applied in the camera the detection deviation fell from 0.78 mm to 0.082 mm | Compensating the offset in the detector hides the cause and would be repeated in every new detector |
| 2026-08-22 | ~~Hole positions are not derived from the plate contour~~ ~~The plate is 6 mm thick; at an oblique view its side wall enters the silhouette and pushes the contour about 3 mm outward (measured)~~ | The reasoning was refuted: that 3 mm was a z difference, the contour bias is 0.008 mm (§3). A hole position derived from the contour was measured: 0.009 mm, better than direct detection | |
| 2026-08-22 | Hole positions are derived by fitting to the model; the contour remains only a search mask | The contour gives position but not identity: the 240x160 rectangle is symmetric under 180° and cannot answer "is this hole a pin or a screw". Fitting gives identity and also a √n gain (0.078 → 0.039 mm), and catches a missing hole and a wrong part for free | Using the contour in the measurement would have worked in sim, but real edge detection (chamfer, reflection, shadow, partial occlusion) is not modelled in sim, the trap that §8 warns about. And the identity problem would not have been solved at all |
| 2026-08-22 | Identity comes from the model; the detector does not know identity | A pin hole and a screw hole are optically the same; the distinction is product knowledge. Embedding product knowledge into image code is the pattern §4 forbids: the detector gets forked for the second customer | Teaching the detector the hole type would have meant retuning the detector for every new part |
| 2026-08-22 | The hypothesis score is no longer RMS but inlier voting | RMS listens to all points equally: a single false blob (reflection, burr) pulls the solution toward itself and spoils the angle. An outlier cannot contribute to a vote count. Pinned by a test (`test_false_blob_does_not_break_solution`) | The first design was RMS; it was seen to collapse in the false blob scenario and changed |
| 2026-08-22 | `cv2.estimateAffinePartial2D` is not used in production | (a) It does not solve the matching: it wants matched pairs in order, and our main problem is "which blob is which hole". (b) 4 DOF: it frees the scale, and a 1% scale deviation on a 144 mm half diagonal hides a 1.44 mm error, while for us a scale deviation is an error signal. (c) With 7 points all 21 hypotheses can be counted, so random sampling has no advantage. (d) It is not deterministic | It stays in the tests as a verifier: our own closed form is checked against cv2 for the same result (`test_solution_matches_opencv`) |
| 2026-08-22 | The symmetry ambiguity is broken with an orientation prior, the part is not made to have a hole/chamfer | The grid and the contour of this plate both coincide under a 180° rotation; if the part is physically symmetric the camera sees it symmetric, and there is no solution from the image. But the feed direction on the belt is known (±0.5 rad) and the twin solution falls outside that range and is eliminated | A poka-yoke hole was considered: on a real line an engineer does not want a hole that affects strength/mould cost. Breaking it with contour corners was not tried either, because the rectangular contour is symmetric too and would have added zero information |
| 2026-08-23 | Tip offset 0.02 → 0.06 m | The arm could NOT descend to the hole mouth: the linear descent stuck at z=0.326 and timed out. The cause is not collision (contact points 0), it is the limit of the arm's workspace: the robot base is on the floor, the table is 30 cm high, and the flange cannot go below about 0.346. Measured: 0.02 fails, 0.06/0.10/0.15 work. It has a physical counterpart: a screwdriver/pin will be on the real tip | 0.10 and 0.15 allow a more comfortable descent but narrow the workspace: at 0.10 the demo pose `above_hole` became unreachable and two driver tests failed. The real fix is elsewhere: the constraint is created by the cell placement (§8 step 4 still open); in a real cell the robot is mounted on a pedestal |
| 2026-08-23 | The camera was moved 6 cm behind the tip, the scan poses were lowered by the same amount | When the tip offset grew, the arm had to reach 6 cm further for the same view and `scan_side` became unreachable (IK deviation 0.0012 m > the 0.0010 limit). Since the camera stayed exactly where it was in the world, the view geometry, scale and edge margin did not change, so the detection measurements stay comparable | Only lowering the scan poses changes the field of view and the holes could have left the frame (the edge margin note in cell.yaml). Loosening the IK acceptance distance would have lowered measurement quality |
| 2026-08-23 | The skill layer is a separate package (`skills/`) | It was in the layer diagram of §4 and absent from the repository structure of §7. Application code no longer sees the driver at all: the loop "go to the pose, wait, poll the state, recover if there is an error" closed into here | If put in app/ the layer direction would reverse: skills sit above the kinematics and below the application |
| 2026-08-23 | Skills do not throw exceptions, they return a result object | A hole failing is normal in industry, not exceptional: the arm skips, counts and continues. An exception drowns the caller in try/except and leaves "how many holes were skipped and why" unanswered (§2 item 7 wants this on the screen) | The error behaviour can still be chosen in the recipe: `skip_and_continue` \| `stop` |
| 2026-08-23 | The scenario loop is in the skill, not in the recipe | The moment a loop/condition/variable enters the recipe, YAML turns into a programming language and the claim "a scenario is a recipe, not code" (§4) collapses. The recipe says "tour the targets"; how many targets there are and what happens if one drops is the knowledge of the skill | A `for` like construct in the recipe was considered; in the second customer the person writing the recipe should not need to be a programmer |
| 2026-08-23 | Descent and lift are linear, the approach is free | On a free path the tip can pass over the plate or through the hole. At the approach height there is no such risk, and there a free path is faster | Making everything linear would have lengthened the cycle time needlessly |
| 2026-08-23 | The tip yaw is computed, it does not come from settings | Inverse kinematics is a local solver; if the yaw is not aligned with the reach direction of the arm the wrist hits its limit and no solution is found (measured, the note in cell.yaml). demo.py wrote it by hand for every pose; since the targets now come from the image, writing by hand is no longer possible | Roll/pitch stayed in settings: the flat plate assumption stays visible in the settings, and for a tilted part it will be derived from the hole axis |
| 2026-08-22 | Without a prior the matcher reports the ambiguity, it does not guess | A wrong identity is INVISIBLE in the deviation measure: the arm goes to the neighbouring hole and the detection still comes out "close". A silent wrong is more expensive than a loud stop | "Pick the most probable solution" could have been said; on a symmetric part the two solutions are exactly equal, so this would be tossing a coin |
| 2026-09-04 | The part recipe was split in two, `part.*` / `simulation.*` | Teaching mode PRODUCES a recipe; it cannot fill in a field the operator cannot measure with a caliper. The test of the split is: "in the real cell, who gives this number?" Before the split the detector read from the same tree as the colour/mass section; now it reads only four physical fields (size, diameter, depth, protrusion) | Leaving it in one tree and saying "do not read the sim fields" would have been an unwritten rule; now `tests/test_detector.py` checks it from the source tree |
| 2026-09-04 | The working surface height moved from the part to the cell | The same plate can be put on a table of another height: the surface is knowledge of the cell, not of the part. The number was already the same as the top surface of the table box in `cell.yaml`, so it stood in two places | The unavoidable duality (one an explicit value, one derived from the table geometry) was tied with a test: if they drift apart nothing blows up, the detector cuts with the wrong plane and all positions shift silently |

| 2026-09-04 | The name of a taught hole does not carry the type (`hole_0`, not `screw_0`) | The name is the matching identity, while the type is information declared afterwards that can change. If the name carried the type, when the operator marked a hole as a pin its name would change too and the identity would break; besides, the flag where the type is declared (`--kind <name>=<type>`) uses that name | The `screw_0_0` / `pin_0_0` pattern of hand written recipes could have been kept, but there the type is known from the start; in teaching it is not |
| 2026-09-04 | The measurement finds the real hole by position, not by name | Name matching required the recipe to use the same names as the scene. In the taught recipe the names are `hole_N`, in the scene `screw_0_0`: they are NOT EXPECTED to match, teaching does not know the internal names of the scene. With name matching this looked like "no hole was descended to": the arm had in fact descended into all three holes and the measurement could not recognise them | Having teaching be given the names of the scene would have put measurement knowledge into the decision path, the pattern §4 forbids |
| 2026-09-04 | In teaching clustering the threshold is applied against a fixed anchor, not a running mean | A running mean shifts the acceptance radius of the cluster as members join: the same three measurements arriving in a different order cluster differently. Measured: in the sequence 0.070/0.072/0.068 a single hole was split into three clusters | The anchor is a noisy first measurement but the scatter is 0.084 mm and the threshold 3 mm: a margin of 37 times. What matters is that the behaviour is independent of order. The limit is written: if the scatter exceeds half the threshold, no single pass clustering can be independent of order |
| 2026-09-04 | The operator screen is an OpenCV window, not FastAPI | §6 foresaw FastAPI + a browser for phase 8. cv2 is already installed and app/demo.py carries the window pattern; FastAPI + uvicorn + HTML/JS + a live image stream, in a single person project, is time spent around the goal and not on the goal itself. The screen DATA was kept in a layer apart from the presentation (`skills/summary.py`), so if the day of FastAPI comes only a new presentation is written | A terminal table was the cheapest but §2 item 7 says "shows on the screen" and it does not allow watching what is happening in a live cycle |
| 2026-09-04 | The screen shows only numbers that can also be obtained in the real cell | The total deviation that app/scenario.py measures (tip ↔ the REAL centre of the hole) comes from sim/scene.py; in the real cell that number does not exist. The deviation on the screen is the difference between the commanded target and the reached tip (the arm component) and on the real arm it is measured with joint feedback too | Showing the total deviation would have produced a screen that looks full in simulation and half empty in the real cell. `tests/test_screen.py` checks it from the source tree: the summary and drawing layers cannot depend on the `sim` package |
| 2026-09-04 | The cycle was moved out to `skills/cycle.py` | The measurement tool (the scenario) and the operator screen run the SAME cycle. Had it been written twice, when one changed and the other was forgotten the screen and the report would silently diverge: the operator sees one thing and the measurement says another | Having the screen call scenario.py was considered but that one takes measurements and looks at the real hole positions; it does not work in a real cell |
| 2026-09-04 | `ScanResult` carries the frame and the camera pose | The frame is the INPUT of the decision: "what did the system look at when it said this". When the deviation grows it is the first place to look. The pose must belong to the same instant as the frame: had the camera been asked later the arm would long have been elsewhere and all the signs would shift | Having the screen take the frame itself could have been tried, but by the end of the round the arm has returned to its start posture; that frame is not the image in which the decision was made |
| 2026-09-04 | The tool file is `app/screen.py`, not `app/operator.py` | When a script is run directly its own folder goes to the front of `sys.path` and `app/operator.py` shadows the standard library's `operator` module: the interpreter crashes while still loading `argparse` (`re` → `enum` → `operator`). The name of the settings section stayed `operator`, there is no clash there | It would have worked with `python -m app.operator`, but tools are called in the repository as `python app/<name>.py` and the README says so |
| 2026-09-05 | The camera was taken OUT of the flange: offset `[0, 0, -0.06]` → `[0.10, 0, -0.06]` | In the old offset the camera was exactly on the flange face, that is inside the wrist body. In a real cell no camera can be mounted there; the only thing that can stand inside metal is a point in software. The 20 minute freeze in CI came from here too: TinyRenderer locks up in `getCameraImage` when the camera is inside a link mesh. The radius was measured (the camera body was modelled as a 29x29x55 mm box and its closest distance to the arm was swept): −28.4 mm at 40 mm, +16.2 mm at 90 mm, +24.4 mm at 100 mm. The obstacle is not the flange but the wrist body (link_6). The radial direction was measured too: the forearm (link_5) closes over the bracket as the wrist bends, and +x in the tool frame is the only safe direction | Enlarging the near plane from 0.05 to 0.15 m was tried and did not solve the freeze in CI; and even if it had, it would have been fooling the simulation, the assembly fault would have stayed in place |
| 2026-09-05 | The scan poses were derived again; the camera's position IN THE WORLD was not changed | The camera was left at its three old points, so the scale (0.781/0.963/1.006 mm/px) and the viewing distance stayed the same; detection measurements are comparable with the old ones. The only thing that changed is the tool yaw and this was compulsory: at yaw 0 the TCP lands at (0.46, 0, 0.606) and the wrist cannot look straight down there (orientation deviation 0.081 rad, limit 0.020). The result is better than before: the edge margin rose from 37-40 px to 45.6-59.0 px, and the yaw diversity from 27 degrees to 75 degrees | Raising the camera to gain margin was possible (94.9 px was measured at 0.756 m) but that would spoil the scale and change the basis of all deviation measurements |
| 2026-09-05 | The arm entering its own image was accepted, by measurement | With the lateral offset the arm covers at most 2.5% of the frame (scan_side; 0.0% in the centre pose). It is usual in eye-in-hand setups and the constraint "the arm must never enter the frame" cannot be met in the real cell either. The decision to accept rests on measurement: over 100 rounds / 600 holes there were 0 wrong detections, 0 unmatched detections and 100% identity accuracy; the detector did not mistake the arm for a part even once | Yaws that take the arm out of the frame entirely could have been searched for, but that would mean adjusting the scene to the detector instead of expecting robustness from the detector |
| 2026-09-05 | Two measured numbers in §3 turned out wrong and were corrected | (1) "The taught recipe fits the image four times better" (now 0.024 vs 0.103) was taken from a single round; when raised to 20 rounds the difference disappeared (0.084 vs 0.081), and a check run with the old mounting gave the same result (0.081 vs 0.082). (2) "Repeatability σ = 0.0057 mm" is not repeatability: the `--fixed-part` scenario is deterministic, 2 rounds and 30 rounds give the same number; that σ is the spread among the deviations of three holes | Updating the numbers silently was possible. It was put on record because both are examples of the same fault: a result drawn from a single run may be noise even if it looks supported by numbers |
| 2026-08-22 | The hole blob is projected onto the mouth plane | With the embedded hole assumption the bottom plane was tried and measured: mouth 0.78 / bottom 1.07 mm. The hole in the scene is flush with the surface, there is no depth for it to slide in the middle | The 'bottom' option stays; in a real blind hole it is the right choice |
| 2026-09-06 | The vertical deviation was added NEXT TO the metric, the horizontal one was not changed | The primary metric of §3 had been horizontal only since it was set up (`_horizontal_distance_m`) and the vertical component had never been measured; when measured, the deepest pressing came out as 3.124 mm, six times the worst horizontal arm component (0.488 mm), and it is the component that sets the contact force. The vertical deviation field of `TouchResult` is signed: negative = pressing, positive = not touching; the two are entirely different faults and cancel each other in absolute value | Turning the primary metric into a 3D distance would have given a more honest single number, but the whole table of §3 (0.375/0.611 included) is horizontal and no row would have been comparable with the old one |
| 2026-09-06 | The torque part of the pressing was written into the specification as a condition, no code was changed today | The cause was brought down to a mechanism by measurement: J2 is at its torque limit for 56% of the descent time and the arm cannot brake. Torque stops binding at 3.5 Nm (the overshoot saturates at 0.897 mm). This is not a control setting but the reflection of the 1.00x margin of §5 on behaviour; the decision of motor and reduction belongs to phases 12/13, and showing it as solved in sim today would come back on the real arm | `force_margin_ratio` 0.80 -> 1.00 was a single line and gained 2.493 -> 1.283 mm; it was rejected because that ratio exists so that the motor is not driven at its rated torque (a stepper motor close to rated torque skips steps) and what it protects was never measured. Spending an unmeasured safety margin for 1.2 mm means winning in sim and losing in reality |
| 2026-09-07 | The teaching interface became a separate numbered phase (phase 17), demo/delivery moved to 18 | §2 item 8 ("the operator can introduce a new plate type within 10 minutes") was a PROMISE and half of it had not been kept: the tool exists but is a 12 flag command line and `app/panel.py` never calls it. The condition of §14 (2026-08-23), "the person writing the recipe should not need to be a programmer", was not being kept either. The drift between measured and declared: the declaration is "introduces in 10 minutes", the measurement is "someone who knows how to write a command line introduces it" | It could have been written into the idea notebook (the scope rule of §2 says so for new ideas) and was rejected: this is not a new idea, it is the counterpart of a promise standing in the document. It was not put before phase 12 either: the ordering reason of §10 was for the software to prove itself and it did; the real unmeasured risk is now in mechanics (phases 12-14, more than half of the total and none of their durations measured). That it comes before phase 18 is a condition: if the delivery package says "you introduce the new part yourself", that flow must work before the demo is shot |
| 2026-09-07 | The operator changing thresholds and settings was left out of scope | It was promised nowhere and it is not cheap: §4 requires all settings to live under `config/` in version control, and every measurement of §3 requires a SPECIFIC settings file. If the operator can change thresholds from the screen the YAML becomes machine written, and "mean deviation 0.037 mm" turns into a number whose settings are unknown | If it is to be done, a RECORD of the change and its link to the measurement has to be designed first. It was written into the idea notebook; it will be decided when a real customer job appears |
| 2026-09-06 | The six state machine of §4 became the SESSION machine, the driver's stayed at four states | Counted in phase 11: two of the six states (`CALIBRATION`, `EMERGENCY_STOP`) were ASSIGNED NOWHERE in the code; they appeared only on the line where they were defined. The split was not a correction but the discovery of what is right: calibration is not a driver state, it is a session state; the driver does not know it has been calibrated and below the hardware independence boundary there is no such concept | The alternative was adding a state to `StatusCode` and it was rejected: it puts a new contract BELOW the boundary, and in phase 14 it would impose on the MCU firmware a state it must implement. The panel shows the two on separate lines: while the session is STOPPED the driver is READY, and this distinction is the answer to the question "why is the arm not moving" |
| 2026-09-06 | `EMERGENCY_STOP` is never assigned from software | The emergency stop is hardware (§5, §13) and the explanation of `stop()` in `driver/base.py` already said so. The operator's stop key leads to `STOPPED`. For software to be able to move to `EMERGENCY_STOP` would be to show a hardware protection that does not exist as if it did in the panel | The state was not DELETED from the definition: in the real cell the emergency stop chain will be a feedback line (phase 13) and that day it will be entered from outside. A test verifies that the move from every state to `EMERGENCY_STOP` is rejected |
| 2026-09-06 | After a pause the guard runs again and the motion is commanded again | `stop()` cancels the active command; there is no resuming from where it stopped. Continuing is commanding the remaining path from the start, and the line from the stopping point to the target is NOT the line that was first checked. Trusting the result of the first check would have meant counting an unchecked path as checked | The cost: the linear descent follows a different line segment after a pause. Accepted; the alternative was moving on an unchecked path |
| 2026-09-06 | Error classification is in the recipe, not in the code | The three classes of §4 had been in the document since 2026-08-17 and not in the code: all reasons were on a single plane, `skip_and_continue` was applied to all of them, so the class "needs intervention" was in effect "skip and continue". Which error calls the operator differs from job to job: the same `collision_risk` means "skip, we look later" in one job and "nobody touch the arm" in another | A reason not named is counted as recoverable: a new reason that is not in the recipe should not stop the cycle. A typo would silently fall into that class; a test verifies that every reason in the recipe really exists in the code |
| 2026-09-06 | The session start check measures hand-eye drift, not arm repeatability | "Go to the pose, compare commanded with reached" is much cheaper and needs no camera, but it cannot SEE the bracket moving: the arm keeps going to its target and only the camera looks elsewhere. This is exactly the fault §9 wants to catch | What it catches was MEASURED: shifts of 1/3/5 mm injected into `hand_eye.yaml` were read back exactly (the table in §9). Without that table it could not be said that "the check passed": in a deterministic scene the deviation comes out as 0.000 mm and this shows not that the check measures something but that it does not crash |
| 2026-09-06 | The known limit of the check threshold was written into the document | With a multiple of 3.0 and the scatter of that day, 0.707 mm, the threshold is 2.12 mm; so a shift of 2 mm passes unnoticed and eats two thirds of the 3.0 mm budget of §3. The right multiple CANNOT be derived from simulation: the check's own repeatability is 0.000 mm here and will not be in the real cell | Lowering the multiple now would have raised the false alarm risk without measuring it. It will be derived again when the check is run back to back on the real arm and its own scatter is measured (phase 16) |
| 2026-09-06 | When the panel fills up it grows instead of hiding lines; if it hides, it says so | The old behaviour silently dropped the remaining lines and warnings stand at the END of the list: the first thing to be hidden was the line the operator most needed to see. The status lines added by phase 11 made this bug reachable | It was found not by reading the code but by LOOKING at the PNG that was produced. The same look also showed that the calibration board stayed on the table and produced 10 false blobs for the detector |
| 2026-09-06 | ~~A deceleration profile on the linear path~~ tried in two forms, rejected by measurement, no code left behind | (a) A trapezoid profile on the waypoint timing: deceleration 0/5/10/20 mm -> overshoot 2.298/2.351/2.358/2.358 mm, ineffective. The reason was measured too: `_send_motor_target` gives the servo the full `maxVelocity` at every waypoint, so the servo attacks every 2 mm step AT FULL SPEED; when the waypoint is given does not matter (the arm is always one step behind, 1.920 mm). (b) A ramp on the servo's `maxVelocity`: at 5 mm no descent completed, at 10 mm the overshoot was 7.057 mm, worse, because the slowing arm satisfies the settling threshold before the position threshold | The plan of phase 10 foresaw this solution and its reasoning was sound ("what a real MCU has to do anyway"). The measurement refuted the reasoning: if the arm cannot brake, the cause is not the speed of the command but the lack of torque to brake with. Ineffective code was not left in the repository because it would cost cycle time |
| 2026-09-06 | The camera bracket entered the robot's recipe (URDF), with its mass | The bracket is bolted to the flange, not to the tool: it does not move when the tool changes. Until 2026-09-06 it existed only in the measurement twin and MASSLESS, so the payload table of §5 did not count a real mass the arm carries | Leaving it in the measurement twin was cheap but the production scene would not have seen reality; adding it massless would have kept the same blindness |
| 2026-09-06 | No `<visual>` was put on the bracket link, only `<collision>` | The origin of the camera is exactly at the centre of that box; had a visual body been put there the camera would have stayed inside its own mesh, and TinyRenderer locks up in `getCameraImage` in that arrangement (the fault that froze CI for 20 min). The collision body is invisible to the renderer | Adding a visual would have looked nice in the GUI; enlarging the near plane was tried before and did NOT solve it |
| 2026-09-06 | The contact with the furniture the robot is bolted to is filtered (`_filter_bolted_contacts`) | MEASURED: PyBullet puts a 1 mm margin on cylinders, the pedestal column is a cylinder, so the robot was permanently sunk 1 mm into the table. A permanent contact constraint is solved in the same solver as the motor constraints and scales its residual WITH THE FLANGE LOAD: when the bracket was added it exceeded the arrival tolerance (j4 71.87 mrad behind, 9.674 mm at the tip). A bolted connection is not a contact pair | Writing a gravity compensation had been planned and was NOT NEEDED: no joint was saturating (highest 52.5%), and raising the gain 4 times and lengthening the time 4 times did not fix it either. The cause was a modelling error, not torque |
| 2026-09-06 | The links to be filtered are not written by hand, they are found by measurement | The links touching the mounting box in the start posture are scanned and written to the log; if the arm design changes the list changes by itself | A fixed `link_1` list would have been right today and silently wrong the day the pedestal changes |
| 2026-09-06 | The portable collision model is deliberately PESSIMISTIC | The acceptance criterion is one directional: zero false clears. Box sections are wrapped with the circumscribed radius (link_2 +7.0, link_3 +6.4 mm), and the sampling margin is subtracted from the capsule-box distance (a lower bound proven by the 1-Lipschitz argument). Measured: 500 poses / 4454 pairs, 0 false clears, most optimistic −0.012 mm in the decision band | An exact geometry (GJK) would have given a narrower result, but the own bugs of a hand written convex distance solver would have sat below the protection |
| 2026-09-06 | The tool was modelled as a FLAT ENDED cylinder, not a capsule | MEASURED: the spherical end of the capsule hangs 8 mm below the TCP; when the tip touched the plate the model said "the tool is inside the table" and the guard rejected EVERY descent. The overhang was not real, it was the body being modelled wrongly | The capsule was KEPT for the arm's links: they approach no surface and the excess there is on the safe side |
| 2026-09-06 | The guard runs BEFORE the motion, there is no watcher during the descent | Stopping after the motion has started is late by the braking distance on a real arm and that distance is not modelled. Never starting is the only guarantee that can be measured | A full sweep at every sim step would have carried the job of the measurement tool into the production path, and a descent watcher would have trusted an unmodelled number |
| 2026-09-06 | The plate is modelled WITH HOLES; the tool↔part pair is not removed from the sweep | Had the pair been exempted entirely, when the fit slid or the target fell on a solid surface the guard would say "this pair is already exempt". The exemption is only the mouth of the target hole | The first draft exempted the pair entirely; a blind spot was found in review |
| 2026-09-06 | The exemption cylinder is nailed to the FITTED hole, not to the commanded target | Had it been built from the target, the cylinder would have slid with the target: wherever you command would count as "the hole" and the check would catch nothing | Building it from the target was one line shorter and would have emptied the check completely |
| 2026-09-06 | The torque sweep was run AGAIN after the fix and the tool was written first (`app/measure_dynamic_torque.py`) | The row "measured lower bound for J2 3.5 Nm" of §5 will CHOOSE THE MOTOR in phases 12/13, but the sweep it rests on was run before the bolted contact fix and that fix directly affects the overshoot. Moreover the tool that made the sweep had not entered the repository, a repeat of the fault §5 itself recorded. The result: the main mechanism (J2 saturates) STANDS but three results were refuted: the "knee" at 3.5 Nm does not exist, the "irreducible floor" of 0.897 mm does not exist (0.0002 mm at 7.5 Nm), and the 74% of J3 is 0.5% | Trusting the old numbers and moving on to phase 12 was the cheapest and could have ended in the wrong motor being chosen: a class of fault that appears after the money is spent. Measuring with a one off script without writing the tool was also possible, and would have been making the same mistake for the third time |
| 2026-09-06 | The overshoot is NOT REPORTED if the descent did not complete | MEASURED: at `force_margin_ratio` 0.40 (1.0 Nm) the arm cannot hold its own weight and no descent happens, but because the COLLAPSING arm passes below the plane the tool was reporting this as an "overshoot" of 12.46 mm. That number is falling, not pressing, and if written into the overshoot column the effect of the torque looks larger than it is. The old table of §3 has `0.40 -> 25.703 mm`, of the same class | Leaving the row in the table with a footnote was possible; writing a number for something that cannot be measured means that number gets copied without the footnote one day |
| 2026-09-06 | Consecutive dives at the same target count as a SINGLE descent (merge radius = `position_tolerance_m`) | MEASURED: the arm dives at the target and rises above the plane and may dive again before settling; raw grouping gave 77 trips / 60 descents over 20 rounds and every extra small trip pulled the mean down: the measurement showed what it measured BETTER than it was (0.671 instead of the real 0.810 mm) | Merging with a time constant (for example "if closer than 50 samples it is the same descent") was easier but a tunable number would have decided the result; the arrival position tolerance has a physical meaning: the arm is AT THE SAME commanded point |
| 2026-09-06 | `max_force_nm` was left at 2.5 Nm (not raised to 3.5) | The choice of motor and reduction is the job of phases 12/13; changing it today would change the assumption and not the measurement. That the margin fell from 1.00x to 0.888 was written into §5 | 3.5 Nm lowers the pressing from 2.75 to 0.18 mm (measured) but it invalidates the NEMA17 8:1 assumption and requires choosing a new motor |
| 2026-09-07 | Where the motor SITS was separated from the joint it drives (`design.drive.motor_placement`) | The payload table of §5 was measuring a mounting that the "Mechanics" section of §5 FORBIDS: the URDF puts every motor at the centre of its own joint, while the specification says "motors as close to the base as possible, driven through belt reduction". The model described a worse machine than the one we will build and the difference would be paid for in phase 13 in motor money. Measured: moving only the j3 motor to the shoulder raises the margin from 0.888 to 1.086, that is, brings it under the ceiling, without buying anything | Writing the placement straight away outside identity was the fastest and was REJECTED: all numbers of §3 were measured with the identity placement and changing it would make them incomparable. The mechanism was first added WITHOUT CHANGING the measurement (identity produces the old URDF exactly); which placement to choose depends on packaging in CAD. Reducing the motor mass by hand was possible too, but that would be destroying the mass and not moving it, and `tests/test_urdf.py` requires the total mass to be conserved |
| 2026-09-07 | The axis coupling cost of remote driving was put on record in advance | Driving J3 by belt from the J2 frame couples the two axes (parallelogram effect). Had it been found later it would have been searched for as "why does the arm not hold the command". Because the term is LINEAR the closed form IK is not affected (`kinematics/analytic.py`); its counterpart will be written into the MCU joint mapping of phase 14 | Cancelling it mechanically with an idler pulley is possible too and stays as an option; which one is chosen depends on packaging in CAD (phase 12 step 1) |
| 2026-09-07 | The default of `app/measure_torque.py --worst-grid` was raised from 9 to 13 | The tool did not produce the number the document says was produced by it: with the default grid 2.2432 Nm / margin 0.892, while §5 says 2.252 / 0.888. A check run was made: the deviation exists in `HEAD` too, so it does not come from the change of phase 12. The cause is the resolution of the search: a sparse grid misses the worst pose and reports a torque SMALLER than it is. After 13 the number stays in a band of 0.002 Nm | Updating the document to 2.2432 was possible and would have been wrong: 2.252 is the converged number, 2.2432 the unconverged one. Raising the default to 21 would have been even safer but would lengthen the run time without a gain: after 13 the gain stops |
| 2026-09-07 | The drive was derived: motor + per-joint reduction instead of `max_force_nm` + `max_velocity_rad_s` | The two numbers were written independently but come from a single physical choice and move in OPPOSITE directions. Their divergence is not only that an inconsistent pair could be written; the torque sweep of §5 priced torque as INDEPENDENT OF SPEED, whereas every Nm gained through reduction is paid for in rad/s at the same ratio, and it had been MEASURED that this cost can bind (at 0.6 rad/s the scan poses could not be reached). The derivation reproduces today's URDF EXACTLY, so §3 did not move | COPYING the derived numbers into an `arm.drive` block was possible too (the pattern in the link lengths) and was rejected: that derivation is expensive (a geometry search), this one is three multiplications, and a copied number sooner or later diverges (`config/robot.yaml`, "the same number should not stand in two places"). Writing `motor_torque_nm` as 0.3125 to avoid rounding was possible too; 0.314 was kept because its source is the document's own statement ("8:1 -> 2.51 Nm") and it would have been fitting the input to the output |
| 2026-09-07 | `app/measure_torque.py` reads the ceiling from the URDF, not from settings | Once the drive is derived per joint there is no single number like "design.drive.max_force_nm" left. Reading it from the URDF is also the right thing: the arm that is measured is the arm built from the URDF, and `app/measure_dynamic_torque.py` already derived the ceiling from there; the two tools should look at the same source | Reading the ratio of j2 from settings and multiplying again was possible; it would have been a second copy of the same formula and would not notice if the URDF were broken by hand |
| 2026-09-07 | The ratio sweep did not REPLACE `--margin`, it was put NEXT TO it | The two are different physical interventions: `--margin` raises torque independently of speed ("a bigger motor"), `--ratio` changes both together ("the same motor, more reduction"). Deleting `--margin` would have made the 2026-09-06 table of §5 incomparable; indeed the 8:1 row reproduces that table EXACTLY (saturation 21.9%, overshoot 2.935 mm), which is the proof that the ratio axis did not disturb the old measurement | Keeping only `--ratio` would have looked cleaner and would have lost the check run |
| 2026-09-07 | The ratio was NOT CHOSEN, only priced | The table measures a single dimension of the ratio. Three more things that determine the choice have NOT YET BEEN MEASURED: output resolution (at 8:1 a full step is 1.48 mm at the TCP, half of the 3.0 mm budget), motor current/heat (§13), and reflected inertia. A fourth is mechanical: 12:1 and above need two belt stages and the cost of packaging only comes out in CAD | Writing 16:1 into settings today was tempting: it lowers the overshoot from 2.935 to 0.122 mm. Rejected: all the measurements of §3 were taken at 8:1, and writing a ratio whose buildability was not verified would mean winning in simulation and losing in CAD (the same reasoning as §14, 2026-09-06) |
| 2026-09-07 | An AR4 class base is NOT TAKEN, its mechanism is | The §10 phase 12 row referred to §14 for this reasoning but the record had not been written (added on 2026-09-08). Ours is 0.376 m / 5 axes, an AR4 class arm about 0.6 m / 6 axes. Per §5 reach is an OUTPUT: taking a ready geometry throws away the derivation chain of `app/derive_design.py` and all the measurements of §3. Moreover gravity torque scales with about L⁴: a 1.6 times longer arm is about 6.5 times the torque, so taking the big arm does NOT solve the J2 problem, it enlarges it. Our 153 mm links come out of the printer in one piece; at AR4 scale the part is split and every joint interface takes directly from the backlash budget | Taking a ready base would have zeroed the mechanical risk but what is bought would be ANOTHER MACHINE: the chain of reach, torque and scale would be derived from the start. What is taken is mechanism knowledge (the belt layout, the reducer pattern), not the geometry |
| 2026-09-08 | A cropped contour is rejected: no threshold, a topological criterion | A blob touching the image/mask edge was passing BOTH of the existing filters. Measured (0.542 mm/px, 12 mm hole): it passes the area filter until 63% of the blob is cut off and its centre shifts by 3.36 mm, as much as the TOTAL error budget of §3. Solidity gives no protection (0.96-0.98 at every stage of cropping), because when a circle is cut by a straight edge the remaining piece is convex again. The insidious part: as long as the shift stays under the matcher's `max_residual_m` (3 mm) the detection counts as a VALID inlier, spoils the fit from inside and is not visible in the deviation statistics | The plan foresaw a threshold named `detector.hole.edge_margin_pixels`; the measurement REFUTED it. The own header rule of `config/vision.yaml` forbids writing pixel thresholds and the question is not one of size anyway: the contour either touches the edge of the region or it does not. The cost of also rejecting a sound hole that passes tangentially is zero (its shift is 0.02 mm) and the scan poses leave an edge margin of 89 pixels even in the corner of the envelope. Measured effect: `app/measure_detection.py` is IDENTICAL over 600 detections (0.047 / 0.197 mm, 0 missed) |
| 2026-09-08 | The missing `simulation:` section of a taught recipe is filled from the cell's defaults | `sim/scene.py` was reading six fields as mandatory and in the taught recipe that section does NOT EXIST, and rightly: teaching measures a real part, and the operator cannot measure colour with a caliper. The result: a taught recipe could not be made part of the scene, and the operator had to open YAML and write a colour. This was the one concrete obstacle that contradicted the condition "an operator who does not know programming" of §2 item 8 and the precondition of the phase 17 item "open from the panel with one key" | Embedding the defaults in the code was the shortest way and would have violated docs/CODING_RULES.md. Writing them into the recipe was rejected too: colour, mass and the wandering envelope are knowledge of the SIMULATOR and not of the PART; where the arm can reach is a fact of the cell. The wandering range is deliberately zero width: since the size of the taught part is not known the envelope cannot be derived, and a made up range would have carried a large plate outside the frame. The recipe's own section always comes first (a test) |
| 2026-09-08 | The dead settings were cleaned up and the schema check was turned the OPPOSITE way | `detector.plate.thresholding` and `detector.hole.<circularity report flag>` stood in the file with their reasoned comments but the code never read either of them. Someone changing the value expects the behaviour to change and nothing happens: a violation of the rule "no numeric constants in code" of docs/CODING_RULES.md from the other side, the number is in settings and the behaviour is fixed in code. `thresholding` is now READ and validated (an unknown value raises `DetectorError`) and the circularity report flag was DELETED | Fixing only the two settings would not have prevented a third from being born. The AST check in `tests/test_detector.py` already said "code must not read a setting that does not exist"; next to it was put "a setting that is not read must not describe behaviour". The new test was written after verifying it breaks when a made up key is added |
| 2026-09-09 | The interface is PySide6 (Qt), not Tk, not FastAPI | Phase 17 wants text input, tables and dropdowns; the cv2 drawing of `app/screen.py` cannot do that. MEASURED: the only `tkinter` that works on this machine is Tk 8.5 (system Python 3.9.6) and it draws blurry on Retina; in Homebrew 3.14 `_tkinter` is absent altogether. Qt is LGPL, supports Python 3.9 and has real input widgets | FastAPI + a browser had already been rejected in §14 (2026-09-04) as "time spent around the goal" and the objection still holds: on the cell computer it means a server, a browser and state sync between two processes. Tk, even without the version obstacle, does not carry the table and the dropdown as well as Qt |
| 2026-09-09 | The dependency is `PySide6-Essentials`, not `PySide6` | Everything we use (QtCore/QtGui/QtWidgets) is in Essentials. The difference was measured: a download of 106 MB against an extra 450+ MB of `pyside6-addons`. QtWebEngine, which the addons bring, is an embedded Chromium; so are Qt3D, Charts and Multimedia: none will run on the cell computer, all of them are a cost paid at every CI run and an unnecessary attack surface | Taking the full package could have been defended as "we may need it later"; adding it the day it is needed is a single line. Paying today means paying every day |
| 2026-09-09 | The measurement runs in a separate PROCESS in the interface, not in a thread | `QThread` was written first and the interface froze AGAIN: PyBullet's software renderer does not release the GIL throughout `getCameraImage`. The heartbeat of the event loop was measured (target 10 ms): QThread: 12 blocks × about 545 ms, 6.56 of 7.2 seconds blocked; separate process: zero blocks over 100 ms, 0.00 s. The second gain: the measurement can really be cancelled; a running thread cannot be killed safely, and if cut in the middle of a PyBullet call the process is corrupted | A thread was THOUGHT sufficient and looked so until measured; with a real camera (phase 15) it WILL be sufficient, because USB capture releases the GIL. But an interface that freezes in simulation freezes in the demo (phase 18). Passing over it with "it gets better in reality" would have been the reverse of fooling the simulation |
| 2026-09-09 | The teaching screen asks for millimetres and degrees | The unit rule (metres/radians) is for CODE and SETTINGS; the screen is a presentation layer and the conversion is done in one place (`ui/form.py`). The operator looks at the caliper and the caliper says 12.0 mm; asking them to write 0.012 is an unnecessary obstacle put on the condition "an operator who does not know programming" of §2 item 8. A decimal shift is a 10 times error and there is a cross check for the diameter but NONE for the PLATE SIZE: if 12 were written instead of 0.12 the detector could not pass the area filter and the error would show to the operator only as "plate not found" | Asking for metres on the screen would have kept the rule in a single line, but breaking the job to protect the rule would be wrong. The conversion being done in two places is the real danger; so the boundary is in a single file and pinned by a test |
| 2026-09-09 | The hole type catalogue and the default were moved to SETTINGS | The catalogue was a fixed dictionary inside `app/teach.py` and the interface was going to show the same list: if the second copy diverged the same type name would be valid in one place and undefined in another. Moving the default to settings is the result of A BUG: when the dropdown was sorted alphabetically `through` fell to the front (`target: false`) and on the taught plate the arm went to no hole. The bug is visible nowhere: the scenario quietly says "0 touches" and the deviation measure comes out empty | Writing "screw" fixed in the interface was the shortest way and would have produced a third copy. The bug was caught in the end to end run; its guard is now a test: the `target` field of the default type MUST be true |
| 2026-09-09 | The teaching window opens in the SAME PROCESS as the panel | The plan said "measure, then decide" and it was measured: on macOS the sequence cv2 window → `destroyAllWindows` → Qt `exec()` → cv2 window again → a second Qt `exec()` was tried and all five worked. The same process removes the opening cost of about 2 seconds and carrying state between two sides | A separate process would have been more isolated and the panel would have stayed up if the interface crashed; instead the call was wrapped in `try/except`: if the window falls the session does not fall, the arm waits stopped. NOTE: the measurement itself still runs in a separate process, but for another reason (the GIL) |

| 2026-09-09 | The teaching key works ONLY while the arm is stopped | It is accepted in `wait_to_resume` and ignored in `poll`. `poll` is called while the arm is MOVING; had the window opened there the operator would have looked at the screen without seeing the arm and the arm would have continued its motion, the exact opposite of the safety condition of phase 11 | Accepting it at any time would have looked "more convenient". Phase 11 was made precisely so that the operator sees the arm; breaking it in the first new feature would have cancelled the phase itself. Both directions are tested |
| 2026-09-09 | The panel switches to the taught recipe but `cell.yaml` DOES NOT CHANGE | Without the switch the operator would have had to edit the settings file by hand to use the new recipe, the very obstacle that §2 item 8 is trying to close. The detector, the model and the scene are renewed TOGETHER; if one stayed old nothing would blow up, the detector would look for a plate of the wrong size and all detection would silently be wasted | Changing the file permanently would have looked more "complete" and §14 (2026-09-07) rejected exactly that: if settings are written by a machine it is unknown which measurement was taken with which settings. The switch is for that session; which product runs is the engineer's decision |
| 2026-09-09 | Robustness was measured, not fixed | Six degradations were swept and the breaking points were written into §3. The findings were not turned into fixes: simulation cannot say which degradation is really a problem. Fixing the gradient today could mean writing code for a problem that does not exist in the real cell; the table keeps ready where to look in phase 15 | Fixing every flaw found at once was the natural reflex. Rejected because the correctness of a fix can only be tested with a real camera: the pattern of winning in sim and losing in reality. Two findings were noted from today all the same: the lighting asymmetry (`blob_threshold_ratio` squeezes the ratio upward) and that the gradient is SILENT (the hole count is right, the position shifts 2.48 mm) |
| 2026-09-09 | Losing a hole under occlusion and framing shift does not count as a breaking point | A hole that is occluded or has left the frame really is not visible; saying the detector "broke" because it did not find what is not visible is reading the measurement wrongly. For those two degradations the criterion is wrong detection and deviation: are the holes that remain visible still read correctly | A single criterion could have been applied to all degradations and the table would have looked tidier; but the occlusion row would say "the detector broke at 10% occlusion" and that is a WRONG sentence. The distinction stands in settings (`invisibility_expected`), not embedded in code |
| 2026-09-09 | Symmetry is warned about at TEACHING time, not rejected | If the taught pattern coincides with itself under a 180° rotation and the feed direction was not declared, a red line appears on the confirmation screen. Measured: on a symmetric part without a prior 100 of 100 fits are ambiguous, identity accuracy 44%, fitted deviation 0.0196 → 37.58 mm. The raw detection and the fit residual stay IDENTICAL AT THE BIT LEVEL, so the fault is not visible in the deviation measure. The moment when the fix is cheapest is the teaching moment | Rejecting was considered and rejected: the operator may truly not know the feed direction and the system already falls to the safe side (`skills/targets.py` produces no target on an ambiguous fit; measured, produced targets 0). Blocking the record would make an operator without that knowledge unable to introduce anything |
| 2026-09-09 | The recoverable class now retries (`max_auto_attempts`) | §4 had said "retry, then skip" for that class since 2026-08-17; in the code there was only "skip". The counter is SEPARATE from the operator's: had they shared one, the machine would have consumed the "retry" allowance of the human looking at the cell and deciding | A single counter was simpler and would have been wrong. Also the difference CANNOT be measured in simulation: the sim is deterministic and the second attempt is a copy of the first; moreover in today's run no recoverable error occurs (300/300 succeed). So its correctness was pinned not by measurement but by a test: a fake arm fails the first descent and holds on the second. The value 1 was chosen because its cost is known and small and its gain can only be measured on the real arm (phase 16) |
| 2026-09-09 | A regression limit, not a target, was written into the cycle time field of §3 | The field had said "(fill in)" since 2026-08-17 and its trigger was "the specification of the first real job"; no such job exists, and no number was made up. The 7.5 s/hole limit is there not to reach a target but to CATCH DEGRADATION: a change that lowered the speed or added a step to the path lengthened the cycle and was visible nowhere. It was set by measurement (today's 6.65-6.81, the limit 10% above the worst) and runs in CI | Making up a target would have filled the field and said nothing. Measuring with the wall clock was rejected too: it would be unstable under CI load. The time comes from the driver's timestamp (steps x dt), independent of the machine; two runs gave exactly the same number, so a single round (about 3 s) test is enough |
| 2026-09-21 | The test thresholds were moved to settings (`config/regression.yaml`) | docs/CODING_RULES.md says "no numeric constants in code" and the rule had not been applied on the test side: `_MEAN_THRESHOLD_MM = 0.30` stood in test code. The pattern already existed: the cycle time limit is in the recipe. Now next to every limit its measurement log and margin are written | It could be argued that test thresholds are not production settings and the rule does not cover them. Rejected: for the person who asks three months later where a number came from, there is no difference between a test threshold and a production threshold. The file was kept separate so it does not mix with production settings |
| 2026-09-21 | The detector limits were narrowed from 5-6 times to about 1.6 times | The measured values were 0.047/0.210 mm and the limit 0.30/1.00: if the accuracy degraded 5-6 times CI would stay green. BEFORE narrowing, determinism was measured (4e-8 mm difference in the same placement, exactly the same in a separate process); had it not been measured, a tight limit would have made CI fragile. For the fit residual an ABSOLUTE limit was set for the first time: a relative test ("fitted < raw") does not see loss of identity; in the yaw prior experiment the raw stayed identical at the bit level while the fitted deviation rose to 37.58 mm | Pulling the limit just above the measured value (1.1x) would have been tighter and was rejected: the difference between macOS and Linux CI has NOT YET BEEN MEASURED and cannot be measured locally. 1.6 times is the share set aside for that unknown and when the first CI run tells the difference it will be written into §3; the limit will not be loosened silently |
| 2026-09-21 | `app/measure_detection.py` entered CI in short mode (`--rounds`) | The tool that produces the primary table of §3 passed through no test; if it broke silently only someone running it by hand would see. 3 rounds take about 2.2 s and the exit code looks at deviation, missed, misclassification, fit validity, identity accuracy and the target list all at once. That a short run is enough comes from determinism, not from a guess | Putting the full run (100 rounds, about 30 s) into CI was considered and rejected: since determinism was measured, 100 rounds and 3 rounds say the same thing, and 100 rounds only sample the tail better. The `--rounds` flag was NOT GIVEN A DEFAULT: had it been, the full run of §3 would silently shorten and the numbers in the table would no longer represent 100 rounds |
| 2026-09-21 | Pausing was NOT ACTUALLY WORKING; the translation can now say "no decision" | `CvGate._key_to_decision` said RESUME for every key it did not recognise. `cv2.waitKey` returns -1 when there is no key and `& 0xFF` makes it 255; so `wait_to_resume` left with RESUME after about 30 ms and the motion was commanded again. The root cause was that the same translation was used in TWO OPPOSITE contexts: while the arm is moving "no key = resume" is right, while the arm is stopped "no key = wait" must hold. The translation now returns `Optional[Decision]` and the context gives the decision | Making the default PAUSE was considered and rejected: then `poll()` would pause on every round and the arm would never move. The context parameter (`arm_stopped`) also resolves the TWO MEANINGS OF THE SAME KEY: the space key was in both the `pause` and the `resume` list and because of the order the space in `resume` was never seen |
| 2026-09-21 | The panel tests' FAKE GATE hid this gap for 15 days | `tests/test_panel.py` used `ScriptedGate` instead of the real `CvGate` and the fake gate never produced the state "no key pressed". Moreover a test named `test_unknown_key_says_resume` pinned the fault as a CONTRACT. The new tests fake `cv2.waitKey` to produce its REAL behaviour (-1) and count "how many times it was called": the question "did it block" can only be answered this way | The fake gate is still in place and should stay: most panel tests exercise cycle logic and not key behaviour. What was added does not replace the fake, it closes the place the fake COULD NOT SEE. Both new tests were first run on the OLD code and both failed; had they not, they would have been decoration and not armour |
| 2026-09-21 | The fatal class really LOCKS; `READY → ERROR` was added | §4 had said "stop and lock" since 2026-08-17 and the code only broke the target loop: the round RETURNS to the start (a motion!) and said `completed=True`, and the panel entered the next round. Also, the state machine had no READY→ERROR and `InvalidTransition` masked the original error | Doing the locking in the `tour` layer was considered and rejected: it knows the result of a single hole, not what the round will do. The decision is made in `cycle` and carried with the `RoundResult.fatal` flag; had the panel read the recipe again and derived the classification a second time, it would have been a copy that could diverge |
| 2026-09-21 | The set up was put inside `try/finally`; the guard no longer closes silently | In `Panel.run`, `_attach()` was OUTSIDE the try block: if one of the camera/detector/model/scene set ups failed after the arm was attached, `_disconnect()` never ran, which in a real cell means an arm left attached and energised. Also `Guard.from_settings` returned `None` without even a log line if the `collision` section was missing (or misspelled); the function's own docstring said the opposite | Rejecting the motion altogether in the absence of the guard was considered and not taken into this round: `app/scenario.py` and the measurement tools must be able to run without the guard too, the decision belongs to the recipe. What was done today is to end the silence: a `!guard off` line will be added to the operator screen in the next round |
| 2026-09-21 | The calibration check became INTERRUPTIBLE | `_CheckContext.measure` waited for the motion with `while not is_done(): pass`; `skills/waiting.py` had been written to remove exactly this pattern but this copy was overlooked. The check runs at SESSION START, with the panel window open, and the arm goes to six poses: during that time the stop key did not work | `waiting.wait_for_motion` could not be called directly: it wants a `Cell` and the calibration tool has no `Cell` (and should not: this is not the skill layer). The same decision was built as `_wait()`. The gate is OPTIONAL: if it is not given the behaviour is exactly the old one, so the measurement tools and tests are not affected. The same pattern in the measurement tools was deliberately left: they run without an operator |
| 2026-09-22 | CI writes the measurement to the log at every run; the platform difference was measured and there is NONE | The armour said green/red but did not say the NUMBER (pytest swallows the output). The added step runs `app/measure_detection.py --rounds 10` and drops the result into the log: it is a RECORD and not a gate, the gate is already `tests/test_measurement.py`. The first run closed the open question: macOS and Linux are the same at every printed digit (0.048 / 0.155 / 100% / 0.0192). Determinism covers the platform too | Narrowing the limits now was tempting and rejected: the margin of about 1.6 times was not set aside only for the platform, runner hardware, library point releases and how well the number of rounds samples the tail are in the same margin and all three were unmeasured. One unknown coming out as zero does not make the other two measured |
| 2026-09-22 | Surface brightness became a spatial field; the "do not produce a fix" decision of 2026-09-09 was SUPERSEDED | That decision said "simulation cannot tell which degradation is a real problem" and it is still right. The reason it was superseded is this distinction: what is fixed is not a symptom of the degradation but the model's own assumption: "the plate has the same brightness everywhere". That assumption is wrong in the real cell too, because every lighting is somewhat one directional. Measured: at gradient 0.4 deviation 2.480 → 0.121 mm, breaking point 0.4 → 0.7; glare 80 → 120; occlusion 0.1 → 0.2 | Adding preprocessing for noise was REJECTED in the same round and that decision did not change: PyBullet has no noise, so its benefit cannot be measured in sim. The distinction is clear here: the gradient correction repairs an assumption, adding blur would suppress a symptom. The proof of correctness is that the undisturbed scene stays IDENTICAL AT THE BIT LEVEL; had it moved, it would have been a shift and not a correction |
| 2026-09-22 | Noise robustness got WORSE (45 → 30) and this was accepted, not hidden | The block percentiles play with noise and the threshold field becomes noisy too; a single number was more stable in that respect. The gain is in three degradations (gradient, glare, occlusion), the cost in one. Because PyBullet has no noise, this row is a synthetic stress but it is a measured regression | Rescuing noise by enlarging the window was tried (sweep in §3): at 6.0 noise stays the same while the gradient DROPS from 0.7 to 0.5. So the trade off is not solved by the window; its solution is preprocessing on the real camera and that belongs to phase 15 |
| 2026-09-23 | The detector produces diagnostics but the diagnostics enter NO DECISION | Three numbers (scale, surface brightness, saturation ratio) were already being computed and thrown away as local variables; without them the operator screen could say nothing but "no plate". The boundary was drawn sharply: measure and REPORT, never BEHAVE. The saturation ratio is fed to no threshold, because what the detector will DO at saturation is the subject of a separate job (PR 3) and that job has to choose a threshold: the diagnostics came first so that the threshold is chosen from measurements coming from this screen instead of being made up. That it is inert was PROVEN: `saturation_threshold` was moved 250→200 and the §3 numbers stayed identical at the bit level | Adding a mandatory `diagnostics()` method to the `Detector` interface was rejected: "surface brightness" is a concept specific to classical thresholding, a learning based detector has no counterpart and a mandatory method would force it to MAKE UP this number. An optional `DiagnosticsProvider` protocol was used. Computing the diagnostics INDEPENDENTLY of the detector was rejected too: if the reported brightness were not the brightness the detector used, the operator would be shown a number that does not EXPLAIN the behaviour of the detector |
| 2026-09-23 | The preview detections are drawn with cv2 in the child process; splitting `vision/drawing.py` into a pure decision layer was REJECTED | The roadmap said "the decision logic is split into a pure layer, cv2 and Qt apply the same decision in two backends". `vision/drawing.py` was already written and tested: label overlap resolution, the contrast strip, colours from settings. cv2 is already in the measurement process. Rewriting the same drawing in Qt would have produced an abstraction that has NO SECOND CONSUMER TODAY, and since label placement needs measuring text width it would have required injecting a "measurer" into the pure layer. The cv2 boundary was kept and for the first time TIED BY A TEST: `ui/` can import neither cv2 nor a vision module that imports cv2 | Had the split been made, colour/shape decisions would have become directly testable for the first time and that was a real gain. It was postponed, not cancelled: the reason arises the day a second presentation (FastAPI, §14 2026-09-04) arrives. Today there is none |
| 2026-09-23 | The measurement process became LONG LIVED, its reasoning was REFUTED BY MEASUREMENT, the decision was kept for other reasons | The reasoning was "so that every preview does not pay a connection cost of about 2 s". Measured: the first preview 0.88 s, later ones 0.71 s; the gain is 0.17 s per preview, a tenth of the assumption. The source of the assumption was found: the "about 2 second opening cost" of §14 (2026-09-09) measured the Qt/panel process and not the PyBullet connection; connecting PyBullet in DIRECT mode is 0.089 s. The decision was kept all the same, but now for OTHER reasons: (1) "Measure" uses the same connection, (2) when the window closes the child leaves its context manager and closes the arm connection ITSELF, `terminate()` does not, and in a real cell that means the arm is not left energised, (3) the cost of attaching and cutting the real driver again and again was NEVER measured and the sim cannot say | Going back to one shot was evaluated: 0.17 s slower, less code. It was not rejected because it was wrong, it was rejected because of the three reasons above and none of them is about time. The refuted reasoning was NOT DELETED, it was written that it was refuted: whoever asks three months later "why does this complexity exist" must not find the speed answer and believe it |
| 2026-09-23 | The camera image entered the teaching window; the note of 2026-09-09 "this is not the place, it is a separate decision" was closed this way | That note was right and the decision was taken now: the image stands on a SEPARATE PAGE, the confirmation page still draws the MEASURED GEOMETRY and not the photograph. The two pages look at two different questions: the preview "what does the camera see", the confirmation "what will be written to the recipe". The gap it closed was written in `ui/form.py:17-19` and VERIFIED end to end: when the plate size is declared as 12 mm instead of 120, the screen says in 0.88 seconds "Plate NOT FOUND, the largest contour I found is 120x80 mm". Before, this was a reasonless "no_plate" at the end of a 7.2 second measurement | A LIVE STREAM was REJECTED again and the measurement of 2026-09-07 in §8 still holds: one 640x480 frame is 565 ms. A stream would have required lowering the resolution of the job camera, which changes the detector's input and means running all the tables of §3 again. A SINGLE FRAME on request is enough: the operator looks at the framing before the measurement, not continuously |
| 2026-09-22 | The search region and the brightness reference were SEPARATED | In the first attempt the field was computed from the search mask and the undisturbed scene produced 13 false detections: the search mask deliberately extends past the plate, the percentile of the edge blocks falls between the table and the plate, and the table ring, which used to be one piece caught by the area filter, was fragmented down to hole size. The two are different questions: one is "where do I look", the other "how bright is the surface" | Eliminating the ring with a separate filter was considered and rejected: that would be suppressing a symptom born of a wrong mask with a second rule. The cause was the mask itself |
| 2026-09-22 | The gradient test COULD NOT BE WRITTEN on a synthetic frame and no fake frame was made up | It was first tried in `tests/test_detector_synthetic.py`: on a hand drawn plate the old code and the new code give the same deviation (0.2548 mm, not changing between gradients 0.0-0.8). The reason is the nature of the synthetic frame: the plate is painted FLAT at 174 and the hole at 17, the transition is one pixel; where the threshold falls moves nothing. The test was moved to the file with rendering and it fails on the old detector at 2.317 mm | Drawing the frame so that it fails was possible and was not done: that would not be the test catching the fault but a frame being made up to imitate the fault. A test that passes is decoration and not armour; the criterion is that the test fails on the OLD code |
| 2026-09-24 | The teaching measurement was hooked to the EXISTING gate; new stop infrastructure was NOT WRITTEN | `skills/gate.py` and `skills/waiting.py` have been there since phase 11 and `poll()` is called INSIDE every motion polling loop; the teaching cell was being built without a `gate`. All that was needed was `FlagGate`, a callable field, a gate that knows nothing of `multiprocessing`. The reasoning of PR 4 on this subject was WRONG and was corrected: `ui/worker.py` said "cooperative cancellation would hold only at pose boundaries (about 2.5 s) and would require sprinkling cancellation checks into the `skills/` layer"; the checks were already sprinkled and when the latency was measured it came out 0.052-0.498 s | Passing a cancel flag through the queue was rejected: a child that is working on a request cannot read the queue. Giving the `multiprocessing.Event` directly to `Cell` was rejected too: it would put transport technology into the skill layer; once it is a callable the same gate works with `threading.Event`, a network poll, or `lambda: True` in a test |
| 2026-09-24 | The stop is two staged, the button the operator sees is ONE | The soft stop stops the arm and keeps the connection alive (the next preview 0.683 s, `setup_s` does not change); if there is no answer `terminate()` takes over. The system chooses the stage | Two buttons ("Stop" + "Cancel") were rejected: they would ask the operator a question they cannot know the answer to, whether the arm is in the middle of a camera render or of a motion. Only the soft stop was rejected too: the gate cannot be polled in the middle of `getCameraImage` and with a stuck driver there would be no way out |
| 2026-09-24 | The gate is also polled in the frame loop; `skills/waiting.py` is not enough | Measured: while polling only in motion waits the stop latency is 1.204 s, and after adding the frame loop 0.052-0.498 s. The reason is simple: taking a frame is not a motion and four frames per pose take about 2.4 seconds, so the stop could only be caught at the next pose transition | Accepting the latency was possible ("2.4 seconds is also an answer") and was rejected: after pressing the button the operator watches the arm keep taking frames and thinks the button does not work. In a cell without a gate the line is inert: `AutoGate` always returns RESUME, the §3 numbers did not move at the bit level |
| 2026-09-24 | The overwrite protection was put in the CORE, not in the presentation; and a BACKUP is taken | `write()` was overwriting silently; an operator typing `plate` as the name was deleting the scenario's reference recipe. Had the protection been put in the presentation it would have protected only that path: there are three writers (the command line, the interface, tomorrow's third). The default is strict: `overwrite=False` → `OverwriteError`. The taught / hand written distinction changes only the WEIGHT OF THE WARNING, not the behaviour | Rejecting a hand written file outright was rejected: it would also block a legitimate re-teaching. Two separate behaviours (a backup in one, none in the other) were rejected too: it would leave one of the two untested. `QMessageBox` was not used: there is no modal dialog in the repository and building it as a page state can be tested without opening a window |
| 2026-09-24 | The symmetry warning is DRAWN, and the shadow comes from the numbers the DECISION used | The warning had been only text since 2026-09-09; text describes the ambiguity, it does not SHOW it. The reflection computation inside `is_symmetric` was pulled out as `reflected_points` and both the decision and the drawing call it. The shadow is drawn as a halo larger than the hole circle: it had been drawn with the same radius and was INVISIBLE: if the pattern is symmetric the reflections fall exactly on top of the holes and a plain circle covered the dash, so the thing to be shown made it invisible (found by looking at the produced screenshot) | Recomputing the reflection on the drawing side was rejected: if the two diverged the warning would say "symmetric" while the drawing showed two clusters that do not coincide, and the operator would not know which to believe |
| 2026-09-24 | `ui/placement.py` was extracted when the THIRD consumer arrived, not before | The metre↔pixel conversion was embedded in `paintEvent` and had a single consumer; that was the criterion of the decision given for `vision/drawing.py` in PR 4, "there is no second consumer today, it would be a speculative generalisation". PR 5 added two more consumers (the symmetry shadow, the click hit test) and the criterion was met. Three copies would have meant two of them silently diverging: a scale shift would show on the screen as "the hole is not there" and it would not be clear whether the cause was in the drawing or in the click | Repeating the conversion in three places would have meant fewer files in the short term. The module being Qt free lets the tests run without opening a window: the geometric half of the separation that `ui/form.py` has applied from the start |
| 2026-09-25 | The log is written to a FILE too: ONE FILE PER DAY (`logs/<date>.log`), both processes to the same file | When the terminal closed, the answer to "which hole was skipped last night and why" was lost; a persistent audit trail is compulsory in an industrial cell. The file name derives from the DATE, not from rotation: two processes cannot try to rotate at the same time, so there is no rotation race. With `O_APPEND`, lines under PIPE_BUF are atomic. The line carries `pid=` | One file per process: ownership is clear but investigating an event would mean merging two files by timestamp, and in the field the first move is "look at last night". A single writer through a queue: it would produce the cleanest file but would bring a new message type, distribution in the pump, and the condition "if the pump dies the child's log goes silent" |
| 2026-09-25 | The log is set up AGAIN in the measurement process (`ui/measurement_process.run`) | A child born with `spawn` does NOT inherit the logging state of the main process. Measured: the root logger has no handler, the level is WARNING, `lastResort` is active: INFO and DEBUG do not pass at all, and WARNING/ERROR come out without a timestamp and without a source name. ALL the INFO telemetry of a measurement run from the teaching window was silently dropped until this line was written | Carrying the log from the queue to the main process: the same reasoning as the line above. Passing the setting through a separate channel: `cell_cfg` already goes as a parameter |
| 2026-09-25 | The `log:` setting was LEFT in `cell.yaml` (a deliberate smell) | The log is a property of the run, not of the physical cell; its place is wrong. Moving it means touching 14 entry points and would have clouded the "the numbers did not move" defence of this PR | A separate `config/runtime.yaml`: the right place, but a job for a round of its own. That `app/measure_dynamic_torque.py` reads `cell.yaml` a second time had been thought to be a result of this wrong placement; looking at the code it is not: `cell_cfg` does not exist in the `main()` of that file |
| 2026-09-25 | The hole elimination counters entered the DIAGNOSTICS channel, not the screen | Three of the four elimination gates left no trace; the fourth was written at DEBUG so it was never printed at the INFO setting. With the numbers put into `Diagnostics` the "measure, do not behave" rule of PR 4 is kept: none of them is fed to a threshold and §3 did not move at the bit level | A log line per candidate: even in an undisturbed scene tens of blobs are eliminated per frame and the log would become unusable. Showing it on the screen: it would enlarge the interface surface; since the numbers stand in `Diagnostics` they can be added when wanted without touching the core |
| 2026-09-25 | The measurement timeout became TOTAL time | The setting said "if the measurement does not finish within this time" and the code did "if this much silence occurs between two messages": the counter was reset at every message and with 12 progress messages the real ceiling of a 60 s setting was about 720 s. When the documented contract and the behaviour diverge, what is trusted is the document | Renaming the setting `max_gap_between_messages_s`: zero risk, but a stuck measurement that produces progress would still take about 720 s. Two separate limits (total + silence): two settings, two error texts; more than today's need |
| 2026-09-25 | Part name validation is in the CORE (`output_path`) | `--name ../cell` was not validated on the command line and `config/parts/../cell.yaml` pointed at the cell settings themselves. The overwrite protection of PR 5 narrowed the hole but did not close it: with `--overwrite` the file really was overwritten. There are three writers and the gate has to stand where all of them pass | Keeping the pattern in the form: it would protect only the form, and if the two copies diverged a name would be valid in the form and invalid on the command line |
| 2026-09-25 | Lint: ruff, a narrow set (E, F, I); NO mypy | For a project with one person lint is the insurance of the person who looks at their own code three months later. `line-length=100` was not made up, it was measured: over 31,746 lines the median is 37, 99.5% is 92, the longest 126: the limit is above the body's own habit and flags only the outliers | The ruff default (88): 263 violations, that is a mass reformat; it would cloud the zero-regression claim. mypy: it produces hundreds of warnings on untyped bodies, a round of its own. Style rules (N, D, ANN): the code used Turkish naming, they would fight with most of it |
| 2026-11-23 | The operator screen is a SINGLE window with tabs (Inspection · Teach part · Events, `app/operator_ui.py`); only ONE tab holds the arm and the camera at a time, and when the owner changes the old one releases the connection. The recipe to inspect is chosen on the screen; the table plate in the simulation (`cell.part`) stays INDEPENDENT of the recipe | In the real cell there is one camera and one arm; had two windows (or two tabs) attached at the same time it would have worked in simulation and clashed in the field. The recipe and the plate are different things: the recipe is "what are we looking at", the plate is "what is in front of us"; if the wrong recipe is chosen a FAIL/RECHECK result is the CORRECT behaviour | Holding both connections together: opens two separate virtual worlds in simulation and clashes on real hardware. Leaving the recipe in a single settings file: a newly introduced part could not be used in the inspection. The design is temporary in this job; a redesign touches only the widget files |

### Idea notebook

Ideas that were not taken into a phase but must not be lost:

- **An interface where the operator can change settings/thresholds.** Left out of
  scope (§14, 2026-09-07). If it is to be done, what has to be solved is not the
  screen but the RECORD: which setting was changed when and by whom, and which
  setting the measurements after that moment belong to. If it is added without
  solving this, all the tables of §3 lose their meaning. It will be decided when a
  real customer job appears.
- **A web interface (FastAPI + a browser).** §14 (2026-09-04) had rejected it in
  favour of cv2; because phase 17 needs text input the question will be reopened.
  What lowers the cost is this: the screen data is kept apart from the presentation
  in `skills/summary.py`, so only the presentation changes. If remote monitoring is
  needed, this is the only reason.

---

## 15. Glossary

| Term | Meaning |
|---|---|
| **URDF** | The description of the robot. Links, joints, axes, limits. An XML file. |
| **FK (forward kinematics)** | Computing where the tip is when the joint angles are given |
| **IK (inverse kinematics)** | Finding the joint angles when it is said "let the tip go there" |
| **Hand-eye calibration** | Joining the camera coordinate system and the robot coordinate system |
| **Repeatability** | The consistency of going to the same place on the same command. The camera cannot correct this. |
| **Accuracy** | How close the arm really goes to the place it was asked to go. The camera corrects this. |
| **Backlash** | The motion lost when changing direction. The main enemy of a plastic arm. |
| **HIL** | Hardware in the loop test. A real MCU, a virtual motor and encoder. |
| **Fixture** | A special jig that always holds the part in the same place. The thing we are trying to eliminate. |
| **OEE** | A measure of machine efficiency. A common language in industry. |

---

## 16. The single metric of the project

> When moving to the second application, how many lines of core code are touched?

Target: zero.

What changes is only the settings file, the scenario recipe and, if needed, a new detector plugin.

As this number approaches zero we turn from a consulting firm into a software company.

---

*Over the eight months there will be many days when you ask "why were we doing this". The text to read on that day is Section 1.*
