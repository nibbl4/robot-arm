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

