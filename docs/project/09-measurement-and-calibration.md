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

