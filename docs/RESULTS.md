# Measurements

All figures come from simulation unless a row says otherwise. Backlash, link
compliance, friction and thermal drift are not modelled, which are exactly the
weak points of a 3D printed arm. Treat the numbers as a lower bound on the
error of the real machine.

## Error budget

A 12 mm hole and a pin of about 6 mm leave 3.0 mm of radial clearance. Every
positioning error below is read against that figure. Smaller is better.

## Tip position at touch-down

The primary criterion: horizontal distance between the tool tip and the true
hole centre. 100 cycles, 300 touch-downs, re-run on 2026-12-08.

| Quantity | Mean | Worst |
|---|---|---|
| Total error | 0.0498 mm | 0.5722 mm |
| Vision part | 0.0185 mm | 0.0493 mm |
| Arm part | 0.0319 mm | 0.5553 mm |

Failed touch-downs: 0. Wrong hole: 0. Cycle time: 6.69 s per hole.

The worst case is set by the arm and is far above the mean. The cause of that
tail is still an open question.

Run it with `.venv/bin/python app/scenario.py --rounds 100`.

## Detection

100 random plate placements, 600 holes, no fixture. Re-run on 2026-12-08.

| Quantity | Value |
|---|---|
| Raw detection error, mean / median / worst | 0.047 / 0.040 / 0.197 mm |
| After fitting the part model, mean / worst | 0.020 / 0.069 mm |
| Missed holes, false detections, wrong classification | 0, 0, 0 |
| Hole identity | 100 % |
| Wrong targets out of 300 | 0 |

Run it with `.venv/bin/python app/measure_detection.py`.

## Quality inspection

Defects are drawn into the simulated part on purpose: undrilled hole, hole
shifted by 0.5 to 4 mm, diameter 10 to 50 percent too large, missing pin,
filled screw hole. Re-run on 2026-12-08, 10 parts per case.

| Parts | Passed | Failed | Look again |
|---|---|---|---|
| 100 defective | 0 | 100, each with the correct defect name | 0 |
| 10 good | 10 | 0 | 0 |

With blur, JPEG compression and lens distortion added (13 conditions, recorded
during development), none of 1300 defective parts was passed.

Run it with `.venv/bin/python app/measure_quality.py`.

## Where the detector breaks

The frame is degraded between the camera and the detector until a hole is
missed, a false hole appears or the error exceeds the target. Recorded on
2026-09-22.

| Disturbance | Breaks at |
|---|---|
| One sided brightness gradient | 0.7 (one edge 70 % darker) |
| Darkening (gamma) | did not break up to 4.0 |
| Brightening (gamma) | 0.6 |
| Specular glare | 120 grey levels |
| Gaussian sensor noise | sigma 30 |
| Occlusion | 0.2 of the plate |
| Part leaving the frame | did not break, no false holes |

Noise is the weakest point. There is no pre-processing, on purpose: the
renderer is noise free, so its benefit cannot be measured until a real camera
is in the loop.

## Other measurements

| Quantity | Value | Note |
|---|---|---|
| Teaching a new part, position error | 0.072 mm mean, 0.193 mm worst | against simulation ground truth |
| Teaching a new part, machine time | 7.3 s | the time a person needs is not measured |
| Camera calibration contribution | 0.778 mm | 26 % of the error budget |
| Collision guard | 1000 moves checked, 0 rejected | closest approach 4.762 mm |
| Phone camera over USB (real hardware) | 1280x720 at 30.3 fps | no drops in 10 s |

## Known weakness: the tool presses into the plate

The shoulder joint runs out of torque during the descent and the tip overshoots
downwards. The worst transient overshoot is 3.571 mm over 300 touch-downs
(`app/measure_collision.py`, 2026-09-06), more than the 2.0 mm allowed for it.
This will not be fixed in software. A ratio sweep shows that a 12:1 reduction
brings it to 0.505 mm for 2.9 percent more cycle time; the mechanical design
has not been built yet.

## Regression limits

The test suite fails if detection accuracy, fit residual, tip error or cycle
time degrade past the limits in `config/regression.yaml` and the job recipe.
Runs are deterministic, and macOS and Linux were confirmed to produce identical
detection figures.
