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

