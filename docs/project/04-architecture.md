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

