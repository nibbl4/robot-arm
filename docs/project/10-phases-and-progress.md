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

