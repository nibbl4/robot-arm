# Engineering decisions

A selection from the decision log in [PROJE.md](PROJE.md) (Turkish), chosen for
what they show about how the project was built. All figures come from
simulation unless stated otherwise.

## Most of the mean tip error was a modelling bug

2026-09-06. After a camera bracket was added to the robot model, 6 of 9
touch-downs failed. Insufficient torque was the plausible explanation and it
was wrong: no joint was saturating. Single variable runs showed that the base
of the robot was permanently 1 mm inside the table it was bolted to, because of
a collision margin PyBullet adds to cylinders. Removing that contact pair took
mean tip error from 0.375 mm to 0.050 mm. Raising motor torque or gains was
rejected because it would have hidden the cause.

## Drive ratios are priced before they are chosen

2026-09-07. The shoulder joint runs out of torque and presses the tool into the
plate. A ratio sweep showed that going to 12:1 reduces the press from 2.935 mm
to 0.505 mm at a cycle time cost of 2.9 percent, and 16:1 reaches 0.122 mm at
11 percent. No new motor is needed. The ratio itself is left open until the
mechanical packaging exists.

## An unambiguous fit, or no motion

2026-09-09. A 2 by 3 hole pattern matches itself when rotated by 180 degrees.
Removing the declared feeding direction left raw detection, missed holes and
fit residual identical, while hole identity dropped from 100 percent to 44
percent and fitted error rose from 0.020 mm to 37.6 mm. The residual cannot
see this failure. The system therefore produces no target when the fit is
ambiguous, and warns at teaching time if a taught pattern is symmetric.

## Clipped blobs are rejected without a threshold

2026-09-08. A hole cut off by the image border passed both the area and the
solidity filters while its centre moved by up to 3.36 mm, more than the whole
error budget. The planned pixel margin was dropped: whether a contour touches
the region boundary is a yes or no question and needs no tuned number.

## Surface brightness is a field, not a single value

2026-09-22. The detector assumed the plate was equally bright everywhere. Under
a one sided lighting gradient the hole count stayed right while positions moved
by 2.48 mm. Measuring brightness locally brought that to 0.121 mm and left the
undisturbed scene bit for bit identical. Noise tolerance got worse (breaking
point from sigma 45 to 30). That cost is recorded rather than hidden.

## Window size is swept, not guessed

2026-09-22. The brightness window is expressed in hole diameters, not pixels,
and chosen from a sweep of 2, 3, 4 and 6. At 4 the gradient breaking point is
best; larger windows approach the single value again.

## Test limits are tightened only after determinism is measured

2026-09-21. The accuracy limits in CI were 5 to 6 times looser than the
measured values, so the detector could have degraded that much unnoticed. Before
tightening them, repeated runs and separate processes were compared and agreed
to float noise. The limits now sit at about 1.6 times the measured values, and
macOS and Linux were later confirmed to print identical numbers.

## A passing fake hid a broken pause button

2026-09-21. Pause did not work: "no key pressed" was read as "continue", so the
arm resumed after about 30 ms. The tests used a fake that never produced that
case, and one test even asserted the wrong behaviour. The new tests drive the
real input function and were first run against the old code to confirm that
they fail there.

## Fatal means locked

2026-09-21. The design said a fatal error should stop and lock. The code broke
out of the target loop, then moved the arm home and started the next cycle. A
fatal error now ends the cycle with no further motion, and the session can only
be closed.

## A separate process instead of a thread

2026-09-09. Measurement first ran in a `QThread` and the window still froze,
because the renderer holds the GIL. A child process solved it and also made
cancellation safe.

## A rationale that did not survive measurement

2026-09-23. The measurement process was kept alive to avoid an assumed 2 s
reconnect cost per preview. Measured, the saving was 0.17 s. The design was
kept for other reasons (the arm connection is closed cleanly on exit), and the
log records that the original argument was wrong.

## Stop latency is measured

2026-09-24. Pressing Stop during teaching took 1.204 s to take effect, because
the stop flag was only checked while the arm moved. Checking it between frames
as well brought this to 0.05 to 0.50 s, bounded by the duration of one rendered
frame.

## The inspection says "look again" instead of guessing

Quality inspection returns pass, fail or look again. It chooses the third when
the image is saturated, when half of the holes appear defective at once, or
when a diameter disagrees with its neighbours. Passing a bad part is the most
expensive mistake, so doubt never becomes a pass.
