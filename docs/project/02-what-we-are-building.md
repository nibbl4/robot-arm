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

