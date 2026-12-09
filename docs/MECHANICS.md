# Mechanical and Electronics Build Document

The working document of phases 12-13. PROJECT.md §5 says what is required; this
document says what is made of what, and to which size.

UNIT NOTE. This is a workshop document, dimensions are in mm and degrees. The
settings files (the rule of docs/CODING_RULES.md) stay in metres and radians;
the config counterpart is given in parentheses everywhere.

EVERY NUMBER IS LABELLED. The rule of the project: a measured number and an
estimate do not appear equal in the same table.

| Label | Meaning |
|---|---|
| **(M)** | Measured: a record and a tool exist in the repository |
| **(C)** | Calculated here: the formula is written and can be checked |
| **(D)** | To be read from the datasheet: not known yet |
| **(E)** | Estimate / pass-1 assumption: not measured, to be measured |

---

## 1. Dimensions of the arm

All of them come from `config/arm_design.yaml`. They were not written by hand,
`app/derive_design.py` derived them **(M)**.

| What | mm | config |
|---|---|---|
| Base surface → J2 axis (pedestal) | **150** | `arm.links.pedestal_m` |
| J2 → J3 (upper arm) | **153** | `arm.links.upper_arm_m` |
| J3 → J4 (forearm) | **153** | `arm.links.forearm_m` |
| J4 → flange face (wrist) | **70** | `arm.links.wrist_m` |
| Flange → TCP (screwdriver tip) | **60** | `config/tools/screwdriver_tip.yaml` |
| **Total reach (from the shoulder)** | **376** | derived |

Sections (printed body assumption, `design.body`):

| Part | Section mm | config |
|---|---|---|
| Pedestal / shoulder body | ⌀120 (radius 60) | `pedestal_radius_m: 0.060` |
| Upper arm | 50 × 40 | `upper_arm_section_m` |
| Forearm | 44 × 36 | `forearm_section_m` |
| Wrist tube | ⌀56 (radius 28) | `wrist_radius_m: 0.028` |

Joint limits, the range actually usable (after `position_margin_ratio: 0.98`) **(M)**:

| Joint | Type | Range (degrees) |
|---|---|---|
| J1 | yaw (vertical axis) | ±55.5 |
| J2 | pitch (shoulder) | −33.1 … +101.4 |
| J3 | pitch (elbow) | +31.0 … +156.6 |
| J4 | pitch (wrist) | −29.0 … +105.5 |
| J5 | roll (tool) | ±150.0 |

---

## 2. Mass budget and J2 torque

The one table that all the mechanical decisions hang on. The masses come from
`design.body`; for printed parts the effective density is 420 kg/m³ **(E)**.

| Part | Mass kg | Distance to J2 mm | J2 torque Nm **(C)** |
|---|---|---|---|
| Upper arm (printed) | 0.129 | 76.5 | 0.097 |
| J3 motor | 0.280 | 153 | 0.420 |
| Forearm (printed) | 0.102 | 229.5 | 0.230 |
| Wrist tube | 0.072 | 341 | 0.241 |
| J4 + J5 motors | 0.200 | 306 | 0.600 |
| Camera bracket | 0.080 **(E)** | about 376 | 0.295 |
| Tool (screwdriver tip) | 0.090 | about 376 | 0.332 |
| | | total | 2.215 |

This calculation reproduces the measurement in the repository, and that is the
reliability test of this document: `app/measure_torque.py` finds the worst
reachable torque over 273 poses as 2.2534 Nm **(M)**; the hand lever
calculation says 2.215 Nm. The difference is 1.7%, so the model holds.

Ceiling and margin **(M)**, with `force_margin_ratio: 0.80`:

| Reduction | J2 ceiling Nm | Worst torque Nm | Margin |
|---|---|---|---|
| 8:1 (today's assumption) | 2.00 | 2.2534 | 0.888, above the ceiling |
| 8:1, J3 motor moved to the shoulder | 2.00 | 1.8409 | 1.086 |
| 12:1, J3 motor moved to the shoulder | 3.04 | 1.8409 | 1.65 |
| 16:1, J3 motor moved to the shoulder | 4.00 | 1.8409 | 2.17 |

The one decision here is 12:1. Its reasoning is in §9; in short: at 8:1 the tip
presses 2.935 mm into the plate (budget 2.0 mm), at 12:1 0.505 mm, and the cost
is +2.9% in cycle time **(M)**.

---

## 3. Structural decision: metal core, printed shell

PROJECT.md §5: *"Every element in the load path is metal: shafts, bearings,
belts. Plastic is only the connecting bracket."* Today's model (everything a
printed box profile) violates this. The decision:

> The load path = aluminium flat plate + steel shaft. Plastic = covers,
> spacers, cable channels, belt guards. Plastic carries no load.

### Where metal goes, and where it does not

| Place | Metal? | Reasoning (with numbers) |
|---|---|---|
| Shoulder (J2) side plates | Yes, 4 mm Al | The bearing seat + the 149 N belt force + the motor heat are here. Two plates are about 0.15 kg and their mass is above the J2 axis, so the contribution to J2 torque is 0.029 Nm (C), that is, free |
| Pedestal / J1 plates | Yes, 4-5 mm Al | Below the J1 axis, the contribution to J2 torque is zero |
| Shafts, bearings, pulleys, belts | Yes | The §5 condition |
| A plate along the upper arm / forearm | No | It gains nothing and costs something, see below |
| Wrist tube | No | The load is small, packaging is tight |

Why metal inside the links was rejected. Two numbers:

1. There is no gain. The bending stiffness of a printed 50×40 box section is
   EI ≈ 350 N·m² **(C)** (E = 2 GPa **(D)**, 3 mm wall). With a 4 N load at the
   tip the deflection of a 153 mm cantilever is 0.013 mm **(C)**. The total
   error budget is 3.0 mm. (PROJECT.md §10 says 0.17 mm for section bending; the
   two numbers come from different load assumptions and should be reconciled in
   phase 12 step 1. Whichever it is, it is under 6% of the budget.)
2. It has a cost. Covering both links with a 3 mm plate means +0.275 Nm **(C)**
   of J2 torque. At 8:1 this lowers the margin from 1.086 to 0.94, below the
   ceiling. At 12:1 it is bearable but buys nothing.

Result: metal goes where there is no lever. The shoulder and pedestal are
metal; the arms stay printed.

### Thermal expansion rule: plastic is not clamped at both ends

Aluminium is 23 µm/m/K, ABS about 90 µm/m/K **(D)**. On a 153 mm part with a
heating of 40 °C:

| Material | Elongation **(C)** |
|---|---|
| Aluminium | 0.14 mm |
| ABS | 0.55 mm |
| difference | 0.41 mm |

0.41 mm is the whole of the 0.5 mm error allowance set aside for J2. A plastic
part is not bolted tightly to metal at both ends: it is fixed at one point and
the second hole is a slot.

---

## 4. Print plan: what from what, with which settings

Printer: Creality K1C, 220 × 220 × 250 mm, enclosed, 300 °C, hardened nozzle.

### Volume check

The 153 mm axis spacing, with the bearing seat at the ends and the pulley
allowance, is about 200-210 mm in the physical part. The bed diagonal is 311 mm
**(C)**, so it comes out as a single piece lying down. The part is not split,
so the share that every joint interface would take from the backlash budget does
not arise (PROJECT.md §14, the reasoning of "an AR4 base is not taken").

### Material choice

What decides is not breaking but creep: J2 holds the pose continuously, the
motor gives continuous holding torque, and the acceptance criterion is motor
≤ 60 °C after 30 min **(M)**. The glass transition of PETG is about 80 °C
**(D)**; at 60 °C it flows under continuous stress.

| Part | Material | Why |
|---|---|---|
| Shoulder module covers, around the motor seat | ASA or ABS-CF | Tg about 105 °C **(D)**; it has headroom at 60 °C |
| Upper arm, forearm | ASA | Carries a long term load (its own weight) |
| Wrist tube, flange | ASA | The tool and the camera bracket are here |
| Camera bracket | PETG | No load, no heat, easy to print |
| Cover, cable channel, belt guard, jig | PETG or PLA | Not load bearing |
| Reducer gear, cycloidal/harmonic | NOT PRINTED | PROJECT.md §5: in plastic it develops backlash and wears |

The enclosed body of the K1C is enough for ASA/ABS; there is no actively heated
chamber, so the bed is 100 °C + brim + the lid closed. PA-CF (carbon nylon) is
stiffer but absorbs moisture and the K1C has no dryer: not on the list for now.

### Print settings (structural parts)

| Setting | Value | Why |
|---|---|---|
| Nozzle | 0.6 mm hardened | Layer adhesion comes from the wall; printing the same wall with 0.4 takes 1.5 times longer |
| Wall | ≥ 3 mm (5 lines with a 0.6 nozzle) | Stiffness is in the wall, not in the infill |
| Infill | 25-30%, gyroid | Infill contributes to torsion too |
| Layer | 0.25-0.3 mm | Thick layer = good welding |
| Top/bottom | 5 layers | The surface the bolt head sits on |
| Speed | ≤ 120 mm/s | The K1C can do 600 mm/s; the aim here is welding, not speed |

### Print DIRECTION is a structural decision, not a slicer setting

A printed part is weak between layers. The rule:

- Long links are printed lying down. The layer planes contain the link axis, so
  bending stresses the layers in plane and does not separate them.
- A link printed vertically (Z) is forbidden. The layer planes are
  perpendicular to the axis and the bending stress tries to separate the layers
  directly.
- The bearing seat and bolt holes are oriented so that they are not loaded
  perpendicular to the layers, or that surface goes onto a metal plate (the
  preferred way).

### Connections in plastic

| What | How |
|---|---|
| Bolt seat | M3/M4 brass heat-set insert: no thread is cut in the plastic |
| Load carrying connection | None. The load goes from metal to metal |
| Metal-plastic interface | One fixed point + a slotted second hole (the thermal rule of §3) |

---

## 5. Metal parts list

### Plates (laser/waterjet cut, 2D: the cheapest metal part)

| Part | Material | Qty | Note |
|---|---|---|---|
| Shoulder (J2) side plate | Al 6061, 4 mm | 2 | Bearing seat + belt tensioner + motor seat |
| Pedestal / J1 plate | Al 6061, 5 mm | 2 | Lower and upper bearing carrier |
| Elbow (J3) side plate | Al 6061, 3 mm | 2 | Low load, thin plate |
| Tensioning shim / tensioner plate | Al, 3 mm | 4-6 | Belt tension adjustment |

Since it is 2D contour + holes no turning or milling is needed. A DXF comes
out of Fusion and goes to the cutting service.

### Shafts and bearings

Torsional stiffness is a binding constraint and it decides the diameter choice.
Shaft torsional stiffness k = G·J/L, G = 79 GPa, J = πd⁴/32 **(C)**:

| Diameter | k at 80 mm length (Nm/rad) | k at 40 mm length |
|---|---|---|
| 8 mm | 397 | 795 |
| 10 mm | 970 | 1940 |
| 12 mm | 2010 | 4020 |
| 15 mm | 4908 | 9816 |
| 20 mm | 15516 | 31032 |

The acceptance criterion is ≥ 1700 Nm/rad **(M)** and it is for the total
chain: shaft, belt, pulley connection and bearing preload are in series
(1/k_total = Σ1/kᵢ). So it is not enough for the shaft alone to give 1700, it
has to be far above.

The diameter is chosen according to the standard bearing bore: there is no
metric bearing for a shaft like 16 mm (the bores are 15 / 17 / 20).

| Joint | Shaft | Bearing | Size mm | k (at 80 mm length) **(C)** |
|---|---|---|---|---|
| J1 | no shaft, ⌀40 hub | 6808-2RS × 2 | 40×52×7 | a large diameter = stiff |
| J2 | 20 mm | 6904-2RS × 2 | 20×37×9 | 15516 Nm/rad |
| J3 | 15 mm | 6902-2RS × 2 | 15×28×7 | 4908 Nm/rad |
| J4 | 10 mm | 6800-2RS × 2 | 10×19×5 | 970 Nm/rad |
| J5 | 8 mm | 688-2RS × 2 | 8×16×5 | 397 Nm/rad |
| Idler pulley | 5 mm | 695-2RS × 2-4 | 5×13×4 | parallelogram cancellation (§9) |

J1 has a hub and not a shaft, and this is deliberate: the main load on J1 is
not torsion but the overturning moment. The total rotating mass is about 2.0 kg
and the horizontal centre of gravity about 150 mm, giving 2.94 Nm **(C)**. With
two 6808 bearings 40 mm apart, a radial load of 73 N falls on each, which is
trivial for that bearing. What decides is not bearing capacity but the spacing:
if the spacing halves the force doubles.

J2 has 20 mm for stiffness and not for strength. There is plenty of strength
already: an 8 mm steel shaft sees 30 MPa at 3.04 Nm, with a yield of about 400
MPa **(C)**, a 13 times margin. What binds is the stiffness budget of §9.

### Pulley and belt: 12:1, two stages

Above about 6:1 a single belt stage becomes difficult **(M)**, so two stages.
12:1 = 3:1 × 4:1. For GT2 (2 mm pitch) the pitch diameter = teeth×2/π **(C)**:

| Stage | Pulleys | Pitch diameter mm | Centre distance **(C)** | Belt | Belt force **(C)** |
|---|---|---|---|---|---|
| 1 (motor → intermediate shaft) | 20T → 60T | 12.73 → 38.20 | 58.6 mm | GT2 6 mm, 200 mm closed (100T) | 49 N |
| 2 (intermediate shaft → J2) | 20T → 80T | 12.73 → 50.93 | 67.3 mm | GT2 9 mm, 240 mm closed (120T) | 149 N |

In the second stage 6 mm GT2 runs out. 149 N is above the continuous working
stress for a 6 mm section (the exact limit will be read from the Gates table
**(D)**) but the order of magnitude is clear. The second stage is 9 mm GT2 or
HTD-3M 9/15 mm.

The total axis of the two stages is 126 mm **(C)**; this is the length budget
of the shoulder module and the real packaging problem of CAD.

The pulley is not held on the shaft with a set screw. The motion lost until the
set screw seats on the shaft comes directly out of the 0.076° backlash budget.
A clamping hub or a key.

### Fasteners

| What | Size |
|---|---|
| Bolt | M3 and M4 socket head, various lengths |
| Brass heat-set insert | M3, M4 |
| Shaft collar | 8 / 10 / 15 / 20 mm |
| Clamping hub | according to the pulley bore |

---

## 6. Gravity balancer: no longer an option

PROJECT.md §5 says two things at once and the contradiction between them is not
written in the document:

1. *"Hardware emergency stop: it cuts motor power independently of software"*
2. The gravity torque of J2 is 1.84-2.25 Nm **(M)**

When power to a stepper motor is cut the holding torque is zero. So in today's
specification an emergency stop means the arm collapsing onto the plate. The
balancer is not a thermal improvement but a precondition of the emergency stop.

The type choice makes itself by numbers **(C)** (to balance 2.25 Nm):

| Solution | Size needed | Cost |
|---|---|---|
| Counterweight, 80 mm behind J2 | 2.87 kg | Heavier than the whole arm; it loads the J1 bearing and the inertia |
| Counterweight, 150 mm behind | 1.53 kg | Still cannot be packaged |
| Gas spring / extension spring, 30 mm lever | 75 N | About 0.1 kg. The force of a gas spring is constant, the torque varies with cos(θ) |

The choice: an extension spring, with zero-free-length geometry. If the spring
is attached along a line through the J2 axis its moment varies almost exactly
with cos(θ), that is, it follows gravity at all angles. A gas spring is simpler
but has a constant force; a cam is needed for the cos(θ) match.

The side gain is measured: the balancer lowers the continuous holding current →
the motor temperature falls → the 60 °C criterion gets easier → the creep risk
of the plastic falls. PROJECT.md §13 already says this.

---

## 7. Electronics

The binding conditions of PROJECT.md §5 (they do not change), with a part class on top:

### Motor and driver

| What | Choice | Reasoning |
|---|---|---|
| Motor | NEMA17, holding torque about 0.45 Nm, 24 V | The model runs with 0.314 Nm **(E)** (the derated value) |
| J2 driver | TMC5160 | What binds is not the peak but the continuous holding current: 60-70% of rated torque at 8:1, about 40% at 12:1 **(M)** |
| J1, J3-J5 driver | TMC2209 (UART) | The load is low |
| Microstepping | 1/16 or 1/32 | For vibration, not for resolution |

Resolution check **(C)**: a full step is 1.8°, at 12:1 0.15° at the output → 0.98
mm at a 376 mm lever. A third of the 3.0 mm budget. Microstepping divides this
but under load the real position is told by the output encoder.

### Encoder: accuracy is the issue, not resolution

§5: *"Absolute position feedback at the output of every joint."*

The class: a magnetic absolute encoder + a diametral magnet (the AS5047P /
AS5048A / MT6701 class), seated on the joint output shaft.

| | Angle | At 376 mm **(C)** | Against the 0.50 mm allowance of J2 |
|---|---|---|---|
| 14 bit resolution | 0.022° | 0.14 mm | passes comfortably |
| Uncalibrated accuracy | 0.2-0.5° **(D)** | 1.3-3.3 mm | 3-7 times the allowance, blows the budget |

The threshold test is this: the acceptance criterion is backlash ≤ 0.076°
**(M)**. If the uncalibrated error in the datasheet is larger than this, and it
will be, a correction table per axis is compulsory. That error is largely
repeatable (magnet axis offset + nonlinearity), that is, it can be calibrated.

The effect of this on the plan: encoder calibration has to enter phase 16 as a
separate job, with the acceptance threshold "residual error after correction
≤ 0.076°". Today it is not in the plan.

### Control board

| What | Choice | Reasoning |
|---|---|---|
| MCU | STM32G4 or F4 (start with a Nucleo) | §5: step generation with timer + DMA, not with a software loop |
| Encoder line | SPI, 1 MHz, a short shielded cable: try this first | §5 forbids I2C over long distances, not SPI. The distance is about 400 mm, borderline |
| If it does not hold | A small MCU per joint + CAN | Moving to CAN without measuring would mean paying an unmeasured cost up front |
| Computer ↔ board | USB CDC | 5 joints × 8 bytes + header ≈ 6.4 kB/s **(C)** at 100 Hz. Bandwidth is not the problem, jitter is |

### Power and safety

| What | Choice | Reasoning |
|---|---|---|
| Motor line | 24 V, about 200 W | 24 V keeps the torque at high speed |
| Logic line | 5 V, a separate regulator | §5: the lines are separate, with a common ground at a single point |
| Emergency stop | Relay/contactor, cuts only the motor line | The logic stays up, so the absolute encoder position is not lost and no homing is needed after the stop |
| Brake | The balancer spring (§6) | Otherwise the arm falls at emergency stop |
| Limit switch | 1 per axis, normally closed | With an absolute encoder it is for the limit, not for the reference |
| Wiring | Moving lines have connectors, inside a chain | §5: it will be serviceable |

---

## 8. Acceptance criteria and the measurement fixture

The four criteria of phase 12 step 1 **(M)**, plus a fifth I propose:

| # | Criterion | Angle/number | At the TCP **(C)** | How it is measured |
|---|---|---|---|---|
| 1 | Torsional stiffness ≥ 1700 Nm/rad | n/a | 0.41 mm | With the arm horizontal hang 0.5 kg at the tip (= 1.844 Nm), read the deflection with a dial indicator |
| 2 | Backlash ≤ 0.076° | 1.33 mrad | 0.50 mm | The protocol of §9: approach the same pose 30 times from two directions, take the difference |
| 3 | Motor ≤ 60 °C, holding for 30 min | n/a | n/a | IR thermometer or thermocouple, on the housing |
| 4 | Section bending | computed 0.17 mm / 0.013 mm **(C)** | n/a | With the same 0.5 kg load, from the middle of the link |
| 5 | Creep: PROPOSED, not in the plan | n/a | n/a | In the same run as measurement 3: read the dial indicator at t=0 and t=30 min. Free |

Why 5 is needed: the other four are instantaneous measurements. A module that
drifts 0.1 mm in 30 minutes under load passes all four and is no use in
reality. The thermal test already runs for 30 minutes; the only cost is leaving
the dial indicator there.

### Tool list

| Tool | What for |
|---|---|
| Dial indicator 0.01 mm + magnetic base | Criteria 1, 2, 4, 5. 0.01 mm measures the 0.50 mm backlash with 2% resolution **(C)** |
| Calibrated weight 0.5 kg | Criteria 1 and 4 (it produces 1.844 Nm) |
| Caliper 0.01 mm | Print tolerance, TCP offset |
| IR thermometer or thermocouple | Criterion 3 |
| Logic analyzer | PROJECT.md §6: "phase 13, do not skip". Step signal jitter |
| An adjustable torque wrench (small) | So that belt tension is repeatable |

---

## 9. Reasoning: for the reader who wants it

### Why 12:1

`app/measure_dynamic_torque.py --ratio`, 20 rounds / 60 descents **(M)**:

| Ratio | J2 ceiling | Effective speed | Overshoot deepest | Against the damping budget (2.0 mm) | Round time |
|---|---|---|---|---|---|
| 8:1 | 2.00 Nm | 1.80 rad/s | 2.935 mm | 147%, EXCEEDS | 22.25 s |
| 12:1 | 3.04 | 1.56 | 0.505 mm | 25% | 22.89 s (+2.9%) |
| 16:1 | 4.00 | 1.17 | 0.122 mm | 6% | 24.75 s (+11%) |
| 20:1 | 5.04 | 0.93 | about 0 | about 0% | 26.70 s (+20%) |

Up to 24:1 there is no scan error at any ratio; the feared speed cost did not
arrive as a failure, it arrived as cycle time. 12:1 is almost free. Going up to
16:1 is a pulley change and not a part change: the door is left open.

### Stiffness is a BUDGET, not a single number

1700 Nm/rad is for the total chain. The terms are in series: shaft + belt +
pulley connection + bearing preload + plate. If four terms shared equally each
would have to be 4 × 1700 = 6800 Nm/rad **(C)**, and this is easily met with a
16 mm shaft at 80 mm length (20 mm shaft → 15516); for the belt it asks about
10500 N/mm of axial spring constant on a ⌀50.93 pulley **(C)**. This is hard.

The 20 mm J2 shaft meets this budget by itself with a wide margin (15516 vs
6800), so the expensive term of the chain is not the shaft but the belt.

This is why the following measurement must be run before phase 12: the 1700
comes from the acceptance of a 0.5 mm deflection at the FULL torque of J2. But
most of the gravity torque is repeatable and is removed by calibration. What
causes error is the part of the torque that varies inside the working volume.
`app/measure_torque.py` already sweeps 273 poses; if the range of the torque
and not its maximum is reported, the required stiffness can fall considerably.

Until it is measured the design follows 1700. This is not permission to loosen
it, it is a measurement to be run. So as not to win in simulation and lose in
reality (the rule of PROJECT.md §14) the number is measured first and spent after.

### The cost of moving the J3 motor to the shoulder

Driving J3 by belt from the J2 frame couples the two axes (parallelogram
effect: when J2 turns, J3 turns too) **(M)**. Two solutions:

1. Cancel it mechanically with an idler pulley: the 695-2RS in the parts list
   is for this job.
2. Absorb it in the joint mapping with a linear term. Because the term is
   linear, the closed form IK is not affected (`kinematics/analytic.py`); its
   counterpart is written into the MCU mapping of phase 14.

---

## 10. Decisions left open

| # | Question | Who/what decides |
|---|---|---|
| 1 | Is the effective density really 420 kg/m³ **(E)** | Print a test coupon + weigh it. The whole table of §2 hangs on this |
| 2 | ASA or ABS-CF | Coupon printing: which comes out of the K1C without warping |
| 3 | 2nd stage belt: 9 mm GT2 or HTD-3M | The 149 N limit from the Gates table **(D)** |
| 4 | The encoder part and its uncalibrated error | Datasheet **(D)**, then a measurement of the correction table |
| 5 | Encoder line SPI or CAN | Build SPI, measure with the logic analyzer |
| 6 | Balancer: the extension spring geometry | CAD; the spring attachment passes through the shoulder body and cannot be added later |
| 7 | 12:1 or 16:1 | Start with 12:1; it can be raised with a pulley change |

---

## 11. Order

1. Coupon measurements, before any money is spent and before CAD. Effective
   density (weigh), bending by layer direction, creep over 30 min under load. The
   resulting numbers are written into `config/arm_design.yaml` and the §3
   regression is run again. If 420 drifts, the margin table drifts too.
2. The CAD of the shoulder (J2) module: 12:1 two stages, a metal side plate, the
   balancer spring attachment included. Output: DXF (to the cutting service) +
   STL (to the printer).
3. A single axis test stand: the J2 module + motor + driver + encoder. The five
   acceptance criteria are measured here. The results go to the backlash table
   of PROJECT.md §9.
4. Board design: drawing the pinout for a known mechanism is cheaper than
   drawing it for a guess. The delivery condition of §5: a working board,
   the pinout, a protocol document.
