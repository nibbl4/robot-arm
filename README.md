# Robot Arm: fixtureless hole finding and inspection

A plate with holes is dropped on a table at any position and angle. The system
finds it with a camera, identifies every hole, drives a 5 axis arm down onto
each target and checks whether the part is good.

![Operator screen showing a failed part with one shifted hole](docs/img/inspection-fail.png)

*A part with one hole shifted by 2 mm, measured as 1.97 mm and rejected. The
interface is currently in Turkish: KALDI means fail, GEÇTİ means pass.*

## The problem

In industry this job is usually solved with hardware: a custom fixture for each
part, a precise and expensive arm, and a separate measuring station. This
project asks how much of that can be replaced by software, using a cheap arm, a
camera and visual feedback. When the product changes, an operator should be
able to teach the new part in minutes without calling an integrator.

## What it does

- Locates the plate and its holes from a single view, with no fixture
- Fits the part model to the detections, so each hole gets an identity
- Moves to each target with a collision check before every motion
- Inspects the part: pass, fail or look again, naming the defective hole
- Teaches new part types from a few caliper measurements
- Includes camera calibration and measurement tools

## Results

Measured in simulation. The clearance available for positioning error is 3.0 mm.

| Measurement | Result |
|---|---|
| Tool tip error at touch-down, 300 touch-downs | 0.050 mm mean, 0.572 mm worst |
| Hole detection error, 600 holes at random placements | 0.047 mm mean, 0.197 mm worst |
| Missed holes and wrong hole visits | 0 |
| Quality inspection, 100 defective and 10 good parts | all classified correctly |
| Cycle time | 6.69 s per hole |

Method, conditions and weak points are in [docs/RESULTS.md](docs/RESULTS.md).

## Getting started

Python 3.9 is required.

```bash
python3.9 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

On macOS, PyBullet is compiled from source and its bundled zlib clashes with
recent SDKs, so install with these flags instead:

```bash
CFLAGS="-Dfdopen=fdopen" CXXFLAGS="-Dfdopen=fdopen" .venv/bin/pip install -r requirements.txt
```

Then open the operator screen:

```bash
.venv/bin/python app/operator_arayuz.py
```

Other entry points:

```bash
.venv/bin/pytest tests/ -q
.venv/bin/python app/senaryo.py --tur 20
.venv/bin/python app/olcum.py
.venv/bin/python app/kalite_olcum.py
```

These run the tests, the end to end cycle (20 rounds), the detection
measurement and the inspection measurement.

## Design

```
operator interface  ->  skills  ->  vision and kinematics
                                          |
                        driver interfaces (RobotDriver, Camera)
                             |                      |
                         simulation             hardware
```

The layers above the driver interfaces do not know whether they are talking to
the simulator or to hardware, and tests enforce the main boundaries. The
details are in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), and the reasoning
behind the less obvious choices is in [docs/DECISIONS.md](docs/DECISIONS.md).

Built with Python, OpenCV, NumPy, PyBullet and PySide6.

## Repository layout

| Folder | Contents |
|---|---|
| `driver/` | Hardware interfaces and the phone camera driver |
| `sim/` | Simulated arm, camera and scene |
| `vision/` | Detector, model matching, projection |
| `kinematics/` | Frames, hand-eye calibration, collision model, URDF generator |
| `yetenek/` | Skills: scan, move, touch, inspect, teach |
| `arayuz/` | Qt operator interface |
| `app/` | Entry points and measurement tools |
| `config/` | Every tunable value, including part recipes |
| `tests/` | Automated tests |

## Status and limits

- The arm exists only in simulation. Mechanical build and its driver are not
  done yet.
- A real camera (an Android phone over USB) already works behind the same
  camera interface.
- Simulation does not model backlash, compliance or friction, so real errors
  will be larger.
- The tool presses into the plate more than allowed because one joint lacks
  torque. The fix is a gear ratio change, quantified in
  [docs/RESULTS.md](docs/RESULTS.md).
- Documentation is in English. Code, comments and the operator interface are in
  Turkish.

## Further reading

- [docs/CODING_RULES.md](docs/CODING_RULES.md): conventions used in the code
- [docs/PROJE.md](docs/PROJE.md): full project log (Turkish)
- [docs/MEKANIK.md](docs/MEKANIK.md): mechanical and electronics design (Turkish)
