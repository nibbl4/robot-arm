# Architecture

## Layers

```
Operator interface          ui/   app/
        |
Application logic           config/scenarios/ (job recipes)
        |
Skills                      skills/  scan, move, touch, inspect, teach
        |
Vision and kinematics       vision/   kinematics/
        |
------- hardware independence boundary -------
        |
Driver interfaces           driver/
       / \
 Simulation   Hardware
   sim/
```

Nothing above the boundary knows what is connected below it. The concrete
driver is chosen in one place, `common/factory.py`, from
`config/cell.yaml`.

## Interfaces

| Interface | Responsibility | Implementations today |
|---|---|---|
| `RobotDriver` | Move to a pose, report state, stop, forward and inverse kinematics | PyBullet simulation |
| `Camera` | Deliver a frame, intrinsics and pose | PyBullet virtual camera, Android phone over USB |
| `Detector` | Turn a frame into a list of objects in world coordinates | Classical OpenCV plate detector |

An interface does not leak the vocabulary of the layer below. `RobotDriver`
talks about where the tool tip is, not about motor steps. `Detector` returns
calibrated world coordinates, not pixels.

There is no physical arm driver yet. The phone camera is the first real
hardware behind these interfaces.

## From frame to motion

1. The camera is mounted on the arm. The arm moves to a scan pose and grabs a
   frame.
2. The detector finds the plate and its holes and projects them onto the work
   surface (`vision/plate_detector.py`, `vision/projection.py`).
3. The matcher fits the part model to all detections at once
   (`vision/matcher.py`). This gives the part pose and the identity of each
   hole. The detector alone cannot tell a pin hole from a screw hole; the part
   recipe does.
4. Targets are produced only if the fit is unambiguous
   (`skills/targets.py`). On a symmetric part with no feeding direction
   declared, the system produces no target instead of guessing.
5. A collision check runs before the motion (`skills/guard.py`). It uses a
   geometric model that does not depend on PyBullet, so it can run with real
   hardware.
6. The arm approaches freely, then descends and retracts in a straight line.

## Parts are data

A part type is a YAML recipe under `config/parts/`. An operator creates one by
declaring what can be measured with a caliper (plate size, hole diameter, type
of each hole) and letting the system measure the hole positions.

The recipe separates `part.*`, the physical facts about the part, from
`simulation.*`, which only affects how the scene is drawn. The vision layer
never reads the second.

## Processes

The Qt interface runs camera and arm work in child processes. This was decided
from a measurement: PyBullet's software renderer does not release the GIL
during `getCameraImage`, so with a `QThread` the window was blocked for 6.56 s
of a 7.2 s measurement. A separate process also can be terminated safely, which
a running thread cannot.

The skill layer asks the operator questions through a small contract
(`skills/gate.py`) that knows nothing about Qt, OpenCV or how the answer is
transported.

## Failure handling

The job recipe assigns each failure reason to a class.

| Class | Example | Reaction |
|---|---|---|
| Recoverable | Target not reached, timeout | Retry, then skip |
| Needs intervention | Nothing detected, no inverse kinematics solution, collision risk | Ask the operator |
| Fatal | Driver error | Stop and lock |

The emergency stop is deliberately not implemented in software. It belongs to
the hardware, and a software state that claims otherwise would be misleading.

## Enforced boundaries

`tests/test_architecture.py` reads the source tree and fails if Qt is imported
outside `ui/`, if the skill layer imports OpenCV, or if a child process
module pulls in Qt.
