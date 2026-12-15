## 1. Why we are doing this project

The goal is not to build a robot arm. The arm is a tool.

The real goal: develop a capability that replaces expensive mechanical hardware in industry (fixtures, positioning systems, a precise arm, a separate measuring station) with software, and turn it into a software core that can be sold again and again.

The sentence we would tell a customer:

> "We do the same job with cheaper hardware, and software closes the gap."

Concrete counterparts of this thesis:

| Classical solution | Our solution |
|---|---|
| A custom fixture for every part | Position detection with a camera |
| Force-torque sensor | Motor current + a spring loaded tip |
| Expensive, high precision arm | Cheap arm + visual feedback |
| Separate measuring station | Inspection inside the cell |
| Calling the integrator when the product changes | The foreman teaches it in 10 minutes |

This project is the proof of that thesis.

### Three things the project should leave behind

1. Competence: having built a real robotic system end to end, covering kinematics, calibration, image processing, real time embedded work and integration. In this project all of it accumulates in one person (§11).
2. A reusable software core: independent of the hardware and adaptable to a new job through a settings file.
3. Proof: a working cell, measured numbers, a video. Something to show to a customer, a grant body or an investor.

---

