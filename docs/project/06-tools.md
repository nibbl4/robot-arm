## 6. Tools

### To be installed now

| Area | Tool | Installation |
|---|---|---|
| Simulation | PyBullet | `pip install pybullet` |
| Numerics | NumPy | `pip install numpy` |
| Image processing | OpenCV | `pip install opencv-python` |
| Writing code | VS Code + Python extension | n/a |
| Version control | Git + GitHub | n/a |
| Task tracking | GitHub Issues + Projects | n/a |

### To be added as the phases advance

| Area | Tool | When |
|---|---|---|
| CAD | Fusion | Phase 12 |
| Slicing | OrcaSlicer / PrusaSlicer | Phase 12 |
| Mesh simplification | Blender / MeshLab | Phase 8 (URDF) |
| Firmware | C, STM32CubeIDE or PlatformIO | Phase 14 |
| Signal debugging | Logic analyzer | Phase 13 (do not skip) |
| Automated tests | GitHub Actions | ☑ set up (phase 4) |
| Interface | cv2 window, `app/panel.py` (§14). The presentation layer will change in phase 17: teaching needs text input and `cv2.waitKey` cannot provide it. Because the screen data is kept apart from the presentation in `skills/summary.py`, only the presentation changes | ☑ Phase 11 · ☐ Phase 17 |

### To be evaluated (not now)

| Tool | When it makes sense |
|---|---|
| MuJoCo | When realism of contact physics is needed |
| ROS 2 Jazzy + Gazebo | When sensor simulation and record/replay are needed |
| Docker | At CI and at delivery to the customer |
| NVIDIA Isaac Sim | If synthetic image data is needed |

### Environment

- `venv` + a pinned `requirements.txt`
- The development environment and CI use the same Python version
- At least one machine runs Ubuntu 24.04, because the robot computer will be that later

Setup:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/pytest            # tests, does not open a window
.venv/bin/python app/demo.py
```

macOS note: PyPI has no ready made PyBullet package for macOS, so it is built
from source (about 5 minutes). The old zlib inside PyBullet clashes with the
current macOS SDK (the `fdopen` macro breaks `stdio.h`); the build is done like
this:

```bash
CFLAGS="-Dfdopen=fdopen" CXXFLAGS="-Dfdopen=fdopen" .venv/bin/pip install -r requirements.txt
```

PyBullet 3.2.7 does not build with Python 3.14; use Python 3.9–3.12.

Docker is not entered for now: the simulator opens a window, and getting a GUI out of a container means X11/GPU trouble. A project starting from zero spends its first two weeks on Docker and not on the robot.

---

