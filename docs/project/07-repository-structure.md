## 7. Repository structure

```
robot-arm/
  docs/          specification, protocol, interface documents, this file
  urdf/          robot description and STL files
  sim/           simulation driver
  driver/        driver interfaces (RobotDriver, Camera) and the real hardware driver
  common/        settings reading, logging, driver factory
  kinematics/    FK, IK, calibration
  vision/        image processing
  skills/        skill layer (scan, go, touch, target selection)
  app/           application logic, operator panel, measurement and calibration tools
  config/scenarios/  scenario recipes (not code, an ordering of skills)
  config/        robot.yaml, cell.yaml, parts/, calib/
  firmware/      STM32 code (to be opened in phase 14, absent today)
  tests/         automated tests
  requirements.txt
```

`sim/` and `driver/` implement the same interface. The rest of the project does not know which one is connected.

The concrete implementation is chosen only in `common/factory.py`; `driver.kind`
in `config/cell.yaml` says which driver will be built. The upper layers never
import a name like `sim.pybullet_driver` anywhere.

---

