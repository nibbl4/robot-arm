"""Tests of arm connection ownership (phase 19, 6c).

A real cell has one arm, and the simulation hides it: sim/pybullet_driver.py opens
its own `BulletClient` on every `connect()`, so two drivers connect to two separate
universes and both work. With a real driver (phase 15) the same serial port either
clashes or refuses the second one.

Today this actually happens on the path from the panel to teaching: app/panel.py
connects its own arm, opens the teaching window without releasing it, and the
measurement process builds its own arm through skills/teaching.py.

These tests do not open PyBullet. The repository had no fake driver deriving from
`RobotDriver` at all: the `FakeArm` of tests/test_skills.py does not even have
`connect`/`disconnect`, because what had been tested until now was always motion,
not the life cycle. `FakeDriver` closes that gap and implements the whole abstract
interface; if a method is added, this file stops working and says so.
"""

from __future__ import annotations

from typing import Sequence

import pytest

from driver import base as driver_base
from driver.base import (
    DriverError,
    Pose,
    RobotDriver,
    RobotState,
    StatusCode,
)


class FakeDriver(RobotDriver):
    """A driver implementing all of `RobotDriver` that connects to nothing."""

    def __init__(self, name: str = "fake") -> None:
        self._name = name
        self._is_open = False
        self._state = StatusCode.OFF

    # --- life cycle: this is what is tested ---
    def connect(self) -> None:
        if self._is_open:
            return
        driver_base.register_connection(self, self._name, strict=self.strict)
        self._is_open = True
        self._state = StatusCode.READY

    def disconnect(self) -> None:
        driver_base.release_connection(self)
        self._is_open = False
        self._state = StatusCode.OFF

    strict = False

    # --- the rest of the contract: not tested, has to exist ---
    def get_state(self) -> RobotState:
        return RobotState(
            state=self._state,
            joint_angles_rad=(0.0,) * 5,
            tip_pose_in_base=Pose.from_rpy((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            timestamp_s=0.0,
        )

    def move_joints(self, angles_rad: Sequence[float]) -> None:
        pass

    def move_to_pose(self, pose_in_base: Pose) -> None:
        pass

    def move_linear(self, pose_in_base: Pose) -> None:
        pass

    def is_done(self) -> bool:
        return True

    def stop(self) -> None:
        pass

    def forward_kinematics(self, angles_rad: Sequence[float]) -> Pose:
        return Pose.from_rpy((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))

    def inverse_kinematics(self, pose_in_base: Pose, seed_rad: Sequence[float]):
        return tuple(seed_rad)

    def set_tip_offset(self, offset_pose_in_flange_frame: Pose) -> None:
        pass

    def joint_limits_rad(self) -> tuple[tuple[float, float], ...]:
        return ((-3.14, 3.14),) * 5


@pytest.fixture(autouse=True)
def clean_record():
    """Every test starts with a clean registry and leaves no trace behind.

    The registry is module global; a leaked entry makes the next test look like a
    "second connection" and the tests become dependent on run order.
    """
    driver_base._open_connections.clear()
    yield
    driver_base._open_connections.clear()


def test_single_connection_is_silent(caplog) -> None:
    """A single arm connection is normal; it must not warn."""
    arm = FakeDriver()
    with caplog.at_level("WARNING"):
        arm.connect()
    assert "second_arm_connection" not in caplog.text
    assert driver_base.open_connection_names() == ("fake",)


def test_second_connection_warns(caplog) -> None:
    """A second connection opens in the default mode but does not stay silent.

    If it stayed silent, the cause of the error seen in a real cell would be written
    nowhere.
    """
    first_one, second = FakeDriver("panel"), FakeDriver("teaching")
    first_one.connect()
    with caplog.at_level("WARNING"):
        second.connect()
    assert "second_arm_connection" in caplog.text
    # The warning must name both owners: saying which one stayed is not enough alone.
    assert "panel" in caplog.text and "teaching" in caplog.text
    assert set(driver_base.open_connection_names()) == {"panel", "teaching"}


def test_strict_mode_rejects_second_connection() -> None:
    """With `cell.single_arm_connection: true` a second connection raises."""
    first_one = FakeDriver("panel")
    first_one.connect()

    second = FakeDriver("teaching")
    second.strict = True
    with pytest.raises(DriverError, match="second connection"):
        second.connect()


def test_disconnect_releases_and_next_is_clean(caplog) -> None:
    """A released arm must not block reconnecting: the handover path."""
    first_one = FakeDriver("panel")
    first_one.connect()
    first_one.disconnect()
    assert driver_base.open_connection_names() == ()

    second = FakeDriver("teaching")
    second.strict = True  # must pass even in strict mode: there is no open connection
    with caplog.at_level("WARNING"):
        second.connect()
    assert "second_arm_connection" not in caplog.text


def test_context_manager_releases_on_exception() -> None:
    """The `__exit__` → `disconnect()` path must drop the registration.

    The `with` support of `driver/base.py` came up on 2026-09-21 because of a leak: an
    arm left connected and powered. If the registry were not cleared on that path too,
    every later connection would raise a false alarm.
    """
    with pytest.raises(ValueError):
        with FakeDriver("panel"):
            raise ValueError("let the body raise")
    assert driver_base.open_connection_names() == ()


def test_double_disconnect_is_not_an_error() -> None:
    """Contract of `disconnect()`: calling it when already closed is not an error."""
    arm = FakeDriver()
    arm.connect()
    arm.disconnect()
    arm.disconnect()
    assert driver_base.open_connection_names() == ()


def test_forgotten_driver_raises_no_false_alarm(caplog) -> None:
    """A driver garbage collected without `disconnect()` must not stay registered.

    If it stayed, the registry would raise its own false alarm: one forgotten driver
    would make every later connection look like a "second connection". Solved with a
    weak reference.
    """
    import gc

    FakeDriver("forgotten").connect()
    gc.collect()

    second = FakeDriver("panel")
    with caplog.at_level("WARNING"):
        second.connect()
    assert "second_arm_connection" not in caplog.text
    assert driver_base.open_connection_names() == ("panel",)


def test_fake_driver_implements_whole_interface() -> None:
    """If a method is added to the abstract interface, this file must say so.

    If `FakeDriver()` can be built, all abstract methods of `RobotDriver` are
    implemented; Python will not build it otherwise.
    """
    assert isinstance(FakeDriver(), RobotDriver)
    assert not getattr(RobotDriver, "__abstractmethods__", set()) - set(
        dir(FakeDriver)
    )


# --- the --gui leak ------------------------------------------------------


def test_measurement_child_opens_no_window() -> None:
    """`panel.py --gui` also opened a GUI for the teaching measurement; the child turns it off.

    The measured path: app/panel.py writes `--gui` into `_cell_cfg` and passes the same
    dictionary to the teaching window; no link in the chain turned it back. The result
    was a second PyBullet window the operator did not expect, and in a process where
    they could not see the arm.

    Tested without calling the body of the child: `run()` really tries to connect, and
    we only look at what became of the setting in the child.
    """
    import multiprocessing

    from ui import measurement_process

    cell_cfg = {
        "simulation": {"gui": True, "real_time": True},
        "log": {"level": "WARNING"},
    }
    request = multiprocessing.Queue()
    answer = multiprocessing.Queue()
    try:
        request.put((measurement_process.REQUEST_SHUTDOWN,))
        measurement_process.run(request, answer, multiprocessing.Event(), {}, cell_cfg, {})
    except BaseException:
        # Setup may fail with this fake setting; what is tested is the line that runs
        # before that.
        pass
    finally:
        request.close()
        answer.close()

    assert cell_cfg["simulation"]["gui"] is False
    assert cell_cfg["simulation"]["real_time"] is False
