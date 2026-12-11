"""The recipe change request of the inspection process, without spawning a process or physics.

`_serve_requests` reads from a queue and writes to a queue; an ordinary
`queue.Queue` is enough. The end to end trial with a real connection was done with
screenshots by hand.
"""

from __future__ import annotations

import queue

import pytest

from common import settings
from common.settings import SettingsError
from ui import inspection_process


@pytest.fixture(scope="module")
def cfgs():
    return settings.load("vision.yaml"), settings.load("cell.yaml")


def test_build_inspector_reports_name_and_hole_count(cfgs):
    vision_cfg, cell_cfg = cfgs
    inspector, name, quantity = inspection_process._build_inspector(
        None, "parts/plate_small.yaml", vision_cfg, cell_cfg
    )
    assert inspector is not None and name and quantity == 6


def test_build_inspector_missing_recipe_raises_settings_error(cfgs):
    vision_cfg, cell_cfg = cfgs
    with pytest.raises(SettingsError):
        inspection_process._build_inspector(None, "parts/none.yaml", vision_cfg, cell_cfg)


def _run(requests, cfgs, inspector="OLD"):
    vision_cfg, cell_cfg = cfgs
    incoming, outgoing = queue.Queue(), queue.Queue()
    for i in requests:
        incoming.put(i)
    incoming.put((inspection_process.REQUEST_SHUTDOWN,))
    inspection_process._serve_requests(
        incoming, outgoing, inspector, None, cell_cfg, None, vision_cfg
    )
    answers = []
    while not outgoing.empty():
        answers.append(outgoing.get())
    return answers


def test_recipe_request_returns_recipe_message(cfgs):
    answers = _run([(inspection_process.REQUEST_RECIPE, "parts/plate_small.yaml")], cfgs)
    assert answers[0][0] == inspection_process.MESSAGE_RECIPE and answers[0][2] == 6


def test_broken_recipe_returns_error_and_process_lives(cfgs):
    answers = _run(
        [
            (inspection_process.REQUEST_RECIPE, "parts/none.yaml"),
            (inspection_process.REQUEST_RECIPE, "parts/plate_small.yaml"),
        ],
        cfgs,
    )
    assert [c[0] for c in answers] == [
        inspection_process.MESSAGE_ERROR,
        inspection_process.MESSAGE_RECIPE,
    ]
