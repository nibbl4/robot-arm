"""Defective part scenarios in simulation, for testing the quality inspection.

This table belongs to the simulation: in a real cell the part brings the
defect, we do not draw it. It has two users: `app/measure_quality.py`
(measurement) and the screen process (the operator saying "bring a defective
part" in simulation).

Hole addresses follow the `plate_small` recipe: (0,0) is the pin hole, (1,1) a
screw hole. Another part gets a table written for its own addresses.

The `expected` field is the finding name the quality verdict has to report
(`skills/quality.py: FINDING_*`). The sim layer does not import the skill layer,
hence plain text; `tests/test_quality.py` checks that the two stay the same.
"""

from __future__ import annotations

from typing import Optional

PIN = [0, 0]
SCREW = [1, 1]

# (name, filled_holes, defects, expected finding | None = good)
SCENARIOS: list[tuple[str, list, list, Optional[str]]] = [
    ("intact", [PIN], [], None),
    ("screw_not_drilled", [PIN], [{"row_col": SCREW, "type": "not_drilled"}], "not_drilled"),
    ("shift_0.5mm", [PIN], [{"row_col": SCREW, "type": "shifted", "value": 0.0005}], "shifted"),
    ("shift_1mm", [PIN], [{"row_col": SCREW, "type": "shifted", "value": 0.001}], "shifted"),
    ("shift_2mm", [PIN], [{"row_col": SCREW, "type": "shifted", "value": 0.002}], "shifted"),
    ("shift_4mm", [PIN], [{"row_col": SCREW, "type": "shifted", "value": 0.004}], "shifted"),
    (
        "diameter_x1.10",
        [PIN],
        [{"row_col": SCREW, "type": "oversized", "value": 1.10}],
        "wrong_diameter",
    ),
    (
        "diameter_x1.25",
        [PIN],
        [{"row_col": SCREW, "type": "oversized", "value": 1.25}],
        "wrong_diameter",
    ),
    (
        "diameter_x1.50",
        [PIN],
        [{"row_col": SCREW, "type": "oversized", "value": 1.50}],
        "wrong_diameter",
    ),
    ("pin_missing", [], [], "wrong_content"),
    ("screw_filled", [PIN, SCREW], [], "wrong_content"),
]


def find(name: str) -> tuple[str, list, list, Optional[str]]:
    for scenario in SCENARIOS:
        if scenario[0] == name:
            return scenario
    raise KeyError(f"unknown defect scenario: {name}")
