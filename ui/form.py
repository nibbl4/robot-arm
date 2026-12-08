"""The pure form of the teaching form: from text boxes to a `Declaration`, without Qt.

The same split as between `skills/summary.py` and `app/screen.py`. What is tested
is not how the window draws but what it decides: which field is missing, which
number is invalid, whether a declaration could be built. Importing this file does
not require PySide6, so its tests run without opening a window (the pattern of
tests/test_panel.py).

Units: millimetres and degrees on screen, metres and radians in the core.

docs/CODING_RULES.md says "units are metres and radians", which applies to code
and settings; this is the presentation layer and the only place the conversion is
done. The reason is practical: the operator looks at a caliper and the caliper
says 12.0 mm. Asking them to type "0.012" would be a needless obstacle against
the §2 item 8 requirement of an operator who does not program, and a slipped
decimal is a factor of 10.

For the diameter, the cross check (`max_diameter_difference_mm`) caught this from
the start; there was no check for the plate size, and since 2026-09-09 this file
said: if 12 is typed instead of 0.12, the detector cannot get past the area
filter and teaching says "plate not found"; the operator is never told why.

That gap closed in phase 18 PR 5: `skills/teaching.cross_check_size` compares the
declaration with the largest contour found in the frame, and the preview screen
names the decimal slip. The check lives in the core, not here, because what is
compared is a measured contour, not the text of the form; this file still only
asks whether the text can be turned into a number.

There are no default values, on purpose. On the command line
`--filled-protrusion` comes with 0.002. Prefilling a number that has to be
measured invites the operator to pass it without looking, and a wrong protrusion
silently shifts the position of filled holes (the ray is cut with the plane on top
of the screw head, vision/plate_detector.py). An empty field gives an error; it
does not give a ready number.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional

from skills import teaching as core

# Field keys: the screen, the error dictionary and the tests use the same constants.
NAME = "name"
SIZE_X = "size_x"
SIZE_Y = "size_y"
SIZE_Z = "size_z"
DIAMETER = "diameter"
DEPTH = "depth"
FILLED_PROTRUSION = "filled_protrusion"
YAW_MIN = "yaw_min"
YAW_MAX = "yaw_max"

# The part name goes straight into a file path (`output_path` in
# skills/teaching.py). Dot and slash are excluded: a name such as "../../cell"
# would overwrite the cell settings.
#
# The pattern comes from the core and no copy of it is kept here (phase 18 PR
# 6e). If two copies diverged, a name could be valid in the form and invalid
# on the command line. The check here stays anyway: the form has to show the
# error next to the field, and catching an exception would not produce that
# message.
_NAME_PATTERN = core.NAME_PATTERN


@dataclass(frozen=True)
class FieldSpec:
    """An input box of the form.

    unit: the unit shown and entered on screen.
    factor: the entered number multiplied by this gives the unit of the core.
    """

    key: str
    label: str
    unit: str
    factor: float
    positive: bool = True


# The order is the order on screen: first the plate itself, then the hole, then
# the feed direction.
DIMENSION_FIELDS: tuple[FieldSpec, ...] = (
    FieldSpec(SIZE_X, "Plate size X", "mm", 0.001),
    FieldSpec(SIZE_Y, "Plate size Y", "mm", 0.001),
    FieldSpec(SIZE_Z, "Plate thickness", "mm", 0.001),
    FieldSpec(DIAMETER, "Hole diameter", "mm", 0.001),
    FieldSpec(DEPTH, "Hole depth", "mm", 0.001),
    FieldSpec(FILLED_PROTRUSION, "Screw head height", "mm", 0.001),
)

YAW_FIELDS: tuple[FieldSpec, ...] = (
    FieldSpec(YAW_MIN, "Feed direction min", "degrees", math.pi / 180.0, positive=False),
    FieldSpec(YAW_MAX, "Feed direction max", "degrees", math.pi / 180.0, positive=False),
)

ERROR_EMPTY = "cannot be empty"
ERROR_NOT_NUMBER = "not a number"
ERROR_NOT_POSITIVE = "must be greater than zero"
ERROR_NAME_FORMAT = "only letters, digits, _ and - are allowed"
ERROR_YAW_ORDER = "the lower bound must be smaller than the upper bound"


def build_declaration(
    texts: Mapping[str, str],
    kinds: Mapping[str, Mapping[str, Any]],
    default_kind: str,
    yaw_known: bool,
) -> tuple[Optional[core.Declaration], dict[str, str]]:
    """Turns the form texts into a `Declaration`; otherwise returns an error per field.

    Errors are keyed by field so that the window can mark the box: a single general
    "invalid input" message in a form of six fields leaves the operator not knowing
    which box to look at.

    If no declaration can be built, `None` is returned and the measurement never
    starts: the arm does not travel for seven seconds only to say "the size is wrong"
    at the end.
    """
    errors: dict[str, str] = {}

    name = str(texts.get(NAME, "")).strip()
    if not name:
        errors[NAME] = ERROR_EMPTY
    elif not _NAME_PATTERN.match(name):
        errors[NAME] = ERROR_NAME_FORMAT

    values: dict[str, float] = {}
    fields = list(DIMENSION_FIELDS) + (list(YAW_FIELDS) if yaw_known else [])
    for spec in fields:
        value, error = _read_number(texts.get(spec.key, ""), spec)
        if error:
            errors[spec.key] = error
        else:
            values[spec.key] = value

    if yaw_known and YAW_MIN in values and YAW_MAX in values:
        if values[YAW_MIN] >= values[YAW_MAX]:
            errors[YAW_MIN] = ERROR_YAW_ORDER

    if errors:
        return None, errors

    yaw = (
        (values[YAW_MIN], values[YAW_MAX])
        if yaw_known
        else None
    )
    declaration = core.Declaration(
        name=name,
        size_m=(values[SIZE_X], values[SIZE_Y], values[SIZE_Z]),
        diameter_m=values[DIAMETER],
        depth_m=values[DEPTH],
        filled_protrusion_m=values[FILLED_PROTRUSION],
        default_kind=default_kind,
        yaw_range_rad=yaw,
        kind_assignments={},
        kinds={name_: dict(fields_) for name_, fields_ in kinds.items()},
    )
    return declaration, {}


def assign_kinds(
    declaration: core.Declaration, choices: Mapping[str, str]
) -> core.Declaration:
    """Applies the hole kinds chosen on the confirmation screen to the declaration.

    A kind is not measured but declared: the camera cannot tell a pin hole from a
    screw hole. So the choice is made after the measurement, once the hole names are
    known; on the command line it had to be known in advance with
    `--kind hole_0=pin`, meaning the operator had to guess the hole names.
    """
    import dataclasses

    valid = {name: kind for name, kind in choices.items() if kind in declaration.kinds}
    return dataclasses.replace(declaration, kind_assignments=valid)


def _read_number(text: str, spec: FieldSpec) -> tuple[float, str]:
    raw = str(text).strip().replace(",", ".")
    if not raw:
        return 0.0, ERROR_EMPTY
    try:
        value = float(raw)
    except ValueError:
        return 0.0, ERROR_NOT_NUMBER
    if not math.isfinite(value):
        return 0.0, ERROR_NOT_NUMBER
    if spec.positive and value <= 0.0:
        return 0.0, ERROR_NOT_POSITIVE
    return value * spec.factor, ""
