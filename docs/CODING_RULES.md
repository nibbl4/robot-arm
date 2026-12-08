# Coding rules

These are the rules the codebase is written against. Comments and tests refer
to this file when they explain why something is done a certain way.

## Stack

Python 3 with PyBullet, OpenCV and NumPy. The project does not use ROS 2 or
Docker.

## Configuration

No numeric constants in code. Every tunable value lives in a YAML file under
`config/`, including test thresholds (`config/regresyon.yaml`).

## Units and frames

Metres and radians everywhere in code and configuration. The operator interface
converts to millimetres and degrees at the presentation layer only.

Every coordinate carries its frame in its name, for example
`parca_pozu_kamerada` (part pose in the camera frame).

## Layering

`sim/` and `driver/` implement the same interface. The layers above them do not
know which one is connected.

The detector returns world coordinates, never pixels.

## Logging

Structured logging instead of `print`.

## Language

The existing modules are written in Turkish. They will be translated module by
module, so that no module is ever left half in one language. New files are
written in English.

Keep prose plain: state the measurement and the reason, without decorative
emphasis.
