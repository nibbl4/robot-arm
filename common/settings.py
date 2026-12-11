"""Settings file loading. No numeric constants in code; they all come from here."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
CONFIG_ROOT = REPO_ROOT / "config"


class SettingsError(Exception):
    """A settings file is missing, broken or lacks an expected key."""


def load(file_name: str) -> dict[str, Any]:
    """Reads a YAML file under config/.

    file_name may also be an absolute path; otherwise it is resolved against the
    config/ root.
    """
    path = Path(file_name)
    if not path.is_absolute():
        path = CONFIG_ROOT / path
    if not path.is_file():
        raise SettingsError(f"settings file not found: {path}")

    with path.open("r", encoding="utf-8") as file:
        content = yaml.safe_load(file)

    if not isinstance(content, dict):
        raise SettingsError(f"settings file is not a mapping: {path}")
    return content


def get(source: dict[str, Any], path: str) -> Any:
    """Reads a nested key written as 'a.b.c'; raises a meaningful error if missing.

    It deliberately accepts no default. If a setting has a default, it belongs in
    the YAML file, not buried in code.
    """
    node: Any = source
    walked: list[str] = []
    for key in path.split("."):
        walked.append(key)
        if not isinstance(node, dict) or key not in node:
            raise SettingsError(f"setting key missing: {'.'.join(walked)}")
        node = node[key]
    return node


def if_present(source: dict[str, Any], path: str, default: Any = None) -> Any:
    """Reads an optional key; returns the given default if it is missing.

    Only for settings that really are optional (such as a per joint limit
    tightening). Required settings use get().
    """
    try:
        return get(source, path)
    except SettingsError:
        return default
