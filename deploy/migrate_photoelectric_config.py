#!/usr/bin/env python3
"""Upgrade the legacy X1 interlock timeout in preserved deployment settings."""

from pathlib import Path
import sys

import yaml


def migrate(root):
    planned = []
    for name in ("system.yaml", "system-rs422.yaml"):
        path = root / "share/aviator/config" / name
        if not path.is_file():
            continue
        data = yaml.safe_load(path.read_text())
        if not isinstance(data, dict):
            raise ValueError(f"{name}: expected a YAML map")
        interlock = data.get("photoelectric_emergency")
        if interlock is None:
            continue  # Do not enable a previously absent interlock.
        if not isinstance(interlock, dict):
            raise ValueError(f"{name}: photoelectric_emergency must be a map")
        enabled = interlock.get("enabled")
        timeout = interlock.get("timeout_ms", 150)
        if type(enabled) is not bool or type(timeout) is not int or not 50 <= timeout <= 5000:
            raise ValueError(f"{name}: invalid photoelectric_emergency configuration")
        if enabled and timeout == 150:
            interlock["timeout_ms"] = 500
            planned.append((path, yaml.safe_dump(data, allow_unicode=True, sort_keys=False)))
    # Validate both profiles before writing; the installer owns rollback and sealing.
    for path, text in planned:
        path.write_text(text)
        print("Photoelectric timeout migrated to 500 ms:", path.relative_to(root), flush=True)


if __name__ == "__main__":
    migrate(Path(sys.argv[1]))
