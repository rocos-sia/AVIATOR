#!/usr/bin/env python3
"""Make automatic Home and strict opening explicit in preserved field profiles."""

from pathlib import Path
import math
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
        original = yaml.safe_dump(data, allow_unicode=True, sort_keys=False)
        startup = data.setdefault("startup", {})
        if not isinstance(startup, dict) or set(startup) - {"auto_home"}:
            raise ValueError(f"{name}: invalid startup settings")
        startup.setdefault("auto_home", True)
        if type(startup["auto_home"]) is not bool:
            raise ValueError(f"{name}: startup.auto_home must be boolean")
        hand = data.get("core_hand")
        if hand is not None:
            if not isinstance(hand, dict):
                raise ValueError(f"{name}: core_hand must be a map")
            value = hand.setdefault("startup_open_tolerance", 0.5)
            if type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= 1.0:
                raise ValueError(f"{name}: startup_open_tolerance must be in [0, 1.0]")
        text = yaml.safe_dump(data, allow_unicode=True, sort_keys=False)
        if text != original:
            planned.append((path, text))
    for path, text in planned:
        path.write_text(text)
        print("Startup Home settings migrated:", path.relative_to(root), flush=True)


if __name__ == "__main__":
    migrate(Path(sys.argv[1]))
