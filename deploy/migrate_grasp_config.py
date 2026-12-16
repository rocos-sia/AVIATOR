#!/usr/bin/env python3
"""Move preserved grasp settings into inspire_hand.yaml inside the install transaction."""

from pathlib import Path
import sys
import yaml

DEFAULTS = dict(
    finger_count=2,
    palm_points=20,
    palm_sum=10000,
    palm_peak=500,
    finger_points=8,
    finger_sum=2000,
    timeout_ms=3000,
    stable_ms=600,
    freshness_ms=500,
)


def read(path):
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a YAML map")
    return data


def migrate(root, previous=None):
    directory = root / "share/aviator/config"
    hand_path = directory / "inspire_hand.yaml"
    hand = read(hand_path)
    # A newly shipped file must not override tuned legacy values from system.yaml.
    previous_hand = previous / "share/aviator/config/inspire_hand.yaml" if previous else hand_path
    external = read(previous_hand).get("grasp_verification", {}) if previous_hand.is_file() else {}
    if not isinstance(external, dict):
        raise ValueError("inspire_hand.yaml: grasp_verification must be a map")
    legacy, planned = {}, []
    for name in ("system.yaml", "system-rs422.yaml"):
        path = directory / name
        if not path.is_file():
            continue
        data = read(path)
        core = data.get("core_hand")
        if not isinstance(core, dict):
            continue
        reference = core.get("grasp_verification_config")
        if reference and reference != "inspire_hand.yaml":
            continue  # Preserve explicitly selected custom files.
        settings = core.get("grasp_verification", {})
        if not isinstance(settings, dict):
            raise ValueError(f"{name}: grasp_verification must be a map")
        for key, value in settings.items():
            if key in legacy and legacy[key] != value and key not in external:
                raise ValueError(
                    f"Conflicting legacy grasp_verification.{key}; set it in inspire_hand.yaml"
                )
            legacy[key] = value
        if reference != "inspire_hand.yaml" or "grasp_verification" in core:
            core.pop("grasp_verification", None)
            core["grasp_verification_config"] = "inspire_hand.yaml"
            planned.append((path, yaml.safe_dump(data, allow_unicode=True, sort_keys=False)))
    settings = {**DEFAULTS, **legacy, **external}
    if hand.get("grasp_verification") != settings:
        if "grasp_verification" not in hand:
            text = hand_path.read_text().rstrip() + "\n\n"
            text += "# Core 抓握验证：达标手指数、掌心有效点数、读数总和、峰值及稳定时长。\n"
            text += "# 修改后重启 Core 生效；只统计食指、中指、无名指。\n"
            labels = dict(
                finger_count="达标手指数下限（0、2、3；0 跳过手指数要求）",
                palm_points="掌心有效点数下限（0～112；0 跳过此项）",
                palm_sum="掌心读数总和下限（0～458640；0 跳过此项）",
                palm_peak="掌心峰值下限（0～4095；0 跳过此项）",
            )
            section = yaml.safe_dump(
                {"grasp_verification": settings}, allow_unicode=True, sort_keys=False
            )
            for line in section.splitlines():
                label = labels.get(line.strip().split(":", 1)[0])
                text += line + ("  # " + label if label else "") + "\n"
        else:
            hand["grasp_verification"] = settings
            text = yaml.safe_dump(hand, allow_unicode=True, sort_keys=False)
        planned.append((hand_path, text))
    # Resolve conflicts before writing anything; the installer validates with the new Core next.
    for path, text in planned:
        path.write_text(text)
        print("Grasp configuration migrated:", path.relative_to(root), flush=True)


if __name__ == "__main__":
    migrate(Path(sys.argv[1]), Path(sys.argv[2]) if len(sys.argv) > 2 else None)
