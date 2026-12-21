#!/usr/bin/env python3
"""Add missing YAML keys from packaged defaults without replacing field values."""

import copy
import json
from pathlib import Path
import sys

import yaml


class UniqueKeyLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        # Check explicit keys before flattening YAML merge aliases: an explicit
        # override of an inherited alias key is valid YAML.
        seen = set()
        for key, _ in node.value:
            if key.tag == "tag:yaml.org,2002:merge":
                continue
            value = self.construct_object(key, deep=deep)
            if value in seen:
                raise ValueError(f"Duplicate YAML key: {value!r} at line {key.start_mark.line + 1}")
            seen.add(value)
        return super().construct_mapping(node, deep=deep)


def independent_tree(value, active=None):
    """Separate alias branches so adding a key cannot change another branch."""
    active = set() if active is None else active
    if not isinstance(value, (dict, list)):
        return copy.deepcopy(value)
    identity = id(value)
    if identity in active:
        raise ValueError("Recursive YAML aliases are unsupported")
    active.add(identity)
    try:
        if isinstance(value, dict):
            return {key: independent_tree(item, active) for key, item in value.items()}
        return [independent_tree(item, active) for item in value]
    finally:
        active.remove(identity)


def read_yaml(path):
    try:
        text = path.read_text(encoding="utf-8")
        # An empty/comment-only file has no settings; an explicit null is a value.
        value = yaml.load(text, Loader=UniqueKeyLoader)
        if value is None and yaml.compose(text) is None:
            value = {}
        return independent_tree(value)
    except (yaml.YAMLError, ValueError, TypeError) as error:
        raise ValueError(f"{path}: {error}") from error


def add_missing(existing, defaults, path=()):
    """Only mappings merge recursively. Scalars, null and whole lists stay local."""
    added = []
    if not isinstance(existing, dict) or not isinstance(defaults, dict):
        return added
    for key, value in defaults.items():
        location = (*path, str(key))
        if key not in existing:
            existing[key] = independent_tree(value)
            added.append(".".join(location))
        else:
            added.extend(add_missing(existing[key], value, location))
    return added


def merge(root, defaults_root, report_path=None):
    root, defaults_root = Path(root), Path(defaults_root)
    planned, records = [], []
    for default in sorted(defaults_root.rglob("*")):
        if default.suffix.lower() not in (".yaml", ".yml") or not default.is_file():
            continue
        relative = default.relative_to(defaults_root)
        target = root / relative
        if default.is_symlink() or target.is_symlink():
            raise ValueError(f"Configuration symlink is unsupported: {relative}")
        defaults = read_yaml(default)
        if not target.exists():
            planned.append((target, default.read_text(encoding="utf-8")))
            records.append({"file": str(relative), "added_keys": ["<new file>"]})
            continue
        existing = read_yaml(target)
        added = add_missing(existing, defaults)
        if added:
            text = yaml.safe_dump(existing, allow_unicode=True, sort_keys=False)
            planned.append((target, text))
            records.append({"file": str(relative), "added_keys": added})
    # Parse every input before writing any staged file. The installed tree is
    # never modified here; the installer owns validation, sealing and rollback.
    for path, text in planned:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    report = {"policy": "preserve-existing-add-missing", "files": records}
    report_path = Path(report_path) if report_path is not None else root / "configuration-update.json"
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    for record in records:
        print("Configuration keys added:", record["file"], ", ".join(record["added_keys"]), flush=True)
    return report


if __name__ == "__main__":
    if len(sys.argv) not in (3, 4):
        sys.exit("Usage: merge_config_defaults.py STAGED_INSTALL PACKAGED_DEFAULTS [REPORT]")
    merge(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3] if len(sys.argv) == 4 else None)
