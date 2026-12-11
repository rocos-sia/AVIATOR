#!/usr/bin/env python3
"""Persistent runtime logs shared by source and installed entry points."""

import argparse
import os
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def log_root(root=ROOT):
    # The installer links share/aviator/logs to /opt/aviator-data/logs.
    configured = os.environ.get("AVIATOR_LOG_ROOT")
    path = Path(configured).expanduser() if configured else root / "logs"
    if not path.is_absolute():
        raise ValueError("AVIATOR_LOG_ROOT 必须为绝对目录")
    return path.resolve()


def new_log_directory(prefix, root=ROOT):
    directory = log_root(root)
    directory.mkdir(parents=True, exist_ok=True)
    # mkdtemp supplies uniqueness, not temporary storage: always specify dir.
    return Path(tempfile.mkdtemp(prefix=prefix, dir=directory))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--new", metavar="PREFIX", help="创建并保留一次运行的日志目录")
    args = parser.parse_args()
    if args.new and ("/" in args.new or not args.new.startswith("aviator-")):
        parser.error("日志前缀必须以 aviator- 开头且不能包含斜杠")
    try:
        print(new_log_directory(args.new) if args.new else log_root())
    except (OSError, ValueError) as exc:
        parser.exit(1, f"无法准备持久化日志目录：{exc}\n请检查目录权限或设置 AVIATOR_LOG_ROOT。\n")


if __name__ == "__main__":
    main()
