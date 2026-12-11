#!/usr/bin/env python3
"""Audit trusted AVIATOR ELF artifacts in the actual target runtime environment."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys


def audit(root):
    results = []
    env = {key: value for key, value in os.environ.items()
           if key not in ('LD_LIBRARY_PATH', 'LD_PRELOAD', 'LD_AUDIT')}
    env['LC_ALL'] = 'C'
    for path in sorted(root.rglob('*')):
        if not path.is_file() or path.is_symlink():
            continue
        with path.open('rb') as stream:
            if stream.read(4) != b'\x7fELF':
                continue
        proc = subprocess.run(['ldd', str(path)], capture_output=True, text=True, env=env, timeout=30)
        output = proc.stdout + proc.stderr
        static = 'statically linked' in output or 'not a dynamic executable' in output
        missing = [line.strip() for line in output.splitlines() if 'not found' in line]
        results.append(dict(path=str(path.relative_to(root)), exit_code=proc.returncode,
                            missing=missing, passed=not missing and (proc.returncode == 0 or static),
                            output=output))
    return dict(root=str(root), elf_files=len(results),
                passed=bool(results) and all(row['passed'] for row in results), files=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--json', type=Path)
    args = parser.parse_args()
    if not args.root.is_dir():
        parser.error('root must be an existing package directory')
    result = audit(args.root.resolve())
    data = json.dumps(result, ensure_ascii=False, indent=2) + '\n'
    if args.json:
        args.json.write_text(data)
    print(json.dumps({k: v for k, v in result.items() if k != 'files'}))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
