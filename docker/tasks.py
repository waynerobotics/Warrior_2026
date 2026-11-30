#!/usr/bin/env python3
"""Run a [tasks] entry from /ws/pixi.toml inside the container.

Mirrors `pixi run <task>` (depends-on first, extra args appended to the last
command), but rewrites build/pixi, install/pixi and log/pixi to */docker so the
container never touches the host's pixi-built overlay. Reading pixi.toml at
run time keeps the container's tasks in sync with the host's.
"""

import shlex
import subprocess
import sys
import tomllib
from pathlib import Path

MANIFEST = Path('/ws/pixi.toml')
REWRITES = {'build/pixi': 'build/docker', 'install/pixi': 'install/docker',
            'log/pixi': 'log/docker'}
LINUX_64_ONLY = ('isaac',)  # the isaac feature has no aarch64 build


def load_tasks():
    with MANIFEST.open('rb') as f:
        tasks = tomllib.load(f).get('tasks', {})
    return {name: (spec if isinstance(spec, dict) else {'cmd': spec}) for name, spec in tasks.items()}


def order(tasks, name, seen=None):
    seen = [] if seen is None else seen
    if name not in tasks:
        sys.exit(f'warrior: unknown task {name!r} (see `warrior list`)')
    for dep in tasks[name].get('depends-on', []):
        order(tasks, dep, seen)
    if name not in seen:
        seen.append(name)
    return seen


def command(spec):
    cmd = spec.get('cmd', '')
    cmd = cmd if isinstance(cmd, str) else shlex.join(cmd)
    for old, new in REWRITES.items():
        cmd = cmd.replace(old, new)
    return cmd


def main(argv):
    tasks = load_tasks()
    if not argv or argv[0] in ('list', '-h', '--help'):
        width = max(map(len, tasks))
        print('warrior <task> [args...]   pixi.toml tasks, built into */docker\n')
        for name, spec in tasks.items():
            note = '  (x86_64 only)' if any(k in name for k in LINUX_64_ONLY) else ''
            print(f'  {name:<{width}}  {spec.get("description", "")}{note}')
        print(f'\n  {"camera":<{width}}  RealSense D435i driver for lane detection')
        return 0
    chain = order(tasks, argv[0])
    for i, name in enumerate(chain):
        cmd = command(tasks[name])
        if i == len(chain) - 1 and argv[1:]:
            cmd += ' ' + shlex.join(argv[1:])
        print(f'✨ warrior: {name}: {cmd}', file=sys.stderr, flush=True)
        status = subprocess.run(['bash', '-c', cmd], cwd='/ws').returncode
        if status:
            return status
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
