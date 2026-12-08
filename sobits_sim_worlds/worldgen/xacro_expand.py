"""Run xacro on a world or shell file (standard library only): the one place the package expands xacro.

  text = xacro_expand.expand('worlds/shells/rcw2026_arena_infra.world.xacro', {'closed': 'true'})

A failure raises RuntimeError with xacro's own message: a world that loaded with its macro-made models silently
missing (gz sim parses the raw file and skips <xacro:*> elements) is worse than a launch that stops.
"""
import subprocess


def expand(path, args=None, timeout=120):
    """The expanded text of xacro file path; args: {name: value} passed as name:=value."""
    cmd = ['xacro', str(path)] + ['%s:=%s' % kv for kv in (args or {}).items()]
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except FileNotFoundError:
        raise RuntimeError('xacro is not installed or not on PATH (source ROS): cannot expand %s' % path)
    except subprocess.TimeoutExpired:
        raise RuntimeError('xacro took more than %d s on %s' % (timeout, path))
    if res.returncode != 0:
        raise RuntimeError('xacro failed on %s:\n%s' % (path, (res.stderr or res.stdout).strip()))
    if not res.stdout.strip():
        raise RuntimeError('xacro produced no output for %s' % path)
    return res.stdout
