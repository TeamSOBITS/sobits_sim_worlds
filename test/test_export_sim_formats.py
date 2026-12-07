"""sdf2mjcf command lines of scripts/export_sim_formats.py."""
import argparse
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('export_sim_formats', ROOT / 'scripts' / 'export_sim_formats.py')
exp = importlib.util.module_from_spec(spec)
spec.loader.exec_module(exp)


def args(**kw):
    base = dict(no_plane_as_box=False, no_convex_decomposition=False, coacd_threshold=None, mesh_inertia_shell=False,
                max_hull_vertices=exp.MJCF_MAX_HULL_VERTICES)
    return argparse.Namespace(**dict(base, **kw))


def test_mjcf_hull_cap_by_default():
    cmd = exp.converter_cmd('mjcf', [], 'w.sdf', 'w.xml', args())
    assert cmd[cmd.index('--max-hull-vertices') + 1] == '64'
    assert '--convex-decomposition' in cmd and cmd[-2:] == ['w.sdf', 'w.xml']


def test_mjcf_hull_cap_off():
    assert '--max-hull-vertices' not in exp.converter_cmd('mjcf', [], 'w.sdf', 'w.xml', args(max_hull_vertices=0))


def test_usd_has_no_mjcf_flags():
    assert '--max-hull-vertices' not in exp.converter_cmd('usd', [], 'w.sdf', 'w.usda', args())
